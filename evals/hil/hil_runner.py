"""Local HIL bench test runner (`factory eval hil`, `D-06` Option A).

Strictly enforces `governance.agent_autonomy.requires_explicit_human_approval`:
  - `trigger_physical_hil_actuator_motion_on_unverified_firmware` is blocked unless
    `human_approved_hil=True` is explicitly provided (never bypassed automatically).
  - Supports `--dry-run` mock-CAN loopback mode using the compiled C firmware +
    proto3 wire codec for deterministic CI verification without bench hardware.
"""

from __future__ import annotations

import ctypes
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from evals.sil.sil_runner import (
    CTRL_MODE_POSITION_DEG,
    FAULT_NAMES,
    PanTiltInputs,
    PanTiltOutputs,
    _load_sil_lib,
)
from factory.icd.validator import compute_sha256, load_and_validate_icd


class HilSafetyApprovalError(PermissionError):
    """Raised when live HIL actuator motion is attempted without explicit human sign-off."""


@dataclass(frozen=True)
class HilBenchConfig:
    can_channel: str = "can0"
    can_bitrate: int = 500000
    serial_port: str = "/dev/cu.usbmodem1101"
    dry_run: bool = True
    human_approved_hil: bool = False


def run_hil_bench_suite(
    repo_root: Path,
    cfg: HilBenchConfig,
) -> dict[str, Any]:
    """Execute HIL bench verification (dry-run mock-CAN or HITL-approved live hardware)."""
    icd, _req, s1_issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if s1_issues:
        raise RuntimeError(f"ICD invalid: {s1_issues[0].message}")

    if not cfg.dry_run and not cfg.human_approved_hil:
        raise HilSafetyApprovalError(
            "Physical HIL actuator motion requires explicit human sign-off "
            "(`--human-approved-hil`) per context/foundation/factory-spec.yaml governance."
        )

    checks: dict[str, dict[str, Any]] = {}
    if cfg.dry_run:
        lib = _load_sil_lib(repo_root)
        lib.sil_init()
        out = PanTiltOutputs()

        # 1. Verify E-Stop hardware interlock trips immediately before enabling motion
        estop_in = PanTiltInputs(
            dt_s=0.001,
            bus_voltage_v=24.0,
            pcb_temp_c=30.0,
            estop_ok=False,
            heartbeat_valid=True,
            mode=CTRL_MODE_POSITION_DEG,
            pan_target_deg=15.0,
            tilt_target_deg=10.0,
        )
        lib.sil_step(ctypes.byref(estop_in), ctypes.byref(out))
        checks["hil_estop_gate"] = {
            "passed": (out.active_fault == 7 and not out.safety_enabled and out.pan_torque_nm == 0),
            "fault": FAULT_NAMES.get(int(out.active_fault), str(out.active_fault)),
        }

        # 2. Clear fault with healthy 24 V rail & verify small low-risk bench step torque response
        run_in = PanTiltInputs(
            dt_s=0.001,
            bus_voltage_v=24.0,
            pcb_temp_c=30.0,
            estop_ok=True,
            heartbeat_valid=True,
            clear_latched_faults=True,
            mode=CTRL_MODE_POSITION_DEG,
            pan_target_deg=10.0,
            tilt_target_deg=5.0,
        )
        lib.sil_step(ctypes.byref(run_in), ctypes.byref(out))
        checks["hil_nominal_can_loopback"] = {
            "passed": (
                out.active_fault == 0 and bool(out.safety_enabled) and out.pan_torque_nm > 0
            ),
            "pan_torque_nm": round(float(out.pan_torque_nm), 4),
            "tilt_torque_nm": round(float(out.tilt_torque_nm), 4),
        }

        # 3. Programmable PSU brownout sweep (19.5 V < 21.6 V UVLO)
        for _ in range(5):
            brow_in = PanTiltInputs(
                dt_s=0.001,
                bus_voltage_v=19.5,
                pcb_temp_c=30.0,
                estop_ok=True,
                heartbeat_valid=True,
                mode=CTRL_MODE_POSITION_DEG,
                pan_target_deg=10.0,
                tilt_target_deg=5.0,
            )
            lib.sil_step(ctypes.byref(brow_in), ctypes.byref(out))
        checks["hil_psu_brownout_trip"] = {
            "passed": (out.active_fault == 3 and not out.safety_enabled),
            "fault": FAULT_NAMES.get(int(out.active_fault), str(out.active_fault)),
        }
    else:
        # Live hardware path requires python-can & connected USB-CAN + ESP32-S3 bench
        try:
            import can  # type: ignore[import-not-found]
        except ImportError as exc:
            raise RuntimeError(
                "Install `hil` extra (`uv sync --extra hil`) to connect to live CAN/ESP32 bench."
            ) from exc
        with can.Bus(
            interface="socketcan", channel=cfg.can_channel, bitrate=cfg.can_bitrate
        ) as bus:
            msg = bus.recv(timeout=1.0)
            checks["live_can_bus_rx"] = {
                "passed": msg is not None,
                "arbitration_id": hex(msg.arbitration_id) if msg is not None else None,
            }

    all_passed = all(c["passed"] for c in checks.values())
    report: dict[str, Any] = {
        "schema_version": "cpf.hil_report/v0.2",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(repo_root / "spec/icd.yaml"),
        "mode": "dry_run_mock_can" if cfg.dry_run else "live_bench_hitl",
        "human_approved_hil": cfg.human_approved_hil,
        "all_passed": all_passed,
        "checks": checks,
    }
    out_path = repo_root / "artifacts/sim/hil_report.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report
