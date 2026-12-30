"""Local HIL bench test runner (`factory eval hil`, `D-06` Option A).

Strictly enforces `governance.agent_autonomy.requires_explicit_human_approval`:
  - `trigger_physical_hil_actuator_motion_on_unverified_firmware` is blocked unless
    `human_approved_hil=True` is explicitly provided (never bypassed automatically).
  - Supports `--dry-run` mock-CAN loopback mode using the product's compiled C
    firmware for deterministic CI verification without bench hardware.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.workspace import load_product_sil_runner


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
    product_root: Path,
    cfg: HilBenchConfig,
) -> dict[str, Any]:
    """Execute HIL bench verification (dry-run mock-CAN or HITL-approved live hardware)."""
    icd, _req, s1_issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if s1_issues:
        raise RuntimeError(f"ICD invalid: {s1_issues[0].message}")

    if not cfg.dry_run and not cfg.human_approved_hil:
        raise HilSafetyApprovalError(
            "Physical HIL actuator motion requires explicit human sign-off "
            "(`--human-approved-hil`) per context/foundation/factory-spec.yaml governance."
        )

    checks: dict[str, dict[str, Any]] = {}
    if cfg.dry_run:
        sil_mod = load_product_sil_runner(product_root)
        checks = sil_mod.run_hil_dry_run_checks(product_root)
    else:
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
        "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
        "mode": "dry_run_mock_can" if cfg.dry_run else "live_bench_hitl",
        "human_approved_hil": cfg.human_approved_hil,
        "all_passed": all_passed,
        "checks": checks,
    }
    out_path = product_root / "artifacts/sim/hil_report.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report

