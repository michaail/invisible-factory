"""Stage 6 Lighting Pixel/ABL/Thermal SiL & Viser 3D Spline Emitter EvalRunnerPlugin."""

from __future__ import annotations

import ctypes
import math
from pathlib import Path
from typing import Any

import numpy as np

from cloud.twin.mcap_logger import FactoryMcapRecorder, write_multi_channel_svg
from factory.core.diagnostics import GateIssue, StageGateReport
from factory.evals.sil_harness import (
    SilIssue,
    fault_name_map,
    verify_stage6_report,
    write_traceability_report,
)
from factory.icd.models import ICDDocument
from factory.plugins.domains.lighting.spec_plugin import LightingExtension
from factory.software_checks.verify import build_native_sil_library, load_product_pb2


def _make_pf_sil_structs(pixel_bytes: int) -> tuple[type[ctypes.Structure], type[ctypes.Structure]]:
    px_len = max(1, pixel_bytes)

    class PfSilIn(ctypes.Structure):
        _fields_ = [
            ("dt_s", ctypes.c_float),
            ("mode", ctypes.c_uint32),
            ("state_pos", ctypes.c_float * 1),
            ("state_vel", ctypes.c_float * 1),
            ("targets", ctypes.c_float * 1),
            ("channel_currents_a", ctypes.c_float * 1),
            ("bus_voltage_v", ctypes.c_float),
            ("pcb_temp_c", ctypes.c_float),
            ("comm_crc_errors", ctypes.c_uint32),
            ("digital_inputs_mask", ctypes.c_uint32),
            ("heartbeat_valid", ctypes.c_bool),
            ("clear_latched_faults", ctypes.c_bool),
        ]

    class PfSilOut(ctypes.Structure):
        _fields_ = [
            ("efforts", ctypes.c_float * 1),
            ("pixel_rgbw", ctypes.c_uint8 * px_len),
            ("estimated_power_w", ctypes.c_float),
            ("active_fault", ctypes.c_int32),
            ("safety_enabled", ctypes.c_bool),
            ("limit_clamped", ctypes.c_bool),
        ]

    return PfSilIn, PfSilOut


def _sample_spline_points_m(waypoints_mm: list[list[float]], count: int) -> np.ndarray:
    """Uniformly sample `count` 3D emitter positions (in meters) along brownfield `CHN_*` spline."""
    if count <= 0 or len(waypoints_mm) < 2:
        return np.zeros((0, 3), dtype=float)
    pts = np.asarray(waypoints_mm, dtype=float)
    diffs = np.linalg.norm(pts[1:] - pts[:-1], axis=1)
    cum = np.concatenate(([0.0], np.cumsum(diffs)))
    total = float(cum[-1])
    if total <= 1e-6:
        return np.zeros((count, 3), dtype=float)
    samples = np.linspace(0.0, total, count)
    out = np.zeros((count, 3), dtype=float)
    for dim in range(3):
        out[:, dim] = np.interp(samples, cum, pts[:, dim]) * 1e-3
    return out


class LightingTwinBridge:
    """Live C11 lighting firmware bridge for the 0-DOF Viser 3D digital twin."""

    def __init__(self, product_root: Path, icd: ICDDocument) -> None:
        self.product_root = product_root
        self.icd = icd
        self.ext = LightingExtension.model_validate(icd.extensions["lighting"])
        self.total_pixels = sum(ch.pixel_count for ch in self.ext.led_channels)
        self.in_cls, self.out_cls = _make_pf_sil_structs(self.total_pixels * 4)
        lib_path = build_native_sil_library(product_root)
        self.lib = ctypes.CDLL(str(lib_path))
        self.lib.pf_sil_init.argtypes = []
        self.lib.pf_sil_init.restype = None
        self.lib.pf_sil_step.argtypes = [ctypes.POINTER(self.in_cls), ctypes.POINTER(self.out_cls)]
        self.lib.pf_sil_step.restype = None
        self.lib.pf_sil_init()
        self.out = self.out_cls()
        self.pb: Any = load_product_pb2(product_root)
        self.fault_names = fault_name_map(icd)

    def emitter_positions_m(self, mp: dict[str, Any]) -> np.ndarray:
        sem = dict(mp.get("semantic_frames", {}))
        clouds: list[np.ndarray] = []
        for ch in self.ext.led_channels:
            frame = sem.get(ch.cad_channel_anchor, {})
            wps = frame.get("waypoints_mm", [])
            if wps:
                clouds.append(_sample_spline_points_m(wps, ch.pixel_count))
        if not clouds:
            return np.zeros((0, 3), dtype=float)
        return np.vstack(clouds)

    def step_lighting(
        self,
        *,
        dt: float,
        sim_t: float,
        brightness_pct: float,
        mode: str,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        mode_int = 0 if mode == "DISABLED" else (2 if mode == "RAINBOW_WAVE" else 1)
        inp = self.in_cls(
            dt_s=dt,
            mode=mode_int,
            bus_voltage_v=5.0,
            pcb_temp_c=31.0,
            comm_crc_errors=0,
            digital_inputs_mask=1,
            heartbeat_valid=True,
            clear_latched_faults=False,
        )
        inp.targets[0] = brightness_pct
        inp.state_pos[0] = sim_t
        self.lib.pf_sil_step(ctypes.byref(inp), ctypes.byref(self.out))

        raw = np.ctypeslib.as_array(self.out.pixel_rgbw)[: self.total_pixels * 4].reshape(
            self.total_pixels, 4
        )
        # Blend W channel softly into RGB preview for Viser point-cloud colors
        rgb = np.clip(raw[:, :3].astype(np.int32) + (raw[:, 3:4].astype(np.int32) // 2), 0, 255)
        rgb_u8 = rgb.astype(np.uint8)
        fault_name = self.fault_names.get(int(self.out.active_fault), str(self.out.active_fault))
        md = (
            f"- **Mode:** `{mode}` (`{brightness_pct:.0f}%`)\n"
            f"- **Est. Power:** `{float(self.out.estimated_power_w):.2f} W` "
            f"(ABL limit `{self.ext.abl_current_limit_a:.2f} A`)\n"
            f"- **ABL Clamped:** `{bool(self.out.limit_clamped)}`\n"
            f"- **Safety Enabled:** `{bool(self.out.safety_enabled)}`\n"
            f"- **Active Fault:** `{fault_name}`"
        )
        return rgb_u8, {
            "active_fault": int(self.out.active_fault),
            "safety_enabled": bool(self.out.safety_enabled),
            "estimated_power_w": float(self.out.estimated_power_w),
            "bus_voltage_v": 5.0,
            "markdown": md,
        }

    def build_telemetry_proto(self, sim_t: float, seq: int, status: dict[str, Any]) -> Any:
        return self.pb.TelemetryFrame(
            timestamp_us=int(sim_t * 1e6),
            sequence_id=seq,
            mode=1,
            bus_voltage_v=float(status["bus_voltage_v"]),
            bus_current_a=float(status["estimated_power_w"]) / 5.0,
            pcb_temp_c=31.0,
            active_fault=int(status["active_fault"]),
            safety_enabled=bool(status["safety_enabled"]),
        )


class LightingPixelEvalPlugin:
    """Zero-MuJoCo Stage 6 SiL evaluator for `smart-lighting` C11 firmware (`pf_sil_abi.h`)."""

    plugin_id = "lighting_pixel_sil"

    def run_sil_suite(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        ext = LightingExtension.model_validate(icd.extensions["lighting"])
        total_px = sum(ch.pixel_count for ch in ext.led_channels)
        in_cls, out_cls = _make_pf_sil_structs(total_px * 4)

        lib_path = build_native_sil_library(product_root)
        lib = ctypes.CDLL(str(lib_path))
        lib.pf_sil_init.argtypes = []
        lib.pf_sil_init.restype = None
        lib.pf_sil_step.argtypes = [ctypes.POINTER(in_cls), ctypes.POINTER(out_cls)]
        lib.pf_sil_step.restype = None

        fmap = fault_name_map(icd)
        primary_rail_id = ext.led_channels[0].supply_rail
        rail = next(
            (r for r in icd.electrical_architecture.power_rails if r.id == primary_rail_id),
            icd.electrical_architecture.power_rails[0],
        )
        max_abl_w = ext.abl_current_limit_a * rail.nominal_v
        dt = 1.0 / max(1.0, icd.software_contracts.control_loop_hz)
        results: dict[str, Any] = {}
        sil_issues: list[SilIssue] = []

        # EVAL-NOM-01: Full-Brightness White ABL Current Clamp & Power Trace
        lib.pf_sil_init()
        out = out_cls()
        times_ms: list[float] = []
        power_hist: list[float] = []
        curr_hist: list[float] = []
        clamped_seen = False
        max_power_w = 0.0
        for s in range(120):  # 2.0 s @ 60 Hz
            inp = in_cls(
                dt_s=dt,
                mode=1,
                bus_voltage_v=rail.nominal_v,
                pcb_temp_c=31.0,
                digital_inputs_mask=1,
                heartbeat_valid=True,
            )
            inp.targets[0] = 100.0
            inp.state_pos[0] = s * dt
            lib.pf_sil_step(ctypes.byref(inp), ctypes.byref(out))
            pw = float(out.estimated_power_w)
            times_ms.append((s + 1) * dt * 1000.0)
            power_hist.append(pw)
            curr_hist.append(pw / rail.nominal_v)
            max_power_w = max(max_power_w, pw)
            clamped_seen = clamped_seen or bool(out.limit_clamped)

        nom1_ok = (
            out.active_fault == 0
            and bool(out.safety_enabled)
            and max_power_w <= max_abl_w + 0.05
            and max_power_w > 0.5
        )
        results["EVAL-NOM-01"] = {
            "passed": nom1_ok,
            "max_power_w": round(max_power_w, 3),
            "abl_power_limit_w": round(max_abl_w, 3),
            "abl_clamped": clamped_seen,
        }
        if not nom1_ok:
            sil_issues.append(
                SilIssue("EVAL-NOM-01", f"ABL power check failed: {results['EVAL-NOM-01']}")
            )

        write_multi_channel_svg(
            product_root / "artifacts/sim/sil_step_response.svg",
            title=f"{icd.product_metadata.id} — Stage 6 Lighting ABL & Pixel SiL (EVAL-NOM-01)",
            times_ms=times_ms,
            top_series=[
                ("LED Power (W)", power_hist, "#fb923c", 0.0, max_abl_w * 1.25, max_abl_w),
            ],
            bottom_series=[
                ("VLED Current (A)", curr_hist, "#38bdf8", 0.0, ext.abl_current_limit_a * 1.25),
            ],
            top_unit="W",
            bottom_unit="A",
            bottom_label=f"Supply Current (A, ABL limit {ext.abl_current_limit_a:.2f} A)",
        )

        # Record short .mcap sample if available
        pb = load_product_pb2(product_root)
        mcap_path = product_root / "artifacts/sim/sil_step_response.mcap"
        if FactoryMcapRecorder.is_available():
            with FactoryMcapRecorder(
                mcap_path, topic_prefix=f"/{icd.product_metadata.id}"
            ) as rec:
                for idx in range(0, len(times_ms), 4):
                    msg = pb.TelemetryFrame(
                        timestamp_us=int(times_ms[idx] * 1000.0),
                        sequence_id=idx + 1,
                        mode=1,
                        bus_voltage_v=rail.nominal_v,
                        bus_current_a=curr_hist[idx],
                        pcb_temp_c=31.0,
                        active_fault=0,
                        safety_enabled=True,
                    )
                    rec.write_telemetry(msg, int(times_ms[idx] * 1e6))

        # EVAL-NOM-02: Animated Rainbow Wave Smooth Frame Emission (non-zero RGB variance)
        lib.pf_sil_init()
        inp = in_cls(
            dt_s=dt,
            mode=2,
            bus_voltage_v=rail.nominal_v,
            pcb_temp_c=32.0,
            digital_inputs_mask=1,
            heartbeat_valid=True,
        )
        inp.targets[0] = 60.0
        inp.state_pos[0] = 0.5
        lib.pf_sil_step(ctypes.byref(inp), ctypes.byref(out))
        buf = np.ctypeslib.as_array(out.pixel_rgbw)[: total_px * 4]
        nom2_ok = out.active_fault == 0 and int(np.max(buf)) > 0 and int(np.std(buf)) > 0
        results["EVAL-NOM-02"] = {
            "passed": nom2_ok,
            "pixel_count": total_px,
            "max_channel_u8": int(np.max(buf)),
        }
        if not nom2_ok:
            sil_issues.append(SilIssue("EVAL-NOM-02", "Rainbow wave produced flat/blank pixels"))

        # Fault scenarios (EVAL-FLT-01 Thermal Cutoff, EVAL-FLT-02 5V Brownout, EVAL-FLT-03 E-Stop)
        fault_cases: list[tuple[str, str, dict[str, float | int]]] = [
            ("EVAL-FLT-01", "FAULT_THERMAL_LIMIT", {"pcb_temp_c": ext.max_shell_temp_c + 12.0}),
            ("EVAL-FLT-02", "FAULT_BUS_BROWNOUT", {"bus_voltage_v": rail.min_v - 0.6}),
            ("EVAL-FLT-03", "FAULT_HARDWARE_ESTOP", {"digital_inputs_mask": 0}),
        ]
        name_to_code = {v: k for k, v in fmap.items()}
        for cid, exp_name, overrides in fault_cases:
            lib.pf_sil_init()
            expected_code = name_to_code.get(exp_name, -1)
            for _ in range(10):
                inp_f = in_cls(
                    dt_s=dt,
                    mode=1,
                    bus_voltage_v=float(overrides.get("bus_voltage_v", rail.nominal_v)),
                    pcb_temp_c=float(overrides.get("pcb_temp_c", 31.0)),
                    digital_inputs_mask=int(overrides.get("digital_inputs_mask", 1)),
                    heartbeat_valid=True,
                )
                inp_f.targets[0] = 80.0
                lib.pf_sil_step(ctypes.byref(inp_f), ctypes.byref(out))
            px_sum = int(np.sum(np.ctypeslib.as_array(out.pixel_rgbw)[: total_px * 4]))
            ok = (
                int(out.active_fault) == expected_code
                and not bool(out.safety_enabled)
                and px_sum == 0
                and math.isclose(float(out.estimated_power_w), 0.0, abs_tol=1e-4)
            )
            results[cid] = {
                "passed": ok,
                "expected_fault": exp_name,
                "observed_fault": fmap.get(int(out.active_fault), str(out.active_fault)),
                "pixels_blanked": px_sum == 0,
            }
            if not ok:
                sil_issues.append(
                    SilIssue(cid, f"Lighting safety interlock failed: {results[cid]}")
                )

        report = write_traceability_report(
            product_root,
            product_id=icd.product_metadata.id,
            sil_mode="host_compiled_hal_lighting_pixel_sil",
            scenarios=results,
            issues=sil_issues,
        )
        gate_issues = tuple(
            GateIssue(stage=6, plugin_id=self.plugin_id, category=i.scenario_id, message=i.message)
            for i in sil_issues
        )
        return StageGateReport(
            stage=6,
            passed=len(gate_issues) == 0,
            issues=gate_issues,
            metrics=report,
            artifacts=("artifacts/sim/traceability_report.json",),
        )

    def verify_committed_report(
        self, product_root: Path, icd: ICDDocument
    ) -> StageGateReport:
        _ = icd
        report, raw_issues = verify_stage6_report(product_root)
        issues = tuple(
            GateIssue(stage=6, plugin_id=self.plugin_id, category=i.scenario_id, message=i.message)
            for i in raw_issues
        )
        return StageGateReport(
            stage=6,
            passed=len(issues) == 0,
            issues=issues,
            metrics=report,
            artifacts=("artifacts/sim/traceability_report.json",),
        )

    def create_viser_bridge(self, product_root: Path, icd: ICDDocument) -> LightingTwinBridge:
        return LightingTwinBridge(product_root, icd)
