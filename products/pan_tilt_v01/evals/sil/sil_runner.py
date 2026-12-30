"""Stage 6 (`6_sil_and_hil_eval_suite`) closed-loop MuJoCo + native C firmware SiL runner.

Links `artifacts/firmware/libpan_tilt_core.so` via ctypes against `artifacts/sim/robot.mjcf`
(D-05 Option A: `fast_loop: host_compiled_hal_with_mujoco`) and executes all 3 nominal
motion profiles and 5 fault-injection scenarios defined in `spec/requirements.yaml`.
"""

from __future__ import annotations

import ctypes
import json
import math
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.software_checks.verify import build_native_sil_library, load_product_pb2

CTRL_MODE_DISABLED = 0
CTRL_MODE_POSITION_DEG = 1

FAULT_NAMES: dict[int, str] = {
    0: "FAULT_NONE",
    1: "FAULT_JOINT_JAM_OVERCURRENT",
    2: "FAULT_ENCODER_DROPOUT",
    3: "FAULT_BUS_BROWNOUT",
    4: "FAULT_CAN_HEARTBEAT_TIMEOUT",
    5: "FAULT_THERMAL_LIMIT",
    6: "FAULT_SOFT_LIMIT_EXCEEDED",
    7: "FAULT_HARDWARE_ESTOP",
}


class PanTiltInputs(ctypes.Structure):
    _fields_ = [
        ("dt_s", ctypes.c_float),
        ("pan_pos_deg", ctypes.c_float),
        ("pan_vel_deg_s", ctypes.c_float),
        ("tilt_pos_deg", ctypes.c_float),
        ("tilt_vel_deg_s", ctypes.c_float),
        ("pan_current_a", ctypes.c_float),
        ("tilt_current_a", ctypes.c_float),
        ("bus_voltage_v", ctypes.c_float),
        ("pcb_temp_c", ctypes.c_float),
        ("enc_spi_crc_errors", ctypes.c_uint32),
        ("estop_ok", ctypes.c_bool),
        ("heartbeat_valid", ctypes.c_bool),
        ("clear_latched_faults", ctypes.c_bool),
        ("mode", ctypes.c_uint32),
        ("pan_target_deg", ctypes.c_float),
        ("tilt_target_deg", ctypes.c_float),
    ]


class PanTiltOutputs(ctypes.Structure):
    _fields_ = [
        ("pan_torque_nm", ctypes.c_float),
        ("tilt_torque_nm", ctypes.c_float),
        ("active_fault", ctypes.c_int32),
        ("safety_enabled", ctypes.c_bool),
        ("soft_limit_clamped", ctypes.c_bool),
    ]


@dataclass(frozen=True)
class SilIssue:
    scenario_id: str
    message: str


def _load_sil_lib(repo_root: Path) -> ctypes.CDLL:
    lib_path = build_native_sil_library(repo_root)
    lib = ctypes.CDLL(str(lib_path))
    lib.sil_init.argtypes = []
    lib.sil_init.restype = None
    lib.sil_step.argtypes = [ctypes.POINTER(PanTiltInputs), ctypes.POINTER(PanTiltOutputs)]
    lib.sil_step.restype = None
    return lib


def _compute_step_metrics(
    times_ms: list[float],
    values_deg: list[float],
    target_deg: float,
    band_deg: float = 1.0,
) -> dict[str, float]:
    peak = max(values_deg)
    overshoot_pct = max(0.0, (peak - target_deg) / max(abs(target_deg), 1e-6) * 100.0)
    steady_err_deg = abs(values_deg[-1] - target_deg)

    # Last timestamp outside settling band (+-band_deg)
    settling_ms = 0.0
    for t_ms, val in zip(times_ms, values_deg, strict=True):
        if abs(val - target_deg) > band_deg:
            settling_ms = t_ms
    return {
        "settling_time_ms": round(settling_ms, 2),
        "overshoot_pct": round(overshoot_pct, 2),
        "steady_state_error_deg": round(steady_err_deg, 4),
    }


def run_sil_eval_suite(repo_root: Path) -> tuple[dict[str, Any], list[SilIssue]]:
    """Run all 3 nominal + 5 fault-injection MuJoCo SiL scenarios and emit traceability report."""
    import mujoco  # type: ignore[import-not-found]

    from factory.sim.mjcf_compiler import compile_mjcf

    icd, req_doc, s1_issues = load_and_validate_icd(
        repo_root / "spec/icd.yaml",
        repo_root / "spec/requirements.yaml",
        repo_root=repo_root,
    )
    if s1_issues or req_doc is None:
        return {}, [SilIssue("STAGE1", "ICD/requirements validation failed")]

    lib = _load_sil_lib(repo_root)
    mjcf_path = repo_root / "artifacts/sim/robot.mjcf"
    if not mjcf_path.is_file():
        mjcf_path = compile_mjcf(repo_root)

    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    dt = float(model.opt.timestep)  # 0.001 s (1000 Hz)
    issues: list[SilIssue] = []
    results: dict[str, Any] = {}

    def _new_inputs(pan_tgt: float, tilt_tgt: float) -> PanTiltInputs:
        return PanTiltInputs(
            dt_s=dt,
            pan_pos_deg=0.0,
            pan_vel_deg_s=0.0,
            tilt_pos_deg=0.0,
            tilt_vel_deg_s=0.0,
            pan_current_a=0.2,
            tilt_current_a=0.2,
            bus_voltage_v=24.0,
            pcb_temp_c=32.0,
            enc_spi_crc_errors=0,
            estop_ok=True,
            heartbeat_valid=True,
            clear_latched_faults=False,
            mode=CTRL_MODE_POSITION_DEG,
            pan_target_deg=pan_tgt,
            tilt_target_deg=tilt_tgt,
        )

    # --------------------------------------------------------------------------
    # EVAL-NOM-01: Point-to-Point Step & Settle (0 -> +90 deg pan, 0 -> +45 deg tilt)
    # --------------------------------------------------------------------------
    data = mujoco.MjData(model)
    lib.sil_init()
    out = PanTiltOutputs()
    times_ms: list[float] = []
    pan_hist: list[float] = []
    tilt_hist: list[float] = []
    pan_tau_hist: list[float] = []
    tilt_tau_hist: list[float] = []
    max_tau_pan = 0.0
    max_tau_tilt = 0.0
    faults_nom1 = 0

    from cloud.twin.mcap_logger import PanTiltMcapRecorder, write_step_response_svg

    pb: Any = load_product_pb2(repo_root)
    mcap_path = repo_root / "artifacts/sim/sil_step_response.mcap"
    rec: PanTiltMcapRecorder | None = None
    if PanTiltMcapRecorder.is_available():
        rec = PanTiltMcapRecorder(mcap_path, topic_prefix=f"/{icd.product_metadata.id}")
        rec.__enter__()

    try:
        for step_idx in range(1200):  # 1.2 s
            inp = _new_inputs(90.0, 45.0)
            inp.pan_pos_deg = math.degrees(float(data.qpos[0]))
            inp.pan_vel_deg_s = math.degrees(float(data.qvel[0]))
            inp.tilt_pos_deg = math.degrees(float(data.qpos[1]))
            inp.tilt_vel_deg_s = math.degrees(float(data.qvel[1]))
            lib.sil_step(ctypes.byref(inp), ctypes.byref(out))

            data.ctrl[0] = float(out.pan_torque_nm)
            data.ctrl[1] = float(out.tilt_torque_nm)
            mujoco.mj_step(model, data)

            t_ms = (step_idx + 1) * dt * 1000.0
            p_deg = math.degrees(float(data.qpos[0]))
            t_deg = math.degrees(float(data.qpos[1]))
            times_ms.append(t_ms)
            pan_hist.append(p_deg)
            tilt_hist.append(t_deg)
            pan_tau_hist.append(float(out.pan_torque_nm))
            tilt_tau_hist.append(float(out.tilt_torque_nm))
            max_tau_pan = max(max_tau_pan, abs(float(out.pan_torque_nm)))
            max_tau_tilt = max(max_tau_tilt, abs(float(out.tilt_torque_nm)))
            if out.active_fault != 0:
                faults_nom1 += 1

            # Record at 50 Hz (every 20 ticks = ICD_TELEMETRY_PUBLISH_HZ) into Lichtblick .mcap
            if rec is not None and step_idx % 20 == 0:
                frame = pb.TelemetryFrame(
                    timestamp_us=int(t_ms * 1000.0),
                    sequence_id=(step_idx // 20) + 1,
                    mode=pb.CONTROL_MODE_POSITION_DEG,
                    bus_voltage_v=24.0,
                    bus_current_a=0.45,
                    pcb_temp_c=32.0,
                    active_fault=int(out.active_fault),
                    safety_enabled=bool(out.safety_enabled),
                )
                frame.pan.position_deg = p_deg
                frame.pan.torque_nm = float(out.pan_torque_nm)
                frame.tilt.position_deg = t_deg
                frame.tilt.torque_nm = float(out.tilt_torque_nm)
                rec.write_telemetry(frame, int(t_ms * 1e6))
    finally:
        if rec is not None:
            rec.__exit__(None, None, None)

    write_step_response_svg(
        out_path=repo_root / "artifacts/sim/sil_step_response.svg",
        times_ms=times_ms,
        pan_deg=pan_hist,
        tilt_deg=tilt_hist,
        pan_target_deg=90.0,
        tilt_target_deg=45.0,
        pan_tau_nm=pan_tau_hist,
        tilt_tau_nm=tilt_tau_hist,
    )

    pan_m = _compute_step_metrics(times_ms, pan_hist, 90.0, band_deg=1.0)
    tilt_m = _compute_step_metrics(times_ms, tilt_hist, 45.0, band_deg=0.75)
    vt = icd.verification_targets
    nom1_ok = (
        faults_nom1 == 0
        and pan_m["settling_time_ms"] <= vt.max_settling_time_ms
        and tilt_m["settling_time_ms"] <= vt.max_settling_time_ms
        and pan_m["overshoot_pct"] <= vt.max_overshoot_pct
        and tilt_m["overshoot_pct"] <= vt.max_overshoot_pct
        and pan_m["steady_state_error_deg"] <= vt.max_steady_state_error.value
        and tilt_m["steady_state_error_deg"] <= vt.max_steady_state_error.value
    )
    results["EVAL-NOM-01"] = {
        "passed": nom1_ok,
        "pan": pan_m,
        "tilt": tilt_m,
        "peak_torque_nm": {"pan": round(max_tau_pan, 4), "tilt": round(max_tau_tilt, 4)},
        "fault_ticks": faults_nom1,
    }
    if not nom1_ok:
        issues.append(SilIssue("EVAL-NOM-01", f"Step KPIs failed: pan={pan_m}, tilt={tilt_m}"))

    # --------------------------------------------------------------------------
    # EVAL-NOM-02: Coupled Figure-8 Continuous Tracking (2.0 s)
    # --------------------------------------------------------------------------
    data = mujoco.MjData(model)
    lib.sil_init()
    fig8_max_util = 0.0
    fig8_faults = 0
    pan_peak_rating = next(
        j.joint_peak_torque_nm for j in icd.kinematic_chain.joints if j.id == "pan"
    )
    for step_idx in range(2000):
        t = step_idx * dt
        pan_tgt = 60.0 * math.sin(math.pi * t)
        tilt_tgt = 15.0 + 25.0 * math.sin(2.0 * math.pi * t)
        inp = _new_inputs(pan_tgt, tilt_tgt)
        inp.pan_pos_deg = math.degrees(float(data.qpos[0]))
        inp.pan_vel_deg_s = math.degrees(float(data.qvel[0]))
        inp.tilt_pos_deg = math.degrees(float(data.qpos[1]))
        inp.tilt_vel_deg_s = math.degrees(float(data.qvel[1]))
        lib.sil_step(ctypes.byref(inp), ctypes.byref(out))
        data.ctrl[0] = float(out.pan_torque_nm)
        data.ctrl[1] = float(out.tilt_torque_nm)
        mujoco.mj_step(model, data)
        peak_tau = max(abs(float(out.pan_torque_nm)), abs(float(out.tilt_torque_nm)))
        util = 100.0 * peak_tau / pan_peak_rating
        fig8_max_util = max(fig8_max_util, util)
        if out.active_fault != 0:
            fig8_faults += 1

    nom2_ok = fig8_faults == 0 and fig8_max_util <= vt.max_torque_utilization_pct
    results["EVAL-NOM-02"] = {
        "passed": nom2_ok,
        "max_torque_utilization_pct": round(fig8_max_util, 2),
        "fault_ticks": fig8_faults,
    }
    if not nom2_ok:
        issues.append(SilIssue("EVAL-NOM-02", f"Figure-8 failed: util={fig8_max_util:.1f}%"))

    # --------------------------------------------------------------------------
    # EVAL-NOM-03: Boundary Homing & Soft-Stop Clamp Sweep
    # --------------------------------------------------------------------------
    data = mujoco.MjData(model)
    lib.sil_init()
    clamped_seen = False
    max_pan_deg = 0.0
    max_tilt_deg = 0.0
    collisions_nom3 = 0
    for _ in range(1000):
        inp = _new_inputs(175.0, 95.0)  # Intentionally beyond +-165 / +85 soft stops
        inp.pan_pos_deg = math.degrees(float(data.qpos[0]))
        inp.pan_vel_deg_s = math.degrees(float(data.qvel[0]))
        inp.tilt_pos_deg = math.degrees(float(data.qpos[1]))
        inp.tilt_vel_deg_s = math.degrees(float(data.qvel[1]))
        lib.sil_step(ctypes.byref(inp), ctypes.byref(out))
        clamped_seen = clamped_seen or bool(out.soft_limit_clamped)
        data.ctrl[0] = float(out.pan_torque_nm)
        data.ctrl[1] = float(out.tilt_torque_nm)
        mujoco.mj_step(model, data)
        max_pan_deg = max(max_pan_deg, abs(math.degrees(float(data.qpos[0]))))
        max_tilt_deg = max(max_tilt_deg, math.degrees(float(data.qpos[1])))
        if data.ncon > 0 and min(float(data.contact[k].dist) for k in range(data.ncon)) < -0.001:
            collisions_nom3 += 1

    nom3_ok = (
        clamped_seen
        and max_pan_deg <= 168.5
        and max_tilt_deg <= 88.5
        and collisions_nom3 == 0
    )
    results["EVAL-NOM-03"] = {
        "passed": nom3_ok,
        "soft_limit_clamped": clamped_seen,
        "max_pan_deg": round(max_pan_deg, 2),
        "max_tilt_deg": round(max_tilt_deg, 2),
        "self_collisions": collisions_nom3,
    }
    if not nom3_ok:
        issues.append(SilIssue("EVAL-NOM-03", f"Soft-stop check failed: {results['EVAL-NOM-03']}"))

    # --------------------------------------------------------------------------
    # Fault-Injection Matrix (EVAL-FLT-01 .. EVAL-FLT-04)
    # --------------------------------------------------------------------------
    def _run_fault_case(
        case_id: str,
        expected_code: int,
        deadline_ms: float,
        inject_fn: Any,
    ) -> None:
        d = mujoco.MjData(model)
        lib.sil_init()
        o = PanTiltOutputs()
        fault_ms: float | None = None
        inject_step = 80  # Inject at 80 ms into active motion
        for s in range(500):
            inp_f = _new_inputs(60.0, 45.0)
            inp_f.pan_pos_deg = math.degrees(float(d.qpos[0]))
            inp_f.pan_vel_deg_s = math.degrees(float(d.qvel[0]))
            inp_f.tilt_pos_deg = math.degrees(float(d.qpos[1]))
            inp_f.tilt_vel_deg_s = math.degrees(float(d.qvel[1]))
            if s >= inject_step:
                inject_fn(inp_f, d)
            lib.sil_step(ctypes.byref(inp_f), ctypes.byref(o))
            d.ctrl[0] = float(o.pan_torque_nm)
            d.ctrl[1] = float(o.tilt_torque_nm)
            mujoco.mj_step(model, d)
            if s >= inject_step and o.active_fault == expected_code and not o.safety_enabled:
                fault_ms = (s - inject_step) * dt * 1000.0
                break

        ok = fault_ms is not None and fault_ms <= deadline_ms and o.pan_torque_nm == 0.0
        results[case_id] = {
            "passed": ok,
            "expected_fault": FAULT_NAMES[expected_code],
            "observed_fault": FAULT_NAMES.get(int(o.active_fault), str(o.active_fault)),
            "response_ms": round(fault_ms, 2) if fault_ms is not None else None,
            "deadline_ms": deadline_ms,
        }
        if not ok:
            issues.append(SilIssue(case_id, f"Fault interlock failed: {results[case_id]}"))

    # EVAL-FLT-01: Jammed joint / hard stall (lock tilt joint + high phase current)
    def _inject_jam(inp_f: PanTiltInputs, d: Any) -> None:
        d.qvel[1] = 0.0
        inp_f.tilt_vel_deg_s = 0.0
        inp_f.tilt_current_a = 3.2  # > 2.5 A DRV8316 limit

    _run_fault_case("EVAL-FLT-01", 1, 20.0, _inject_jam)

    # EVAL-FLT-02: Encoder SPI CRC dropout
    def _inject_enc_drop(inp_f: PanTiltInputs, _d: Any) -> None:
        inp_f.enc_spi_crc_errors = 3

    _run_fault_case("EVAL-FLT-02", 2, 10.0, _inject_enc_drop)

    # EVAL-FLT-03: 24 V supply rail brownout (< 21.6 V)
    def _inject_brownout(inp_f: PanTiltInputs, _d: Any) -> None:
        inp_f.bus_voltage_v = 19.5

    _run_fault_case("EVAL-FLT-03", 3, 15.0, _inject_brownout)

    # EVAL-FLT-04: CAN heartbeat watchdog timeout (> 250 ms)
    def _inject_can_loss(inp_f: PanTiltInputs, _d: Any) -> None:
        inp_f.heartbeat_valid = False

    _run_fault_case("EVAL-FLT-04", 4, 260.0, _inject_can_loss)

    # --------------------------------------------------------------------------
    # EVAL-FLT-05: +20% Payload (0.60 kg) + +20% Friction/Damping Domain Randomization (R-09)
    # --------------------------------------------------------------------------
    with tempfile.TemporaryDirectory() as tmpdir:
        ov_mjcf = compile_mjcf(
            repo_root,
            payload_mass_kg=icd.kinematic_chain.payload_profile.overload_mass_kg,
            out_mjcf=Path(tmpdir) / "robot_overload.mjcf",
        )
        # Rebase meshdir to absolute artifacts/mcad path for temporary MJCF
        xml_txt = ov_mjcf.read_text(encoding="utf-8").replace(
            'meshdir="../mcad"',
            f'meshdir="{(repo_root / "artifacts/mcad").as_posix()}"',
        )
        ov_mjcf.write_text(xml_txt, encoding="utf-8")
        ov_model = mujoco.MjModel.from_xml_path(str(ov_mjcf))
        # Apply +20% damping & friction domain randomization
        ov_model.dof_damping[:] *= 1.20
        ov_model.dof_frictionloss[:] *= 1.20
        ov_data = mujoco.MjData(ov_model)
        lib.sil_init()
        ov_out = PanTiltOutputs()
        ov_faults = 0
        ov_times: list[float] = []
        ov_tilt: list[float] = []
        for s in range(1200):
            inp_o = _new_inputs(60.0, 45.0)
            inp_o.pan_pos_deg = math.degrees(float(ov_data.qpos[0]))
            inp_o.pan_vel_deg_s = math.degrees(float(ov_data.qvel[0]))
            inp_o.tilt_pos_deg = math.degrees(float(ov_data.qpos[1]))
            inp_o.tilt_vel_deg_s = math.degrees(float(ov_data.qvel[1]))
            lib.sil_step(ctypes.byref(inp_o), ctypes.byref(ov_out))
            ov_data.ctrl[0] = float(ov_out.pan_torque_nm)
            ov_data.ctrl[1] = float(ov_out.tilt_torque_nm)
            mujoco.mj_step(ov_model, ov_data)
            ov_times.append((s + 1) * dt * 1000.0)
            ov_tilt.append(math.degrees(float(ov_data.qpos[1])))
            if ov_out.active_fault != 0:
                ov_faults += 1

        ov_metrics = _compute_step_metrics(ov_times, ov_tilt, 45.0, band_deg=1.0)
        flt5_ok = ov_faults == 0 and ov_metrics["steady_state_error_deg"] <= 0.5
        results["EVAL-FLT-05"] = {
            "passed": flt5_ok,
            "payload_kg": icd.kinematic_chain.payload_profile.overload_mass_kg,
            "domain_randomization": "+20%_damping_and_friction",
            "tilt_metrics": ov_metrics,
            "false_fault_ticks": ov_faults,
        }
        if not flt5_ok:
            issues.append(
                SilIssue("EVAL-FLT-05", f"+20% overload failed: {results['EVAL-FLT-05']}")
            )

    report: dict[str, Any] = {
        "schema_version": "cpf.traceability_report/v0.1",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(repo_root / "spec/icd.yaml"),
        "sil_mode": "host_compiled_hal_with_mujoco",
        "scenarios_total": len(results),
        "scenarios_passed": sum(1 for v in results.values() if v["passed"]),
        "all_passed": len(issues) == 0,
        "scenarios": results,
    }
    report_path = repo_root / "artifacts/sim/traceability_report.json"
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report, issues


def verify_stage6_report(repo_root: Path) -> tuple[dict[str, Any], list[SilIssue]]:
    """Verify committed Stage 6 traceability report freshness and 100% pass status."""
    report_path = repo_root / "artifacts/sim/traceability_report.json"
    if not report_path.is_file():
        return {}, [
            SilIssue("MISSING_REPORT", "artifacts/sim/traceability_report.json missing; run SiL")
        ]
    report: dict[str, Any] = json.loads(report_path.read_text(encoding="utf-8"))
    expected_sha = compute_sha256(repo_root / "spec/icd.yaml")
    issues: list[SilIssue] = []
    if report.get("source_icd_sha256") != expected_sha:
        issues.append(SilIssue("STALE_REPORT", "traceability_report.json SHA != spec/icd.yaml"))
    if not report.get("all_passed", False):
        issues.append(SilIssue("SIL_FAILED", "One or more Stage 6 SiL scenarios failed"))
    return report, issues


def run_hil_dry_run_checks(product_root: Path) -> dict[str, dict[str, Any]]:
    """Run mock-CAN HIL loopback safety checks against compiled pan_tilt_v01 C firmware."""
    lib = _load_sil_lib(product_root)
    lib.sil_init()
    out = PanTiltOutputs()
    checks: dict[str, dict[str, Any]] = {}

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
        "passed": (out.active_fault == 0 and bool(out.safety_enabled) and out.pan_torque_nm > 0),
        "pan_torque_nm": round(float(out.pan_torque_nm), 4),
        "tilt_torque_nm": round(float(out.tilt_torque_nm), 4),
    }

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
    return checks


class PanTiltTwinAdapter:
    """Product-specific live firmware bridge for the generic Viser 3D digital twin."""

    def __init__(self, product_root: Path) -> None:
        self.product_root = product_root
        self.lib = _load_sil_lib(product_root)
        self.lib.sil_init()
        self.out = PanTiltOutputs()
        self.pb: Any = load_product_pb2(product_root)

    def reset(self) -> None:
        self.lib.sil_init()

    def auto_targets(self, sim_t: float) -> dict[str, float]:
        return {
            "pan": 60.0 * math.sin(math.pi * sim_t),
            "tilt": 15.0 + 25.0 * math.sin(2.0 * math.pi * sim_t),
        }

    def step(
        self,
        dt: float,
        qpos: Any,
        qvel: Any,
        targets: dict[str, float],
        faults: dict[str, bool],
        enabled: bool,
        clear_latched: bool,
    ) -> tuple[list[float], dict[str, Any]]:
        inp = PanTiltInputs(
            dt_s=dt,
            pan_pos_deg=math.degrees(float(qpos[0])),
            pan_vel_deg_s=math.degrees(float(qvel[0])),
            tilt_pos_deg=math.degrees(float(qpos[1])),
            tilt_vel_deg_s=math.degrees(float(qvel[1])),
            pan_current_a=3.2 if faults.get("jam", False) else 0.25,
            tilt_current_a=3.2 if faults.get("jam", False) else 0.25,
            bus_voltage_v=19.5 if faults.get("brownout", False) else 24.0,
            pcb_temp_c=32.0,
            enc_spi_crc_errors=3 if faults.get("enc_drop", False) else 0,
            estop_ok=not faults.get("estop", False),
            heartbeat_valid=not faults.get("can_loss", False),
            clear_latched_faults=clear_latched,
            mode=CTRL_MODE_POSITION_DEG if enabled else 0,
            pan_target_deg=float(targets.get("pan", 0.0)),
            tilt_target_deg=float(targets.get("tilt", 0.0)),
        )
        self.lib.sil_step(ctypes.byref(inp), ctypes.byref(self.out))
        efforts = [float(self.out.pan_torque_nm), float(self.out.tilt_torque_nm)]
        pan_deg = math.degrees(float(qpos[0]))
        tilt_deg = math.degrees(float(qpos[1]))
        util_pct = 100.0 * max(abs(efforts[0]), abs(efforts[1])) / 1.53
        fault_name = FAULT_NAMES.get(int(self.out.active_fault), str(self.out.active_fault))
        md = (
            f"- **Pan:** `{pan_deg:+.2f} deg` (`{efforts[0]:+.3f} Nm`)\n"
            f"- **Tilt:** `{tilt_deg:+.2f} deg` (`{efforts[1]:+.3f} Nm`)\n"
            f"- **Peak Torque Util:** `{util_pct:.1f}%` (limit `70%`)\n"
            f"- **VBUS_24V:** `{inp.bus_voltage_v:.1f} V`\n"
            f"- **Safety Enabled:** `{bool(self.out.safety_enabled)}`\n"
            f"- **Active Fault:** `{fault_name}`"
        )
        return efforts, {
            "active_fault": int(self.out.active_fault),
            "safety_enabled": bool(self.out.safety_enabled),
            "bus_voltage_v": inp.bus_voltage_v,
            "markdown": md,
        }

    def build_telemetry_proto(
        self, sim_t: float, seq: int, qpos: Any, efforts: list[float], status: dict[str, Any]
    ) -> Any:
        frame = self.pb.TelemetryFrame(
            timestamp_us=int(sim_t * 1e6),
            sequence_id=seq,
            mode=1,
            bus_voltage_v=float(status["bus_voltage_v"]),
            bus_current_a=0.45,
            pcb_temp_c=32.0,
            active_fault=int(status["active_fault"]),
            safety_enabled=bool(status["safety_enabled"]),
        )
        frame.pan.position_deg = math.degrees(float(qpos[0]))
        frame.pan.torque_nm = float(efforts[0])
        frame.tilt.position_deg = math.degrees(float(qpos[1]))
        frame.tilt.torque_nm = float(efforts[1])
        return frame


def create_twin_controller(product_root: Path) -> PanTiltTwinAdapter:
    return PanTiltTwinAdapter(product_root)
