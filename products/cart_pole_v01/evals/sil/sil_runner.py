"""Stage 6 (`6_sil_and_hil_eval_suite`) closed-loop MuJoCo + C LQR SiL runner (`cart_pole_v01`).

Links `artifacts/firmware/libcart_pole_v01_core` via ctypes against `artifacts/sim/robot.mjcf`
and executes all 3 nominal balancing/tracking scenarios + 5 fault-injection scenarios defined in
`spec/requirements.yaml`, emitting `traceability_report.json`, `sil_step_response.svg`, and
`sil_step_response.mcap`.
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
CTRL_MODE_LQR_BALANCE = 1

FAULT_NAMES: dict[int, str] = {
    0: "FAULT_NONE",
    1: "FAULT_CART_OVERCURRENT",
    2: "FAULT_ENCODER_DROPOUT",
    3: "FAULT_BUS_BROWNOUT",
    4: "FAULT_CAN_HEARTBEAT_TIMEOUT",
    5: "FAULT_THERMAL_LIMIT",
    6: "FAULT_RAIL_LIMIT_TRIPPED",
    7: "FAULT_HARDWARE_ESTOP",
}


class CartPoleInputs(ctypes.Structure):
    _fields_ = [
        ("dt_s", ctypes.c_float),
        ("cart_pos_mm", ctypes.c_float),
        ("cart_vel_mm_s", ctypes.c_float),
        ("pend_pos_deg", ctypes.c_float),
        ("pend_vel_deg_s", ctypes.c_float),
        ("cart_current_a", ctypes.c_float),
        ("bus_voltage_v", ctypes.c_float),
        ("pcb_temp_c", ctypes.c_float),
        ("enc_spi_crc_errors", ctypes.c_uint32),
        ("limit_left_ok", ctypes.c_bool),
        ("limit_right_ok", ctypes.c_bool),
        ("estop_ok", ctypes.c_bool),
        ("heartbeat_valid", ctypes.c_bool),
        ("clear_latched_faults", ctypes.c_bool),
        ("mode", ctypes.c_uint32),
        ("cart_target_mm", ctypes.c_float),
    ]


class CartPoleOutputs(ctypes.Structure):
    _fields_ = [
        ("cart_force_n", ctypes.c_float),
        ("active_fault", ctypes.c_int32),
        ("safety_enabled", ctypes.c_bool),
        ("soft_limit_clamped", ctypes.c_bool),
    ]


@dataclass(frozen=True)
class SilIssue:
    scenario_id: str
    message: str


def _load_sil_lib(product_root: Path) -> ctypes.CDLL:
    lib_path = build_native_sil_library(product_root)
    lib = ctypes.CDLL(str(lib_path))
    lib.sil_init.argtypes = []
    lib.sil_init.restype = None
    lib.sil_step.argtypes = [ctypes.POINTER(CartPoleInputs), ctypes.POINTER(CartPoleOutputs)]
    lib.sil_step.restype = None
    return lib


def _write_cart_pole_svg(
    out_path: Path,
    times_ms: list[float],
    cart_mm: list[float],
    pend_deg: list[float],
    force_n: list[float],
) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    w, h = 880, 480
    pad_l, pad_r = 68, 28
    plot_w = w - pad_l - pad_r
    max_t = max(times_ms[-1], 1.0) if times_ms else 2000.0

    def _poly(ys: list[float], y_min: float, y_max: float, top: float, height: float) -> str:
        pts: list[str] = []
        step = max(1, len(times_ms) // 300)
        for idx in range(0, len(times_ms), step):
            x = pad_l + (times_ms[idx] / max_t) * plot_w
            norm = (ys[idx] - y_min) / max(y_max - y_min, 1e-6)
            y = top + height - max(0.0, min(1.0, norm)) * height
            pts.append(f"{x:.1f},{y:.1f}")
        return " ".join(pts)

    p1_top, p1_h = 46.0, 175.0
    p2_top, p2_h = 268.0, 165.0
    pend_pts = _poly(pend_deg, -15.0, 15.0, p1_top, p1_h)
    cart_pts = _poly(cart_mm, -100.0, 100.0, p1_top, p1_h)
    force_pts = _poly(force_n, -22.0, 22.0, p2_top, p2_h)

    svg = "\n".join(
        [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
            f'viewBox="0 0 {w} {h}">',
            '  <rect width="100%" height="100%" fill="#0f172a"/>',
            f'  <text x="{pad_l}" y="28" fill="#f8fafc" font-family="monospace" '
            'font-size="15" font-weight="bold">',
            "    cart_pole_v01 — Stage 6 Closed-Loop LQR Balancing SiL (EVAL-NOM-01)",
            "  </text>",
            f'  <rect x="{pad_l}" y="{p1_top}" width="{plot_w}" height="{p1_h}" '
            'fill="#1e293b" stroke="#334155"/>',
            f'  <polyline fill="none" stroke="#fb923c" stroke-width="2.2" points="{pend_pts}"/>',
            f'  <polyline fill="none" stroke="#38bdf8" stroke-width="2.0" points="{cart_pts}"/>',
            f'  <text x="{pad_l + 8}" y="{p1_top + 18}" fill="#fb923c" '
            'font-family="monospace" font-size="12">Pendulum Angle (+/-15 deg)</text>',
            f'  <text x="{pad_l + 240}" y="{p1_top + 18}" fill="#38bdf8" '
            'font-family="monospace" font-size="12">Cart Pos (+/-100 mm)</text>',
            f'  <rect x="{pad_l}" y="{p2_top}" width="{plot_w}" height="{p2_h}" '
            'fill="#1e293b" stroke="#334155"/>',
            f'  <polyline fill="none" stroke="#34d399" stroke-width="2.0" points="{force_pts}"/>',
            f'  <text x="{pad_l + 8}" y="{p2_top + 18}" fill="#34d399" '
            'font-family="monospace" font-size="12">Cart Force (N, limit +/-19.0 N)</text>',
            "</svg>",
        ]
    ) + "\n"
    out_path.write_text(svg, encoding="utf-8")
    return out_path


def run_sil_eval_suite(product_root: Path) -> tuple[dict[str, Any], list[SilIssue]]:
    """Run 3 nominal LQR balance/step/impulse scenarios + 5 fault-injection scenarios."""
    import mujoco  # type: ignore[import-not-found]

    from cloud.twin.mcap_logger import PanTiltMcapRecorder
    from factory.sim.mjcf_compiler import compile_mjcf

    icd, req_doc, s1_issues = load_and_validate_icd(
        product_root / "spec/icd.yaml",
        product_root / "spec/requirements.yaml",
        repo_root=product_root,
    )
    if s1_issues or req_doc is None:
        return {}, [SilIssue("STAGE1", "ICD/requirements validation failed")]

    lib = _load_sil_lib(product_root)
    mjcf_path = product_root / "artifacts/sim/robot.mjcf"
    if not mjcf_path.is_file():
        mjcf_path = compile_mjcf(product_root)

    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    dt = float(model.opt.timestep)
    issues: list[SilIssue] = []
    results: dict[str, Any] = {}
    cart_peak_force = next(
        j.joint_peak_force_n for j in icd.kinematic_chain.joints if j.id == "cart"
    )
    vt = icd.verification_targets

    def _new_inp(cart_tgt_mm: float = 0.0) -> CartPoleInputs:
        return CartPoleInputs(
            dt_s=dt,
            cart_pos_mm=0.0,
            cart_vel_mm_s=0.0,
            pend_pos_deg=0.0,
            pend_vel_deg_s=0.0,
            cart_current_a=0.4,
            bus_voltage_v=24.0,
            pcb_temp_c=32.0,
            enc_spi_crc_errors=0,
            limit_left_ok=True,
            limit_right_ok=True,
            estop_ok=True,
            heartbeat_valid=True,
            clear_latched_faults=False,
            mode=CTRL_MODE_LQR_BALANCE,
            cart_target_mm=cart_tgt_mm,
        )

    # --------------------------------------------------------------------------
    # EVAL-NOM-01: Upright Stabilization from +8 deg Initial Lean (2.0 s)
    # --------------------------------------------------------------------------
    data = mujoco.MjData(model)
    data.qpos[1] = math.radians(8.0)
    mujoco.mj_forward(model, data)
    lib.sil_init()
    out = CartPoleOutputs()

    times_ms: list[float] = []
    cart_hist: list[float] = []
    pend_hist: list[float] = []
    force_hist: list[float] = []
    peak_force = 0.0
    faults_nom1 = 0

    pb: Any = load_product_pb2(product_root)
    mcap_path = product_root / "artifacts/sim/sil_step_response.mcap"
    rec: PanTiltMcapRecorder | None = None
    if PanTiltMcapRecorder.is_available():
        rec = PanTiltMcapRecorder(mcap_path, topic_prefix="/cart_pole_v01")
        rec.__enter__()

    try:
        for s in range(2000):
            inp = _new_inp(0.0)
            inp.cart_pos_mm = float(data.qpos[0]) * 1000.0
            inp.cart_vel_mm_s = float(data.qvel[0]) * 1000.0
            inp.pend_pos_deg = math.degrees(float(data.qpos[1]))
            inp.pend_vel_deg_s = math.degrees(float(data.qvel[1]))
            lib.sil_step(ctypes.byref(inp), ctypes.byref(out))
            data.ctrl[0] = float(out.cart_force_n)
            mujoco.mj_step(model, data)

            t_ms = (s + 1) * dt * 1000.0
            c_mm = float(data.qpos[0]) * 1000.0
            p_deg = math.degrees(float(data.qpos[1]))
            times_ms.append(t_ms)
            cart_hist.append(c_mm)
            pend_hist.append(p_deg)
            force_hist.append(float(out.cart_force_n))
            peak_force = max(peak_force, abs(float(out.cart_force_n)))
            if out.active_fault != 0:
                faults_nom1 += 1

            if rec is not None and s % 20 == 0:
                frame = pb.TelemetryFrame(
                    timestamp_us=int(t_ms * 1000.0),
                    sequence_id=(s // 20) + 1,
                    mode=1,
                    bus_voltage_v=24.0,
                    bus_current_a=0.5,
                    pcb_temp_c=32.0,
                    active_fault=int(out.active_fault),
                    safety_enabled=bool(out.safety_enabled),
                )
                frame.cart.position = c_mm
                frame.cart.effort = float(out.cart_force_n)
                frame.pendulum.position = p_deg
                rec.write_telemetry(frame, int(t_ms * 1e6))
    finally:
        if rec is not None:
            rec.__exit__(None, None, None)

    _write_cart_pole_svg(
        product_root / "artifacts/sim/sil_step_response.svg",
        times_ms,
        cart_hist,
        pend_hist,
        force_hist,
    )

    settling_ms = 0.0
    for t_ms, p_deg in zip(times_ms, pend_hist, strict=True):
        if abs(p_deg) > 0.5:
            settling_ms = t_ms
    final_pend_deg = abs(pend_hist[-1])
    final_cart_mm = abs(cart_hist[-1])
    util_nom1 = 100.0 * peak_force / cart_peak_force
    nom1_ok = (
        faults_nom1 == 0
        and settling_ms <= vt.max_settling_time_ms
        and final_pend_deg <= 0.5
        and final_cart_mm <= vt.max_steady_state_error.value
        and util_nom1 <= vt.max_torque_utilization_pct
    )
    results["EVAL-NOM-01"] = {
        "passed": nom1_ok,
        "settling_time_ms": round(settling_ms, 2),
        "final_pendulum_deg": round(final_pend_deg, 4),
        "final_cart_err_mm": round(final_cart_mm, 3),
        "peak_force_n": round(peak_force, 3),
        "force_utilization_pct": round(util_nom1, 2),
    }
    if not nom1_ok:
        issues.append(
            SilIssue("EVAL-NOM-01", f"Upright stabilization failed: {results['EVAL-NOM-01']}")
        )

    # --------------------------------------------------------------------------
    # EVAL-NOM-02: Balanced Cart Position Step (0 -> +70 mm, 2.5 s)
    # --------------------------------------------------------------------------
    data = mujoco.MjData(model)
    lib.sil_init()
    max_lean_step = 0.0
    peak_force_step = 0.0
    for _ in range(2500):
        inp = _new_inp(70.0)
        inp.cart_pos_mm = float(data.qpos[0]) * 1000.0
        inp.cart_vel_mm_s = float(data.qvel[0]) * 1000.0
        inp.pend_pos_deg = math.degrees(float(data.qpos[1]))
        inp.pend_vel_deg_s = math.degrees(float(data.qvel[1]))
        lib.sil_step(ctypes.byref(inp), ctypes.byref(out))
        data.ctrl[0] = float(out.cart_force_n)
        mujoco.mj_step(model, data)
        max_lean_step = max(max_lean_step, abs(math.degrees(float(data.qpos[1]))))
        peak_force_step = max(peak_force_step, abs(float(out.cart_force_n)))

    final_x_step = float(data.qpos[0]) * 1000.0
    final_p_step = abs(math.degrees(float(data.qpos[1])))
    nom2_ok = (
        abs(final_x_step - 70.0) <= vt.max_steady_state_error.value
        and final_p_step <= 0.5
        and max_lean_step <= 18.0
        and (100.0 * peak_force_step / cart_peak_force) <= vt.max_torque_utilization_pct
    )
    results["EVAL-NOM-02"] = {
        "passed": nom2_ok,
        "final_cart_mm": round(final_x_step, 3),
        "final_pendulum_deg": round(final_p_step, 4),
        "max_transient_lean_deg": round(max_lean_step, 2),
        "peak_force_n": round(peak_force_step, 3),
    }
    if not nom2_ok:
        issues.append(SilIssue("EVAL-NOM-02", f"Balanced step failed: {results['EVAL-NOM-02']}"))

    # --------------------------------------------------------------------------
    # EVAL-NOM-03: Lateral Impulse Disturbance Recovery (+0.6 rad/s kick at t=0.2 s)
    # --------------------------------------------------------------------------
    data = mujoco.MjData(model)
    lib.sil_init()
    max_cart_travel = 0.0
    for s in range(2200):
        if s == 200:
            data.qvel[1] += 0.6
        inp = _new_inp(0.0)
        inp.cart_pos_mm = float(data.qpos[0]) * 1000.0
        inp.cart_vel_mm_s = float(data.qvel[0]) * 1000.0
        inp.pend_pos_deg = math.degrees(float(data.qpos[1]))
        inp.pend_vel_deg_s = math.degrees(float(data.qvel[1]))
        lib.sil_step(ctypes.byref(inp), ctypes.byref(out))
        data.ctrl[0] = float(out.cart_force_n)
        mujoco.mj_step(model, data)
        max_cart_travel = max(max_cart_travel, abs(float(data.qpos[0]) * 1000.0))

    final_p_imp = abs(math.degrees(float(data.qpos[1])))
    nom3_ok = final_p_imp <= 0.5 and max_cart_travel <= 170.0
    results["EVAL-NOM-03"] = {
        "passed": nom3_ok,
        "final_pendulum_deg": round(final_p_imp, 4),
        "max_cart_excursion_mm": round(max_cart_travel, 2),
    }
    if not nom3_ok:
        issues.append(SilIssue("EVAL-NOM-03", f"Impulse recovery failed: {results['EVAL-NOM-03']}"))

    # --------------------------------------------------------------------------
    # Fault-Injection Matrix (EVAL-FLT-01 .. EVAL-FLT-04)
    # --------------------------------------------------------------------------
    def _run_fault(case_id: str, expected_code: int, deadline_ms: float, inject_fn: Any) -> None:
        d = mujoco.MjData(model)
        d.qpos[1] = math.radians(3.0)
        lib.sil_init()
        o = CartPoleOutputs()
        fault_ms: float | None = None
        inject_step = 50
        for s in range(450):
            inp_f = _new_inp(0.0)
            inp_f.cart_pos_mm = float(d.qpos[0]) * 1000.0
            inp_f.cart_vel_mm_s = float(d.qvel[0]) * 1000.0
            inp_f.pend_pos_deg = math.degrees(float(d.qpos[1]))
            inp_f.pend_vel_deg_s = math.degrees(float(d.qvel[1]))
            if s >= inject_step:
                inject_fn(inp_f)
            lib.sil_step(ctypes.byref(inp_f), ctypes.byref(o))
            d.ctrl[0] = float(o.cart_force_n)
            mujoco.mj_step(model, d)
            if s >= inject_step and o.active_fault == expected_code and not o.safety_enabled:
                fault_ms = (s - inject_step) * dt * 1000.0
                break
        ok = fault_ms is not None and fault_ms <= deadline_ms and o.cart_force_n == 0.0
        results[case_id] = {
            "passed": ok,
            "expected_fault": FAULT_NAMES[expected_code],
            "observed_fault": FAULT_NAMES.get(int(o.active_fault), str(o.active_fault)),
            "response_ms": round(fault_ms, 2) if fault_ms is not None else None,
            "deadline_ms": deadline_ms,
        }
        if not ok:
            issues.append(SilIssue(case_id, f"Fault interlock failed: {results[case_id]}"))

    def _inj_oc(i: CartPoleInputs) -> None:
        i.cart_current_a = 3.6

    def _inj_enc(i: CartPoleInputs) -> None:
        i.enc_spi_crc_errors = 3

    def _inj_uvlo(i: CartPoleInputs) -> None:
        i.bus_voltage_v = 19.5

    def _inj_hb(i: CartPoleInputs) -> None:
        i.heartbeat_valid = False

    _run_fault("EVAL-FLT-01", 1, 20.0, _inj_oc)
    _run_fault("EVAL-FLT-02", 2, 10.0, _inj_enc)
    _run_fault("EVAL-FLT-03", 3, 15.0, _inj_uvlo)
    _run_fault("EVAL-FLT-04", 4, 260.0, _inj_hb)

    # --------------------------------------------------------------------------
    # EVAL-FLT-05: +20% Bob Overload (0.24 kg) + +20% Damping/Friction Randomization
    # --------------------------------------------------------------------------
    with tempfile.TemporaryDirectory() as tmpdir:
        ov_mjcf = compile_mjcf(
            product_root,
            payload_mass_kg=icd.kinematic_chain.payload_profile.overload_mass_kg,
            out_mjcf=Path(tmpdir) / "robot_overload.mjcf",
        )
        xml_txt = ov_mjcf.read_text(encoding="utf-8").replace(
            'meshdir="../mcad"',
            f'meshdir="{(product_root / "artifacts/mcad").as_posix()}"',
        )
        ov_mjcf.write_text(xml_txt, encoding="utf-8")
        ov_model = mujoco.MjModel.from_xml_path(str(ov_mjcf))
        ov_model.dof_damping[:] *= 1.20
        ov_model.dof_frictionloss[:] *= 1.20
        ov_data = mujoco.MjData(ov_model)
        ov_data.qpos[1] = math.radians(6.0)
        mujoco.mj_forward(ov_model, ov_data)
        lib.sil_init()
        ov_out = CartPoleOutputs()
        ov_faults = 0
        for _ in range(2000):
            inp_o = _new_inp(0.0)
            inp_o.cart_pos_mm = float(ov_data.qpos[0]) * 1000.0
            inp_o.cart_vel_mm_s = float(ov_data.qvel[0]) * 1000.0
            inp_o.pend_pos_deg = math.degrees(float(ov_data.qpos[1]))
            inp_o.pend_vel_deg_s = math.degrees(float(ov_data.qvel[1]))
            lib.sil_step(ctypes.byref(inp_o), ctypes.byref(ov_out))
            ov_data.ctrl[0] = float(ov_out.cart_force_n)
            mujoco.mj_step(ov_model, ov_data)
            if ov_out.active_fault != 0:
                ov_faults += 1

        ov_pend = abs(math.degrees(float(ov_data.qpos[1])))
        flt5_ok = ov_faults == 0 and ov_pend <= 0.5
        results["EVAL-FLT-05"] = {
            "passed": flt5_ok,
            "payload_kg": icd.kinematic_chain.payload_profile.overload_mass_kg,
            "domain_randomization": "+20%_damping_and_friction",
            "final_pendulum_deg": round(ov_pend, 4),
            "false_fault_ticks": ov_faults,
        }
        if not flt5_ok:
            issues.append(
                SilIssue("EVAL-FLT-05", f"+20% overload failed: {results['EVAL-FLT-05']}")
            )

    report: dict[str, Any] = {
        "schema_version": "cpf.traceability_report/v0.1",
        "product_id": icd.product_metadata.id,
        "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
        "sil_mode": "host_compiled_hal_with_mujoco",
        "scenarios_total": len(results),
        "scenarios_passed": sum(1 for v in results.values() if v["passed"]),
        "all_passed": len(issues) == 0,
        "scenarios": results,
    }
    report_path = product_root / "artifacts/sim/traceability_report.json"
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report, issues


def verify_stage6_report(product_root: Path) -> tuple[dict[str, Any], list[SilIssue]]:
    report_path = product_root / "artifacts/sim/traceability_report.json"
    if not report_path.is_file():
        return {}, [SilIssue("MISSING_REPORT", "artifacts/sim/traceability_report.json missing")]
    report: dict[str, Any] = json.loads(report_path.read_text(encoding="utf-8"))
    expected_sha = compute_sha256(product_root / "spec/icd.yaml")
    issues: list[SilIssue] = []
    if report.get("source_icd_sha256") != expected_sha:
        issues.append(SilIssue("STALE_REPORT", "traceability_report.json SHA != spec/icd.yaml"))
    if not report.get("all_passed", False):
        issues.append(SilIssue("SIL_FAILED", "One or more Stage 6 SiL scenarios failed"))
    return report, issues


def run_hil_dry_run_checks(product_root: Path) -> dict[str, dict[str, Any]]:
    """Run mock-CAN HIL loopback safety checks against compiled cart_pole_v01 C firmware."""
    lib = _load_sil_lib(product_root)
    lib.sil_init()
    out = CartPoleOutputs()
    checks: dict[str, dict[str, Any]] = {}

    estop_in = CartPoleInputs(
        dt_s=0.001,
        pend_pos_deg=5.0,
        bus_voltage_v=24.0,
        pcb_temp_c=30.0,
        limit_left_ok=True,
        limit_right_ok=True,
        estop_ok=False,
        heartbeat_valid=True,
        mode=CTRL_MODE_LQR_BALANCE,
    )
    lib.sil_step(ctypes.byref(estop_in), ctypes.byref(out))
    checks["hil_estop_gate"] = {
        "passed": (out.active_fault == 7 and not out.safety_enabled and out.cart_force_n == 0.0),
        "fault": FAULT_NAMES.get(int(out.active_fault), str(out.active_fault)),
    }

    run_in = CartPoleInputs(
        dt_s=0.001,
        pend_pos_deg=5.0,
        bus_voltage_v=24.0,
        pcb_temp_c=30.0,
        limit_left_ok=True,
        limit_right_ok=True,
        estop_ok=True,
        heartbeat_valid=True,
        clear_latched_faults=True,
        mode=CTRL_MODE_LQR_BALANCE,
    )
    lib.sil_step(ctypes.byref(run_in), ctypes.byref(out))
    checks["hil_nominal_lqr_loopback"] = {
        "passed": (out.active_fault == 0 and bool(out.safety_enabled) and out.cart_force_n > 0.0),
        "cart_force_n": round(float(out.cart_force_n), 4),
    }

    for _ in range(5):
        brow_in = CartPoleInputs(
            dt_s=0.001,
            pend_pos_deg=5.0,
            bus_voltage_v=19.5,
            pcb_temp_c=30.0,
            limit_left_ok=True,
            limit_right_ok=True,
            estop_ok=True,
            heartbeat_valid=True,
            mode=CTRL_MODE_LQR_BALANCE,
        )
        lib.sil_step(ctypes.byref(brow_in), ctypes.byref(out))
    checks["hil_psu_brownout_trip"] = {
        "passed": (out.active_fault == 3 and not out.safety_enabled),
        "fault": FAULT_NAMES.get(int(out.active_fault), str(out.active_fault)),
    }
    return checks


class CartPoleTwinAdapter:
    """Product-specific live LQR firmware bridge for the generic Viser 3D digital twin."""

    def __init__(self, product_root: Path) -> None:
        self.product_root = product_root
        self.lib = _load_sil_lib(product_root)
        self.lib.sil_init()
        self.out = CartPoleOutputs()
        self.pb: Any = load_product_pb2(product_root)

    def reset(self) -> None:
        self.lib.sil_init()

    def auto_targets(self, sim_t: float) -> dict[str, float]:
        return {"cart": 75.0 * math.sin(0.8 * math.pi * sim_t)}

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
        inp = CartPoleInputs(
            dt_s=dt,
            cart_pos_mm=float(qpos[0]) * 1000.0,
            cart_vel_mm_s=float(qvel[0]) * 1000.0,
            pend_pos_deg=math.degrees(float(qpos[1])),
            pend_vel_deg_s=math.degrees(float(qvel[1])),
            cart_current_a=3.6 if faults.get("jam", False) else 0.4,
            bus_voltage_v=19.5 if faults.get("brownout", False) else 24.0,
            pcb_temp_c=32.0,
            enc_spi_crc_errors=3 if faults.get("enc_drop", False) else 0,
            limit_left_ok=True,
            limit_right_ok=True,
            estop_ok=not faults.get("estop", False),
            heartbeat_valid=not faults.get("can_loss", False),
            clear_latched_faults=clear_latched,
            mode=CTRL_MODE_LQR_BALANCE if enabled else CTRL_MODE_DISABLED,
            cart_target_mm=float(targets.get("cart", 0.0)),
        )
        self.lib.sil_step(ctypes.byref(inp), ctypes.byref(self.out))
        force_n = float(self.out.cart_force_n)
        util_pct = 100.0 * abs(force_n) / 28.0
        fault_name = FAULT_NAMES.get(int(self.out.active_fault), str(self.out.active_fault))
        md = (
            f"- **Cart Pos:** `{inp.cart_pos_mm:+.1f} mm` (`{force_n:+.2f} N`)\n"
            f"- **Pendulum:** `{inp.pend_pos_deg:+.2f} deg` (`{inp.pend_vel_deg_s:+.1f} deg/s`)\n"
            f"- **Force Util:** `{util_pct:.1f}%` (limit `70%`)\n"
            f"- **VBUS_24V:** `{inp.bus_voltage_v:.1f} V`\n"
            f"- **Safety Enabled:** `{bool(self.out.safety_enabled)}`\n"
            f"- **Active Fault:** `{fault_name}`"
        )
        return [force_n], {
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
            bus_current_a=0.5,
            pcb_temp_c=32.0,
            active_fault=int(status["active_fault"]),
            safety_enabled=bool(status["safety_enabled"]),
        )
        frame.cart.position = float(qpos[0]) * 1000.0
        frame.cart.effort = float(efforts[0])
        frame.pendulum.position = math.degrees(float(qpos[1]))
        return frame


def create_twin_controller(product_root: Path) -> CartPoleTwinAdapter:
    return CartPoleTwinAdapter(product_root)
