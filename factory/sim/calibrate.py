"""Sim-to-Real joint friction & damping calibration (`R-09`, `factory sim calibrate`).

Fits viscous damping `b` (Nm*s/rad) and Coulomb friction `tau_c` (Nm) from logged
bench sweep samples:
    tau_net = tau_applied - I * qdd - tau_gravity = b * qd + tau_c * sign(qd)
using pure-Python normal equations (zero heavy dependencies required on host).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class CalibrationResult:
    joint_id: str
    estimated_damping_nm_s_rad: float
    estimated_friction_nm: float
    rmse_nm: float
    sample_count: int


def calibrate_joint_friction_damping(
    samples: list[dict[str, float]],
    joint_id: str = "tilt",
    min_speed_rad_s: float = 0.05,
) -> CalibrationResult:
    """Estimate viscous damping and Coulomb friction via 2x2 least-squares regression."""
    s_vv = 0.0
    s_vs = 0.0
    s_ss = 0.0
    s_vy = 0.0
    s_sy = 0.0
    used: list[tuple[float, float, float]] = []

    for row in samples:
        qd = float(row["velocity_rad_s"])
        if abs(qd) < min_speed_rad_s:
            continue
        sgn = 1.0 if qd > 0.0 else -1.0
        y = float(row["net_friction_torque_nm"])
        s_vv += qd * qd
        s_vs += qd * sgn
        s_ss += sgn * sgn
        s_vy += qd * y
        s_sy += sgn * y
        used.append((qd, sgn, y))

    if len(used) < 4:
        raise ValueError(f"Need at least 4 moving samples (|qd| >= {min_speed_rad_s} rad/s)")

    det = s_vv * s_ss - s_vs * s_vs
    if abs(det) < 1e-12:
        raise ValueError("Degenerate calibration sweep: provide multiple distinct joint speeds")

    damping = max(0.0, (s_ss * s_vy - s_vs * s_sy) / det)
    friction = max(0.0, (-s_vs * s_vy + s_vv * s_sy) / det)

    sq_err = sum((y - (damping * qd + friction * sgn)) ** 2 for qd, sgn, y in used)
    rmse = math.sqrt(sq_err / len(used))

    return CalibrationResult(
        joint_id=joint_id,
        estimated_damping_nm_s_rad=round(damping, 6),
        estimated_friction_nm=round(friction, 6),
        rmse_nm=round(rmse, 6),
        sample_count=len(used),
    )


def run_calibration_from_file(repo_root: Path, log_path: Path) -> dict[str, Any]:
    """Load JSON bench sweep log and write `artifacts/sim/calibration_report.json`."""
    payload: dict[str, Any] = json.loads(log_path.read_text(encoding="utf-8"))
    results: dict[str, Any] = {}
    for joint_id, samples in dict(payload.get("joints", {})).items():
        res = calibrate_joint_friction_damping(samples, joint_id=joint_id)
        results[joint_id] = {
            "estimated_damping_nm_s_rad": res.estimated_damping_nm_s_rad,
            "estimated_friction_nm": res.estimated_friction_nm,
            "rmse_nm": res.rmse_nm,
            "sample_count": res.sample_count,
        }

    report = {
        "schema_version": "cpf.calibration_report/v0.2",
        "source_log": str(log_path),
        "calibrated_joints": results,
    }
    out_path = repo_root / "artifacts/sim/calibration_report.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report
