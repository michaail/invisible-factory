"""Sim-to-Real joint friction & damping calibration (`R-09`, `factory sim calibrate`).

Fits viscous damping `b` and Coulomb friction `f_c` for both revolute (`rad/s`, `Nm`)
and prismatic (`m/s`, `N`) joints from logged bench sweep samples using pure-Python
normal equations (zero heavy dependencies required on host).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal


@dataclass(frozen=True)
class CalibrationResult:
    joint_id: str
    joint_type: Literal["revolute", "prismatic"]
    estimated_damping: float
    estimated_friction: float
    rmse: float
    sample_count: int

    @property
    def estimated_damping_nm_s_rad(self) -> float:
        return self.estimated_damping

    @property
    def estimated_friction_nm(self) -> float:
        return self.estimated_friction

    @property
    def rmse_nm(self) -> float:
        return self.rmse


def calibrate_joint_friction_damping(
    samples: list[dict[str, float]],
    joint_id: str = "primary",
    min_speed_rad_s: float = 0.05,
    joint_type: Literal["revolute", "prismatic"] = "revolute",
) -> CalibrationResult:
    """Estimate viscous damping and Coulomb friction via 2x2 least-squares regression."""
    s_vv = 0.0
    s_vs = 0.0
    s_ss = 0.0
    s_vy = 0.0
    s_sy = 0.0
    used: list[tuple[float, float, float]] = []

    vel_key = "velocity_m_s" if joint_type == "prismatic" else "velocity_rad_s"
    eff_key = "net_friction_force_n" if joint_type == "prismatic" else "net_friction_torque_nm"

    for row in samples:
        qd = float(row.get(vel_key, row.get("velocity_rad_s", 0.0)))
        if abs(qd) < min_speed_rad_s:
            continue
        sgn = 1.0 if qd > 0.0 else -1.0
        y = float(row.get(eff_key, row.get("net_friction_torque_nm", 0.0)))
        s_vv += qd * qd
        s_vs += qd * sgn
        s_ss += sgn * sgn
        s_vy += qd * y
        s_sy += sgn * y
        used.append((qd, sgn, y))

    if len(used) < 4:
        raise ValueError(f"Need at least 4 moving samples (|qd| >= {min_speed_rad_s})")

    det = s_vv * s_ss - s_vs * s_vs
    if abs(det) < 1e-12:
        raise ValueError("Degenerate calibration sweep: provide multiple distinct joint speeds")

    damping = max(0.0, (s_ss * s_vy - s_vs * s_sy) / det)
    friction = max(0.0, (-s_vs * s_vy + s_vv * s_sy) / det)

    sq_err = sum((y - (damping * qd + friction * sgn)) ** 2 for qd, sgn, y in used)
    rmse = math.sqrt(sq_err / len(used))

    return CalibrationResult(
        joint_id=joint_id,
        joint_type=joint_type,
        estimated_damping=round(damping, 6),
        estimated_friction=round(friction, 6),
        rmse=round(rmse, 6),
        sample_count=len(used),
    )


def run_calibration_from_file(repo_root: Path, log_path: Path) -> dict[str, Any]:
    """Load JSON bench sweep log and write `artifacts/sim/calibration_report.json`."""
    payload: dict[str, Any] = json.loads(log_path.read_text(encoding="utf-8"))
    results: dict[str, Any] = {}
    for joint_id, samples in dict(payload.get("joints", {})).items():
        jtype: Literal["revolute", "prismatic"] = (
            "prismatic" if (samples and "velocity_m_s" in samples[0]) else "revolute"
        )
        res = calibrate_joint_friction_damping(samples, joint_id=joint_id, joint_type=jtype)
        results[joint_id] = {
            "joint_type": jtype,
            "estimated_damping_nm_s_rad": res.estimated_damping,
            "estimated_friction_nm": res.estimated_friction,
            "estimated_damping": res.estimated_damping,
            "estimated_friction": res.estimated_friction,
            "rmse_nm": res.rmse,
            "sample_count": res.sample_count,
        }

    report = {
        "schema_version": "cpf.calibration_report/v0.3",
        "source_log": str(log_path),
        "calibrated_joints": results,
    }
    out_path = repo_root / "artifacts/sim/calibration_report.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report
