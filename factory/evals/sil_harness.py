"""Shared Stage 6 SiL evaluation harness, report checker, overload MJCF helper & SVG plots."""

from __future__ import annotations

import json
import tempfile
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from factory.icd.validator import compute_sha256


@dataclass(frozen=True)
class SilIssue:
    scenario_id: str
    message: str


def verify_stage6_report(product_root: Path) -> tuple[dict[str, Any], list[SilIssue]]:
    """Verify committed Stage 6 traceability report freshness and 100% pass status."""
    report_path = product_root / "artifacts/sim/traceability_report.json"
    if not report_path.is_file():
        return {}, [
            SilIssue("MISSING_REPORT", "artifacts/sim/traceability_report.json missing; run SiL")
        ]
    report: dict[str, Any] = json.loads(report_path.read_text(encoding="utf-8"))
    expected_sha = compute_sha256(product_root / "spec/icd.yaml")
    issues: list[SilIssue] = []
    if report.get("source_icd_sha256") != expected_sha:
        issues.append(SilIssue("STALE_REPORT", "traceability_report.json SHA != spec/icd.yaml"))
    if not report.get("all_passed", False):
        issues.append(SilIssue("SIL_FAILED", "One or more Stage 6 SiL scenarios failed"))
    return report, issues


def write_traceability_report(
    product_root: Path,
    *,
    product_id: str,
    sil_mode: str,
    scenarios: dict[str, Any],
    issues: list[SilIssue],
) -> dict[str, Any]:
    """Write canonical `artifacts/sim/traceability_report.json` with SHA-256 provenance."""
    report: dict[str, Any] = {
        "schema_version": "cpf.traceability_report/v0.2",
        "product_id": product_id,
        "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
        "sil_mode": sil_mode,
        "scenarios_total": len(scenarios),
        "scenarios_passed": sum(1 for v in scenarios.values() if v.get("passed")),
        "all_passed": len(issues) == 0,
        "scenarios": scenarios,
    }
    report_path = product_root / "artifacts/sim/traceability_report.json"
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return report


@contextmanager
def load_overload_mujoco_model(
    product_root: Path,
    overload_mass_kg: float,
    friction_scale: float = 1.20,
) -> Iterator[Any]:
    """Compile a temporary overloaded MJCF with absolute meshdir and friction randomization."""
    import mujoco  # type: ignore[import-not-found]

    from factory.sim.mjcf_compiler import compile_mjcf

    with tempfile.TemporaryDirectory() as tmpdir:
        ov_mjcf = compile_mjcf(
            product_root,
            payload_mass_kg=overload_mass_kg,
            out_mjcf=Path(tmpdir) / "robot_overload.mjcf",
        )
        xml_txt = ov_mjcf.read_text(encoding="utf-8").replace(
            'meshdir="../mcad"',
            f'meshdir="{(product_root / "artifacts/mcad").as_posix()}"',
        )
        ov_mjcf.write_text(xml_txt, encoding="utf-8")
        ov_model = mujoco.MjModel.from_xml_path(str(ov_mjcf))
        ov_model.dof_damping[:] *= friction_scale
        ov_model.dof_frictionloss[:] *= friction_scale
        yield ov_model


def fault_name_map(icd: Any) -> dict[int, str]:
    """Build `{code: name}` map directly from `spec/icd.yaml` `software_contracts.fault_codes`."""
    return {int(f.code): str(f.name) for f in icd.software_contracts.fault_codes}


def compute_step_metrics(
    times_ms: list[float],
    values: list[float],
    target: float,
    band: float = 1.0,
) -> dict[str, float]:
    """Compute settling time (ms), percent overshoot, and final steady-state error."""
    peak = max(values)
    overshoot_pct = max(0.0, (peak - target) / max(abs(target), 1e-6) * 100.0)
    steady_err = abs(values[-1] - target)
    settling_ms = 0.0
    for t_ms, val in zip(times_ms, values, strict=True):
        if abs(val - target) > band:
            settling_ms = t_ms
    return {
        "settling_time_ms": round(settling_ms, 2),
        "overshoot_pct": round(overshoot_pct, 2),
        "steady_state_error": round(steady_err, 4),
    }
