"""Pytest entrypoint for Stage 6 closed-loop MuJoCo SiL evaluation suite."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

from evals.sil.sil_runner import run_sil_eval_suite, verify_stage6_report

REPO_ROOT = Path(__file__).resolve().parent.parent.parent


def test_stage6_closed_loop_mujoco_sil() -> None:
    if importlib.util.find_spec("mujoco") is None:
        # On lightweight local hosts without MuJoCo, verify committed Stage 6 traceability report
        report, issues = verify_stage6_report(REPO_ROOT)
        if not (REPO_ROOT / "artifacts/sim/traceability_report.json").is_file():
            pytest.skip("mujoco unavailable locally and traceability_report.json missing")
        assert issues == []
        assert report["all_passed"] is True
        return

    report, issues = run_sil_eval_suite(REPO_ROOT)
    assert issues == [], f"SiL issues: {issues}"
    assert report["all_passed"] is True
    assert report["scenarios_passed"] == 8
