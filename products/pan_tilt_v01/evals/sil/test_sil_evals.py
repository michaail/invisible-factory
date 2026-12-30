"""Pytest entrypoint for Stage 6 closed-loop MuJoCo SiL evaluation suite (`pan_tilt_v01`)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

from factory.workspace import load_product_sil_runner

PRODUCT_ROOT = Path(__file__).resolve().parent.parent.parent


def test_stage6_closed_loop_mujoco_sil() -> None:
    sil = load_product_sil_runner(PRODUCT_ROOT)
    if importlib.util.find_spec("mujoco") is None:
        report, issues = sil.verify_stage6_report(PRODUCT_ROOT)
        if not (PRODUCT_ROOT / "artifacts/sim/traceability_report.json").is_file():
            pytest.skip("mujoco unavailable locally and traceability_report.json missing")
        assert issues == []
        assert report["all_passed"] is True
        return

    report, issues = sil.run_sil_eval_suite(PRODUCT_ROOT)
    assert issues == [], f"SiL issues: {issues}"
    assert report["all_passed"] is True
    assert report["scenarios_passed"] == 8
