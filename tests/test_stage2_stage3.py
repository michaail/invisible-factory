"""Automated verification tests for Stage 2 (MCAD) and Stage 3 (Kinematics/Dynamics/FEA)."""

from __future__ import annotations

from pathlib import Path

from factory.mcad_checks.verify import verify_stage2_mcad
from factory.sim.dynamics_and_fea import verify_stage3_sim
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent
PAN_TILT = resolve_product(REPO_ROOT, "pan_tilt_v01").product_root


def test_stage2_mcad_manifest_passes() -> None:
    manifest, issues = verify_stage2_mcad(repo_root=PAN_TILT, rebuild_check=False)
    assert issues == []
    assert manifest is not None
    assert manifest["product_id"] == "pan_tilt_v01"
    assert len(manifest["parts"]) == 6
    assert manifest["total_dry_mass_kg"] <= manifest["mass_budget_kg"]
    assert manifest["interferences"] == []
    assert "JNT_pan_z" in manifest["joint_frames"]
    assert "JNT_tilt_y" in manifest["joint_frames"]


def test_stage3_sim_and_fea_outputs_pass() -> None:
    res, issues = verify_stage3_sim(repo_root=PAN_TILT)
    assert issues == []
    assert res["sizing"]["workspace_check"]["reachability_pct"] == 100.0
    assert res["sizing"]["workspace_check"]["self_collision_count"] == 0
    assert res["sizing"]["max_torque_utilization_pct"] <= 70.0
    assert res["fea"]["safety_factor"] >= 2.0


def test_wireviz_harness_outputs_exist() -> None:
    harness_dir = PAN_TILT / "artifacts/ecad/harnesses"
    assert (harness_dir / "pan_tilt_harness.svg").is_file()
    assert (harness_dir / "pan_tilt_harness.bom.tsv").is_file()
