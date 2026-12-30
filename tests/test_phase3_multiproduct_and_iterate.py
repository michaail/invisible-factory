"""Phase 3 tests: multi-product catalog, cart_pole_v01, scaffolder, iteration & Viser twin."""

from __future__ import annotations

import importlib.util
import shutil
from pathlib import Path

import pytest

from factory.hil.hil_runner import HilBenchConfig, run_hil_bench_suite
from factory.icd.validator import compute_sha256, load_and_validate_icd
from factory.iterate.engine import (
    IterationApprovalRequiredError,
    diff_product_icd,
    load_iteration_ledger,
    run_product_iteration,
)
from factory.mcad_checks.verify import verify_stage2_mcad
from factory.scaffold import scaffold_product
from factory.sim.dynamics_and_fea import verify_stage3_sim
from factory.software_checks.verify import verify_stage5_software
from factory.workspace import discover_products, load_product_sil_runner, resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_discover_both_products() -> None:
    products = discover_products(REPO_ROOT)
    assert "pan_tilt_v01" in products
    assert "cart_pole_v01" in products


def test_cart_pole_v01_passes_stages_1_to_6_and_hil_dry_run() -> None:
    cp = resolve_product(REPO_ROOT, "cart_pole_v01").product_root
    icd, req, s1_issues = load_and_validate_icd(
        cp / "spec/icd.yaml", cp / "spec/requirements.yaml", repo_root=cp
    )
    assert s1_issues == []
    assert icd.product_metadata.id == "cart_pole_v01"
    assert req is not None
    assert icd.kinematic_chain.joints[0].type == "prismatic"
    assert icd.kinematic_chain.joints[1].actuated is False

    manifest, s2_issues = verify_stage2_mcad(cp, rebuild_check=False)
    assert s2_issues == []
    assert manifest is not None
    assert manifest["interferences"] == []

    sim_res, s3_issues = verify_stage3_sim(cp)
    assert s3_issues == []
    assert sim_res["sizing"]["workspace_check"]["reachability_pct"] == 100.0
    assert sim_res["fea"]["safety_factor"] >= 2.0

    _, s5_issues = verify_stage5_software(cp)
    assert s5_issues == []

    sil = load_product_sil_runner(cp)
    if importlib.util.find_spec("mujoco") is not None:
        report, s6_issues = sil.run_sil_eval_suite(cp)
    else:
        report, s6_issues = sil.verify_stage6_report(cp)
    assert s6_issues == []
    assert report["all_passed"] is True
    assert report["scenarios_passed"] == 8

    hil_report = run_hil_bench_suite(cp, HilBenchConfig(dry_run=True))
    assert hil_report["all_passed"] is True


def test_scaffold_new_product_passes_stage1(tmp_path: Path) -> None:
    created = scaffold_product(tmp_path, "linear_stage_v01", topology="prismatic_1dof")
    assert (created / "spec/icd.yaml").is_file()
    assert (created / "spec/iterations.yaml").is_file()
    assert (created / "firmware/generated/icd_limits.h").is_file()
    icd, req, issues = load_and_validate_icd(
        created / "spec/icd.yaml", created / "spec/requirements.yaml", repo_root=created
    )
    assert issues == []
    assert icd.product_metadata.id == "linear_stage_v01"
    assert req is not None


def test_iteration_engine_detects_hitl_gate_and_cascades_spec_change(tmp_path: Path) -> None:
    """Verify P3-D03: ICD edits trigger HITL gates, cascade stages, compute deltas & log ledger."""
    src_cp = resolve_product(REPO_ROOT, "cart_pole_v01").product_root
    work_cp = tmp_path / "products/cart_pole_v01"
    shutil.copytree(src_cp, work_cp)

    baseline_icd = tmp_path / "baseline_icd.yaml"
    baseline_icd.write_bytes((work_cp / "spec/icd.yaml").read_bytes())

    # 1. Electrical change (VBUS max current) MUST trigger PCB HITL gate when unapproved
    icd_path = work_cp / "spec/icd.yaml"
    orig_text = icd_path.read_text(encoding="utf-8")
    icd_path.write_text(
        orig_text.replace("max_current_a: 4.0", "max_current_a: 4.5", 1),
        encoding="utf-8",
    )
    diff = diff_product_icd(work_cp, baseline_icd_path=baseline_icd)
    assert "commit_pcb_layout_for_high_current_or_rf_nets" in diff.triggered_hitl_gates
    assert 4 in diff.impacted_stages

    with pytest.raises(IterationApprovalRequiredError):
        run_product_iteration(
            work_cp,
            human_input_note="Increase 24V rail limit to 4.5 A",
            author="Test Engineer",
            human_approvals=[],
            strict_hitl=True,
            baseline_icd_path=baseline_icd,
            run_pipeline=False,
        )

    # 2. Mechanical/kinematic payload change cascades cleanly without triggering PCB gate
    icd_path.write_text(
        orig_text.replace("nominal_mass_kg: 0.20", "nominal_mass_kg: 0.22", 1).replace(
            "overload_mass_kg: 0.24", "overload_mass_kg: 0.264", 1
        ),
        encoding="utf-8",
    )
    res = run_product_iteration(
        work_cp,
        human_input_note="Customer requested +10% heavier tip sensor bob (0.22 kg)",
        author="Test Engineer",
        human_approvals=[],
        strict_hitl=True,
        baseline_icd_path=baseline_icd,
        run_pipeline=True,
        record_ledger=True,
    )
    assert res["iteration_id"] == "ITER-0002"
    assert "kinematic_chain.payload_profile" in res["diff"].changed_sections
    assert res["diff"].triggered_hitl_gates == []
    assert 1 in res["stage_results"] and res["stage_results"][1]["passed"] is True
    assert 5 in res["stage_results"] and res["stage_results"][5]["passed"] is True

    ledger = load_iteration_ledger(work_cp)
    assert len(ledger.iterations) == 2
    assert ledger.iterations[-1].human_input_note.startswith("Customer requested")
    assert ledger.iterations[-1].new_icd_sha256 == compute_sha256(icd_path)


def test_generic_viser_digital_twin_smoke_both_products(tmp_path: Path) -> None:
    if importlib.util.find_spec("viser") is None or importlib.util.find_spec("mujoco") is None:
        pytest.skip("viser or mujoco not installed in this environment")

    from cloud.twin.viser_twin import run_viser_digital_twin

    for idx, pid in enumerate(("pan_tilt_v01", "cart_pole_v01")):
        p_root = resolve_product(REPO_ROOT, pid).product_root
        mcap_out = tmp_path / f"{pid}.mcap"
        summary = run_viser_digital_twin(
            p_root,
            host="127.0.0.1",
            port=18180 + idx,
            record_mcap=mcap_out,
            headless_steps=40,
        )
        assert summary["product_id"] == pid
        assert summary["steps_executed"] == 40
        assert summary["frames_published"] >= 1
        assert mcap_out.is_file() and mcap_out.stat().st_size > 100
