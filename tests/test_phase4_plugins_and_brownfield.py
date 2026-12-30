"""Phase 4 verification tests: plugin seams, brownfield CAD DFM, smart-lighting & P0 fixes."""

from __future__ import annotations

import asyncio
import importlib.util
import shutil
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from factory.ecad_checks.verify import verify_harnesses_and_ampacity, verify_stage4_ecad
from factory.icd.validator import load_and_validate_icd
from factory.iterate.engine import run_product_iteration
from factory.mcad_checks.brownfield_dfm import (
    check_cavity_keep_in_box,
    check_exterior_class_a_preservation,
    check_mesh_wall_thickness,
    check_plug_insertion_vector,
    measure_routing_spline,
)
from factory.mcad_checks.verify import check_enclosure_pcb_clearance, verify_stage2_mcad
from factory.plugins.domains.aero_rc.spec_plugin import AeroRcExtension, AeroRcSpecPlugin
from factory.plugins.domains.lighting.electrical_plugin import LedVdropAndInjectionPlugin
from factory.plugins.domains.lighting.physics_plugin import EnclosedThermalBudgetPlugin
from factory.plugins.profiles import BUILTIN_PROFILES, resolve_domain_profile
from factory.plugins.registry import get_default_registry
from factory.sim.calibrate import calibrate_joint_friction_damping
from factory.sim.dynamics_and_fea import verify_stage3_sim
from factory.software_checks.verify import verify_stage5_software
from factory.workspace import discover_products, resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent
HALO_LAMP = resolve_product(REPO_ROOT, "halo_lamp_v01").product_root


def test_discover_all_three_reference_products() -> None:
    pids = discover_products(REPO_ROOT)
    assert "pan_tilt_v01" in pids
    assert "cart_pole_v01" in pids
    assert "halo_lamp_v01" in pids


def test_halo_lamp_brownfield_smart_lighting_passes_stages_1_to_6() -> None:
    icd, req, s1_issues = load_and_validate_icd(
        HALO_LAMP / "spec/icd.yaml", HALO_LAMP / "spec/requirements.yaml", repo_root=HALO_LAMP
    )
    assert s1_issues == []
    assert req is not None
    assert icd.kinematic_chain.degrees_of_freedom == 0
    assert resolve_domain_profile(icd).profile_id == "smart-lighting"

    manifest, s2_issues = verify_stage2_mcad(HALO_LAMP, rebuild_check=False)
    assert s2_issues == []
    assert manifest is not None
    assert manifest["geometry_mode"] == "brownfield_assisted"
    assert len(manifest["upstream_inputs"]) == 1

    s3_res, s3_issues = verify_stage3_sim(HALO_LAMP)
    assert s3_issues == []
    assert s3_res["thermal"]["passed"] is True
    assert s3_res["thermal"]["estimated_shell_temp_c"] <= s3_res["thermal"]["max_allowed_temp_c"]

    s4_sum, s4_issues = verify_stage4_ecad(HALO_LAMP, run_kicad_cli=False)
    assert s4_issues == []
    assert s4_sum["verified_icd_pins"] == 8

    _, s5_issues = verify_stage5_software(HALO_LAMP)
    assert s5_issues == []

    eval_plugin = get_default_registry().get_eval("lighting_pixel_sil")
    s6_rep = eval_plugin.run_sil_suite(HALO_LAMP, icd)
    assert s6_rep.passed is True
    assert s6_rep.metrics["scenarios_passed"] == 5


def test_p4_r01_pcb_cavity_overflow_caught_generically() -> None:
    icd, _, _ = load_and_validate_icd(HALO_LAMP / "spec/icd.yaml", repo_root=HALO_LAMP)
    tight_manifest = {
        "semantic_frames": {
            "MNT_controller_pcb": {
                "enclosure_part": "halo_lamp_shade",
                "origin_mm": [0.0, 0.0, 8.0],
                "keep_in_envelope_mm": [40.0, 30.0, 10.0],  # Smaller than 56x42 mm PCB
            }
        }
    }
    issues = check_enclosure_pcb_clearance(HALO_LAMP, tight_manifest, icd)
    assert any(i.category == "mcad_ecad_cavity_overflow" for i in issues)


def test_p4_r03_human_authored_ecad_protected_during_iterate(tmp_path: Path) -> None:
    work = tmp_path / "products/halo_lamp_v01"
    shutil.copytree(HALO_LAMP, work)
    kicad_dir = work / "ecad/kicad"
    kicad_dir.mkdir(parents=True, exist_ok=True)
    custom_sch = kicad_dir / "halo_lamp_controller.kicad_sch"
    sentinel = "(kicad_sch ; HUMAN AUTHORED SENTINEL)\n"
    custom_sch.write_text(sentinel, encoding="utf-8")

    baseline = tmp_path / "base_icd.yaml"
    baseline.write_bytes((work / "spec/icd.yaml").read_bytes())

    # Edit an electrical power_budget_w field (triggers Stage 4 without touching high-current pins)
    icd_path = work / "spec/icd.yaml"
    updated_icd = icd_path.read_text(encoding="utf-8").replace(
        "power_budget_w: 12.5", "power_budget_w: 14.0"
    )
    icd_path.write_text(updated_icd, encoding="utf-8")
    res = run_product_iteration(
        work,
        human_input_note="Raise USB-C PD budget headroom to 14 W",
        author="Test Engineer",
        baseline_icd_path=baseline,
        run_pipeline=True,
        record_ledger=False,
    )
    assert 4 in res["stage_results"]
    assert custom_sch.read_text(encoding="utf-8") == sentinel


def test_p4_r06_voltage_drop_and_strip_length_negative_gates(tmp_path: Path) -> None:
    work = tmp_path / "products/halo_lamp_v01"
    shutil.copytree(HALO_LAMP, work)

    # 1. Inject thin high-drop 26 AWG 2.0 m LED cable -> must fail ampacity + voltage drop
    harness_path = work / "ecad/harnesses/halo_lamp_harness.yml"
    harness_path.write_text(
        harness_path.read_text(encoding="utf-8")
        .replace("gauge: 20 AWG", "gauge: 26 AWG")
        .replace("length: 0.18", "length: 2.0"),
        encoding="utf-8",
    )
    icd, _, _ = load_and_validate_icd(work / "spec/icd.yaml", repo_root=work)
    h_issues = verify_harnesses_and_ampacity(work, icd)
    assert any(i.category == "voltage_drop_exceeded" for i in h_issues)

    # 2. Inject 60 pixels on a 377 mm rib with 1 injection point -> fails length AND LED V-drop
    icd_path = work / "spec/icd.yaml"
    icd_path.write_text(
        icd_path.read_text(encoding="utf-8")
        .replace("pixel_count: 22", "pixel_count: 60")
        .replace("abl_current_limit_a: 1.2", "abl_current_limit_a: 2.4")
        .replace("strip_ohm_per_m: 0.14", "strip_ohm_per_m: 0.35"),
        encoding="utf-8",
    )
    bad_icd, _, _ = load_and_validate_icd(icd_path, repo_root=work)
    led_issues = LedVdropAndInjectionPlugin().verify_electrical(work, bad_icd, {})
    cats = {i.category for i in led_issues}
    assert "led_strip_exceeds_cad_channel" in cats
    assert "led_voltage_drop_exceeded" in cats


def test_p4_brownfield_stage2b_dfm_negative_gates(tmp_path: Path) -> None:
    import trimesh

    # 1. Tampered immutable designer CAD file must trigger upstream_cad_drift
    work = tmp_path / "products/halo_lamp_v01"
    shutil.copytree(HALO_LAMP, work)
    shade_path = work / "mcad/imported/halo_lamp_shade.stl"
    shade_path.write_bytes(shade_path.read_bytes() + b"\x00")
    _, drift_issues = verify_stage2_mcad(work, rebuild_check=False)
    assert any(i.category == "upstream_cad_drift" for i in drift_issues)

    # 2. Thin shell wall (< 2.0 mm) fails wall-thickness ray-cast gate
    thin_profile = np.array(
        [[0.0, 0.0], [50.0, 0.0], [50.0, 80.0], [49.0, 80.0], [49.0, 1.0], [0.0, 1.0]],
        dtype=float,
    )
    thin_shell: Any = trimesh.creation.revolve(thin_profile, sections=32)
    thin_shell.fix_normals()
    wall_res = check_mesh_wall_thickness(thin_shell, min_wall_mm=2.0)
    assert wall_res["passed"] is False

    # 3. Cavity keep-in box colliding with shell wall fails
    real_shade: Any = trimesh.load_mesh(str(HALO_LAMP / "mcad/imported/halo_lamp_shade.stl"))
    bad_fit = check_cavity_keep_in_box(real_shade, (0.0, 0.0, 8.0), (150.0, 150.0, 20.0))
    assert bad_fit["passed"] is False

    # 4. Sharp 90-deg kinked FPC spline violates 15 mm minimum bend radius
    kink = measure_routing_spline(
        [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 10.0, 0.0)], min_bend_radius_mm=15.0
    )
    assert kink["passed"] is False

    # 5. Plug vector pointing inward through solid wall fails
    bad_plug = check_plug_insertion_vector(
        real_shade, (-70.0, 0.0, 14.0), (1.0, 0.0, 0.0), (12.8, 6.8, 20.0)
    )
    assert bad_plug["passed"] is False

    # 6. Exterior Class-A bleedthrough (shifted outer surface) fails preservation gate
    shifted = real_shade.copy()
    shifted.apply_translation([2.0, 0.0, 0.0])
    ca_res = check_exterior_class_a_preservation(real_shade, shifted, allowed_port_centers_mm=[])
    assert ca_res["passed"] is False


def test_p4_enclosed_thermal_overheat_negative_gate(tmp_path: Path) -> None:
    work = tmp_path / "products/halo_lamp_v01"
    shutil.copytree(HALO_LAMP, work)
    icd_path = work / "spec/icd.yaml"
    # Inject excessive 24 W enclosed dissipation inside sealed 55 C PLA shade
    icd_path.write_text(
        icd_path.read_text(encoding="utf-8")
        .replace("power_budget_w: 12.5", "power_budget_w: 30.0")
        .replace("max_current_a: 2.5", "max_current_a: 6.0")
        .replace("abl_current_limit_a: 1.2", "abl_current_limit_a: 5.0")
        .replace("pixel_count: 22", "pixel_count: 90"),
        encoding="utf-8",
    )
    icd, _, _ = load_and_validate_icd(icd_path, repo_root=work)
    rep = EnclosedThermalBudgetPlugin().run_analysis(work, icd)
    assert rep.passed is False
    assert any(i.category == "enclosed_thermal_limit_exceeded" for i in rep.issues)


def test_p4_prismatic_calibration_aero_spec_and_geometry_mcp() -> None:
    # 1. Prismatic joint calibration (`m/s`, `N`)
    true_b, true_f = 0.28, 0.09
    samples = [
        {"velocity_m_s": v, "net_friction_force_n": true_b * v + true_f * (1.0 if v > 0 else -1.0)}
        for v in (-0.8, -0.4, -0.2, 0.2, 0.4, 0.8)
    ]
    res = calibrate_joint_friction_damping(samples, joint_id="cart", joint_type="prismatic")
    assert res.joint_type == "prismatic"
    assert abs(res.estimated_damping - true_b) < 1e-4
    assert abs(res.estimated_friction - true_f) < 1e-4

    # 2. Aero-RC profile & spec plugin validation
    assert "aero-rc" in BUILTIN_PROFILES
    aero_ext = AeroRcExtension.model_validate(
        {
            "cruise_airspeed_m_s": 14.0,
            "surfaces": [
                {
                    "id": "aileron_l",
                    "airfoil_profile": "NACA2412",
                    "span_mm": 220.0,
                    "chord_mm": 45.0,
                    "max_deflection_deg": 25.0,
                }
            ],
        }
    )
    assert AeroRcSpecPlugin().schema_model is AeroRcExtension
    assert aero_ext.surfaces[0].airfoil_profile == "NACA2412"

    # 3. Geometry MCP server exposes <= 40 strictly read-only tools including brownfield tools
    if importlib.util.find_spec("mcp") is not None:
        from infra.mcp import geometry_mcp

        tools = asyncio.run(geometry_mcp.mcp.list_tools())
        assert 10 <= len(tools) <= 40
        tool_names = {t.name for t in tools}
        assert "inspect_brownfield_bindings" in tool_names
        assert "check_routing_spline_feasibility" in tool_names
        bf = geometry_mcp.inspect_brownfield_bindings("halo_lamp_v01")
        assert bf["has_bindings"] is True
        assert bf["upstream_sources"][0]["sha_matches"] is True


def test_p4_halo_lamp_0dof_viser_twin_smoke(tmp_path: Path) -> None:
    if importlib.util.find_spec("viser") is None:
        pytest.skip("viser not installed")
    from cloud.twin.viser_twin import run_viser_digital_twin

    mcap_out = tmp_path / "halo_lamp.mcap"
    summary = run_viser_digital_twin(
        HALO_LAMP,
        host="127.0.0.1",
        port=18195,
        record_mcap=mcap_out,
        headless_steps=20,
    )
    assert summary["product_id"] == "halo_lamp_v01"
    assert summary["steps_executed"] == 20
    assert mcap_out.is_file() and mcap_out.stat().st_size > 100
