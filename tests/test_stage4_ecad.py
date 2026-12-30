"""Stage 4 semantic ECAD verification tests, including R-03 negative fault-injection tests."""

from __future__ import annotations

from pathlib import Path

from factory.ecad_checks.breadboard_builder import build_breadboard_artifacts
from factory.ecad_checks.verify import (
    diff_netlist_against_icd,
    verify_bom_derating,
    verify_stage4_ecad,
)
from factory.icd.validator import load_and_validate_icd
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent
PAN_TILT = resolve_product(REPO_ROOT, "pan_tilt_v01").product_root


def test_stage4_ecad_baseline_passes() -> None:
    summary, issues = verify_stage4_ecad(repo_root=PAN_TILT, run_kicad_cli=False)
    assert issues == []
    assert summary["verified_icd_pins"] == 29


def test_r03_swapped_pin_fails_semantic_netlist_check(tmp_path: Path) -> None:
    """R-03 Verification: swapping two pins in netlist.xml MUST fail Stage 4 even if ERC passes."""
    icd, _req, _ = load_and_validate_icd(PAN_TILT / "spec/icd.yaml", repo_root=PAN_TILT)
    xml_text = (PAN_TILT / "artifacts/ecad/netlist.xml").read_text(encoding="utf-8")
    # Swap CAN_TX (GPIO17) and CAN_RX (GPIO18)
    swapped = (
        xml_text.replace('pin="GPIO17"', 'pin="TMP_SWAP"')
        .replace('pin="GPIO18"', 'pin="GPIO17"')
        .replace('pin="TMP_SWAP"', 'pin="GPIO18"')
    )
    bad_netlist = tmp_path / "netlist.xml"
    bad_netlist.write_text(swapped, encoding="utf-8")

    issues = diff_netlist_against_icd(bad_netlist, icd)
    assert len(issues) == 2
    assert all(i.category == "netlist_pin_mismatch" for i in issues)


def test_r03_underrated_24v_component_fails_derating_check(tmp_path: Path) -> None:
    """R-03 Verification: a 25 V capacitor on the 24 V rail MUST fail >= 30% voltage derating."""
    import csv

    icd, _req, _ = load_and_validate_icd(PAN_TILT / "spec/icd.yaml", repo_root=PAN_TILT)
    with (PAN_TILT / "artifacts/ecad/bom.csv").open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        fieldnames = list(reader.fieldnames or [])
        rows = list(reader)

    mutated = False
    for row in rows:
        if "C_BULK1" in row["Reference"]:
            row["V_max"] = "25.0"
            mutated = True
    assert mutated, "Expected C_BULK1 row in artifacts/ecad/bom.csv"

    bad_bom = tmp_path / "bom.csv"
    with bad_bom.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    issues = verify_bom_derating(bad_bom, icd)
    assert any(
        i.category == "voltage_derating_violation" and "C_BULK1" in i.message for i in issues
    )


def test_breadboard_guide_and_wireviz_yaml_cover_all_icd_pins() -> None:
    """Verify breadboard guide & WireViz YAML cover 100% of ICD pins for both products."""
    import yaml

    for pid in ("pan_tilt_v01", "cart_pole_v01"):
        p_root = resolve_product(REPO_ROOT, pid).product_root
        icd, _, s1_issues = load_and_validate_icd(p_root / "spec/icd.yaml", repo_root=p_root)
        assert s1_issues == []

        res = build_breadboard_artifacts(p_root, compile_wireviz=False)
        guide_text = res.guide_md.read_text(encoding="utf-8")
        viewer_html = res.viewer_html.read_text(encoding="utf-8")
        assert "OFF-BREADBOARD" in guide_text
        assert "ESP32-S3-DevKitC-1" in viewer_html
        assert "renderBoard()" in viewer_html
        for pin in icd.electrical_architecture.pin_assignments.pins:
            assert f"GPIO{pin.gpio}" in guide_text
            assert pin.signal in guide_text
            assert pin.signal in viewer_html

        wv_data = yaml.safe_load(res.wireviz_yml.read_text(encoding="utf-8"))
        assert "U_DEVKIT" in wv_data["connectors"]
        assert "X_PSU_24V" in wv_data["connectors"]
        assert len(wv_data["connections"]) >= 4
