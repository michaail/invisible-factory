"""Stage 4 semantic ECAD verification tests, including R-03 negative fault-injection tests."""

from __future__ import annotations

from pathlib import Path

from factory.ecad_checks.verify import (
    diff_netlist_against_icd,
    verify_bom_derating,
    verify_stage4_ecad,
)
from factory.icd.validator import load_and_validate_icd

REPO_ROOT = Path(__file__).resolve().parent.parent


def test_stage4_ecad_baseline_passes() -> None:
    summary, issues = verify_stage4_ecad(repo_root=REPO_ROOT, run_kicad_cli=False)
    assert issues == []
    assert summary["verified_icd_pins"] == 29


def test_r03_swapped_pin_fails_semantic_netlist_check(tmp_path: Path) -> None:
    """R-03 Verification: swapping two pins in netlist.xml MUST fail Stage 4 even if ERC passes."""
    icd, _req, _ = load_and_validate_icd(REPO_ROOT / "spec/icd.yaml", repo_root=REPO_ROOT)
    xml_text = (REPO_ROOT / "artifacts/ecad/netlist.xml").read_text(encoding="utf-8")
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
    icd, _req, _ = load_and_validate_icd(REPO_ROOT / "spec/icd.yaml", repo_root=REPO_ROOT)
    bom_text = (REPO_ROOT / "artifacts/ecad/bom.csv").read_text(encoding="utf-8")
    # Under-rate C_BULK1 from 50.0 V to 25.0 V (derated limit 17.5 V < 28.0 V clamp)
    bad_bom_text = bom_text.replace(
        "C_BULK1,100uF_50V,24V Bus Electrolytic Bulk Capacitor,VBUS_24V,50.0,",
        "C_BULK1,100uF_25V,24V Bus Electrolytic Bulk Capacitor,VBUS_24V,25.0,",
    )
    bad_bom = tmp_path / "bom.csv"
    bad_bom.write_text(bad_bom_text, encoding="utf-8")

    issues = verify_bom_derating(bad_bom, icd)
    assert any(
        i.category == "voltage_derating_violation" and "C_BULK1" in i.message for i in issues
    )
