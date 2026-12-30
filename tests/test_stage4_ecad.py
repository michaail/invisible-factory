"""Stage 4 semantic ECAD verification tests, including R-03 negative fault-injection tests."""

from __future__ import annotations

from pathlib import Path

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
