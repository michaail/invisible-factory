"""Unit tests for Stage 1 (`1_spec_and_contract_compile`) ICD validator and compiler."""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
from pydantic import ValidationError

from factory.icd.compiler import compile_stage1
from factory.icd.models import ICDDocument
from factory.icd.validator import check_pin_and_bus_conflicts, load_and_validate_icd, load_yaml
from factory.workspace import resolve_product

REPO_ROOT = Path(__file__).resolve().parent.parent
PAN_TILT = resolve_product(REPO_ROOT, "pan_tilt_v01").product_root


def test_real_pan_tilt_icd_passes_validation() -> None:
    icd, req, issues = load_and_validate_icd(
        PAN_TILT / "spec/icd.yaml",
        PAN_TILT / "spec/requirements.yaml",
        repo_root=PAN_TILT,
    )
    assert issues == []
    assert icd.product_metadata.id == "pan_tilt_v01"
    assert icd.kinematic_chain.degrees_of_freedom == 2
    assert req is not None
    assert len(req.eval_scenarios.nominal) == 3
    assert len(req.eval_scenarios.fault_injection) == 5


def test_non_si_unit_rejected() -> None:
    raw = load_yaml(PAN_TILT / "spec/icd.yaml")
    raw["canonical_units"]["length"] = "cm"
    with pytest.raises(ValidationError):
        ICDDocument.model_validate(raw)


def test_gpio_collision_detected() -> None:
    raw = load_yaml(PAN_TILT / "spec/icd.yaml")
    raw["electrical_architecture"]["pin_assignments"]["pins"][1]["gpio"] = raw[
        "electrical_architecture"
    ]["pin_assignments"]["pins"][0]["gpio"]
    icd = ICDDocument.model_validate(raw)
    issues = check_pin_and_bus_conflicts(icd)
    assert any(i.category == "gpio_collision" for i in issues)


def test_reserved_esp32_pin_detected() -> None:
    raw = load_yaml(PAN_TILT / "spec/icd.yaml")
    raw["electrical_architecture"]["pin_assignments"]["pins"][0]["gpio"] = 26
    icd = ICDDocument.model_validate(raw)
    issues = check_pin_and_bus_conflicts(icd)
    assert any(i.category == "reserved_gpio" for i in issues)


def test_i2c_address_collision_detected() -> None:
    raw = load_yaml(PAN_TILT / "spec/icd.yaml")
    for bus in raw["electrical_architecture"]["buses"]:
        if bus["id"] == "I2C_SYS":
            bus["devices"][1]["address"] = bus["devices"][0]["address"]
    icd = ICDDocument.model_validate(raw)
    issues = check_pin_and_bus_conflicts(icd)
    assert any(i.category == "bus_address_collision" for i in issues)


def test_missing_spi_cs_pin_detected() -> None:
    raw = load_yaml(PAN_TILT / "spec/icd.yaml")
    for bus in raw["electrical_architecture"]["buses"]:
        if bus["id"] == "SPI_SENSORS":
            bus["devices"][0]["chip_select_signal"] = "NONEXISTENT_CS_N"
    icd = ICDDocument.model_validate(raw)
    issues = check_pin_and_bus_conflicts(icd)
    assert any(i.category == "missing_cs_pin" for i in issues)


def test_driver_voltage_derating_violation_detected() -> None:
    raw = load_yaml(PAN_TILT / "spec/icd.yaml")
    raw["electrical_architecture"]["actuator_drivers"][0]["rated_abs_max_v"] = 30.0
    icd = ICDDocument.model_validate(raw)
    issues = check_pin_and_bus_conflicts(icd)
    assert any(i.category == "voltage_derating_violation" for i in issues)


def test_stage1_compile_and_check_diff_roundtrip(tmp_path: Path) -> None:
    (tmp_path / "spec/contracts").mkdir(parents=True)
    for rel in ("spec/icd.yaml", "spec/requirements.yaml", "spec/contracts/telemetry.proto"):
        (tmp_path / rel).write_bytes((PAN_TILT / rel).read_bytes())

    result, issues = compile_stage1(repo_root=tmp_path, check_diff=False, require_proto=False)
    assert issues == []
    assert result is not None
    assert (tmp_path / "spec/schemas/icd.schema.json").is_file()
    assert (tmp_path / "firmware/generated/icd_pins.h").is_file()
    assert (tmp_path / "firmware/generated/icd_limits.h").is_file()
    assert (tmp_path / "artifacts/params/icd_params.json").is_file()

    # Check-diff should pass cleanly right after compile
    check_res, check_issues = compile_stage1(
        repo_root=tmp_path, check_diff=True, require_proto=False
    )
    assert check_issues == []
    assert check_res is not None
    assert check_res.drifted_files == []

    # Mutating a generated header must trigger drift failure
    pins_h = tmp_path / "firmware/generated/icd_pins.h"
    pins_h.write_text(pins_h.read_text(encoding="utf-8") + "// drift\n", encoding="utf-8")
    drift_res, _ = compile_stage1(repo_root=tmp_path, check_diff=True, require_proto=False)
    assert drift_res is not None
    assert pins_h in drift_res.drifted_files


def test_duplicate_signal_detected() -> None:
    raw = copy.deepcopy(load_yaml(PAN_TILT / "spec/icd.yaml"))
    raw["electrical_architecture"]["pin_assignments"]["pins"][1]["signal"] = raw[
        "electrical_architecture"
    ]["pin_assignments"]["pins"][0]["signal"]
    icd = ICDDocument.model_validate(raw)
    issues = check_pin_and_bus_conflicts(icd)
    assert any(i.category == "signal_collision" for i in issues)
