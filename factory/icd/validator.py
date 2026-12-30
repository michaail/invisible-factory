"""Deterministic ICD schema, pin/bus conflict, derating, and contract validation."""

from __future__ import annotations

import hashlib
import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import jsonschema
import yaml
from pydantic import ValidationError

from factory.icd.models import ICDDocument, RequirementsDocument
from factory.plugins.profiles import resolve_domain_profile
from factory.plugins.registry import get_default_registry


@dataclass(frozen=True)
class ConflictIssue:
    category: str
    message: str


def compute_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_icd_json_schema(schema_path: Path | None = None) -> dict[str, Any]:
    schema = ICDDocument.model_json_schema()
    if schema_path is not None:
        schema_path.parent.mkdir(parents=True, exist_ok=True)
        payload = json.dumps(schema, indent=2, sort_keys=True) + "\n"
        schema_path.write_text(payload, encoding="utf-8")
    return schema


def load_yaml(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping at {path}, got {type(data).__name__}")
    return data


def parse_proto_fault_codes(proto_path: Path) -> dict[str, int]:
    """Extract `enum FaultCode { NAME = CODE; }` entries from telemetry.proto."""
    text = proto_path.read_text(encoding="utf-8")
    enum_match = re.search(r"enum\s+FaultCode\s*\{([^}]*)\}", text, re.DOTALL)
    if not enum_match:
        raise ValueError(f"Could not find 'enum FaultCode' in {proto_path}")
    entries: dict[str, int] = {}
    for line in enum_match.group(1).splitlines():
        cleaned = line.split("//", 1)[0].strip()
        if not cleaned:
            continue
        m = re.match(r"^([A-Z0-9_]+)\s*=\s*(\d+)\s*;$", cleaned)
        if m:
            entries[m.group(1)] = int(m.group(2))
    return entries


def check_pin_and_bus_conflicts(icd: ICDDocument) -> list[ConflictIssue]:
    """Check GPIO collisions, reserved MCU pins, bus address collisions, and driver derating."""
    issues: list[ConflictIssue] = []
    elec = icd.electrical_architecture
    pins = elec.pin_assignments

    reserved = set(pins.reserved_system_pins)
    seen_gpios: dict[int, str] = {}
    seen_signals: dict[str, int] = {}
    seen_nets: dict[str, str] = {}

    for entry in pins.pins:
        if entry.gpio in reserved:
            issues.append(
                ConflictIssue(
                    category="reserved_gpio",
                    message=(
                        f"Signal '{entry.signal}' assigns reserved MCU pin GPIO{entry.gpio} "
                        f"(reserved: {sorted(reserved)})"
                    ),
                )
            )
        if entry.gpio in seen_gpios:
            issues.append(
                ConflictIssue(
                    category="gpio_collision",
                    message=(
                        f"GPIO{entry.gpio} collision between '{seen_gpios[entry.gpio]}' "
                        f"and '{entry.signal}'"
                    ),
                )
            )
        else:
            seen_gpios[entry.gpio] = entry.signal

        if entry.signal in seen_signals:
            issues.append(
                ConflictIssue(
                    category="signal_collision",
                    message=(
                        f"Duplicate signal '{entry.signal}' on GPIO{seen_signals[entry.signal]} "
                        f"and GPIO{entry.gpio}"
                    ),
                )
            )
        else:
            seen_signals[entry.signal] = entry.gpio

        if entry.net_name in seen_nets:
            issues.append(
                ConflictIssue(
                    category="net_collision",
                    message=(
                        f"Duplicate net_name '{entry.net_name}' shared by "
                        f"'{seen_nets[entry.net_name]}' and '{entry.signal}'"
                    ),
                )
            )
        else:
            seen_nets[entry.net_name] = entry.signal

    for bus in elec.buses:
        seen_addresses: dict[str, str] = {}
        seen_cs: dict[str, str] = {}
        for dev in bus.devices:
            if dev.address is not None:
                norm_addr = dev.address.lower()
                if norm_addr in seen_addresses:
                    issues.append(
                        ConflictIssue(
                            category="bus_address_collision",
                            message=(
                                f"Bus '{bus.id}' address {dev.address} collision between "
                                f"'{seen_addresses[norm_addr]}' and '{dev.id}'"
                            ),
                        )
                    )
                else:
                    seen_addresses[norm_addr] = dev.id

            if dev.chip_select_signal is not None:
                if dev.chip_select_signal not in seen_signals:
                    issues.append(
                        ConflictIssue(
                            category="missing_cs_pin",
                            message=(
                                f"Bus '{bus.id}' device '{dev.id}' references undefined "
                                f"chip_select_signal '{dev.chip_select_signal}'"
                            ),
                        )
                    )
                if dev.chip_select_signal in seen_cs:
                    issues.append(
                        ConflictIssue(
                            category="spi_cs_collision",
                            message=(
                                f"Bus '{bus.id}' chip_select_signal '{dev.chip_select_signal}' "
                                f"collision between '{seen_cs[dev.chip_select_signal]}' "
                                f"and '{dev.id}'"
                            ),
                        )
                    )
                else:
                    seen_cs[dev.chip_select_signal] = dev.id

    # Check Stage 1 early electrical derating sanity on actuator drivers vs power rails
    rails_by_id = {r.id: r for r in elec.power_rails}
    v_factor = 1.0 - (elec.derating_policy.min_voltage_margin_pct / 100.0)
    i_factor = 1.0 - (elec.derating_policy.min_current_margin_pct / 100.0)

    for drv in elec.actuator_drivers:
        rail = rails_by_id[drv.supply_rail]
        derated_abs_v = drv.rated_abs_max_v * v_factor
        derated_op_v = drv.rated_operating_max_v * v_factor
        if rail.transient_clamp_max_v > derated_abs_v + 1e-6:
            issues.append(
                ConflictIssue(
                    category="voltage_derating_violation",
                    message=(
                        f"Driver '{drv.id}' ({drv.ic_part}) abs-max derated limit "
                        f"{derated_abs_v:.2f} V exceeded by rail '{rail.id}' transient clamp "
                        f"{rail.transient_clamp_max_v:.2f} V"
                    ),
                )
            )
        if rail.nominal_v > derated_op_v + 1e-6:
            issues.append(
                ConflictIssue(
                    category="voltage_derating_violation",
                    message=(
                        f"Driver '{drv.id}' ({drv.ic_part}) operating derated limit "
                        f"{derated_op_v:.2f} V exceeded by rail '{rail.id}' nominal "
                        f"{rail.nominal_v:.2f} V"
                    ),
                )
            )
        derated_rms_i = drv.rated_rms_current_a * i_factor
        if drv.configured_current_limit_a > derated_rms_i + 1e-6:
            issues.append(
                ConflictIssue(
                    category="current_derating_violation",
                    message=(
                        f"Driver '{drv.id}' ({drv.ic_part}) configured_current_limit_a "
                        f"({drv.configured_current_limit_a:.2f} A) exceeds derated RMS limit "
                        f"{derated_rms_i:.2f} A"
                    ),
                )
            )

    return issues


def validate_cross_artifact_contracts(
    icd: ICDDocument,
    repo_root: Path,
    requirements: RequirementsDocument | None = None,
) -> list[ConflictIssue]:
    """Check alignment between spec/icd.yaml, spec/requirements.yaml, and telemetry.proto."""
    issues: list[ConflictIssue] = []

    proto_rel = icd.software_contracts.telemetry_schema_ref.split("#", 1)[0]
    proto_path = repo_root / proto_rel
    if not proto_path.is_file():
        issues.append(
            ConflictIssue(
                category="missing_proto_contract",
                message=f"Referenced telemetry schema '{proto_rel}' does not exist",
            )
        )
    else:
        proto_faults = parse_proto_fault_codes(proto_path)
        icd_faults = {f.name: f.code for f in icd.software_contracts.fault_codes}
        if proto_faults != icd_faults:
            issues.append(
                ConflictIssue(
                    category="proto_fault_mismatch",
                    message=(
                        f"FaultCode mismatch between spec/icd.yaml ({icd_faults}) and "
                        f"{proto_rel} ({proto_faults})"
                    ),
                )
            )

    if requirements is not None:
        if requirements.product_id != icd.product_metadata.id:
            issues.append(
                ConflictIssue(
                    category="requirements_product_mismatch",
                    message=(
                        f"spec/requirements.yaml product_id '{requirements.product_id}' "
                        f"!= spec/icd.yaml id '{icd.product_metadata.id}'"
                    ),
                )
            )
        icd_fault_names = {f.name for f in icd.software_contracts.fault_codes}
        for flt in requirements.eval_scenarios.fault_injection:
            if flt.expected_fault_code not in icd_fault_names:
                issues.append(
                    ConflictIssue(
                        category="unknown_eval_fault_code",
                        message=(
                            f"Eval scenario '{flt.id}' expects unknown fault code "
                            f"'{flt.expected_fault_code}'"
                        ),
                    )
                )

    return issues


def load_and_validate_icd(
    icd_path: Path,
    requirements_path: Path | None = None,
    repo_root: Path | None = None,
) -> tuple[ICDDocument, RequirementsDocument | None, list[ConflictIssue]]:
    """Validate spec/icd.yaml (+ optional spec/requirements.yaml) via JSON Schema + Pydantic."""
    raw_icd = load_yaml(icd_path)
    schema = export_icd_json_schema(schema_path=None)
    jsonschema.validate(instance=raw_icd, schema=schema)
    icd = ICDDocument.model_validate(raw_icd)

    req_doc: RequirementsDocument | None = None
    if requirements_path is not None and requirements_path.is_file():
        raw_req = load_yaml(requirements_path)
        req_doc = RequirementsDocument.model_validate(raw_req)

    root = repo_root if repo_root is not None else icd_path.resolve().parent.parent
    issues = check_pin_and_bus_conflicts(icd)
    issues.extend(validate_cross_artifact_contracts(icd, repo_root=root, requirements=req_doc))
    issues.extend(validate_domain_extensions(icd))
    return icd, req_doc, issues


def validate_domain_extensions(icd: ICDDocument) -> list[ConflictIssue]:
    """Validate `spec/icd.yaml` against its resolved `DomainSpecPlugin` (`P4-D01`)."""
    issues: list[ConflictIssue] = []
    try:
        profile = resolve_domain_profile(icd)
    except ValueError as exc:
        return [ConflictIssue(category="unknown_domain_profile", message=str(exc))]

    reg = get_default_registry()
    if profile.spec_plugin_id not in reg.spec_plugins:
        return issues

    plugin = reg.get_spec(profile.spec_plugin_id)
    raw_ext = icd.extensions.get(plugin.extension_key)
    ext_obj = None
    if raw_ext is not None:
        try:
            ext_obj = plugin.schema_model.model_validate(raw_ext)
        except ValidationError as exc:
            return [
                ConflictIssue(
                    category=f"invalid_extension_{plugin.extension_key}",
                    message=f"extensions.{plugin.extension_key} validation failed: {exc}",
                )
            ]

    for gate_issue in plugin.validate_icd(icd, ext_obj):
        issues.append(ConflictIssue(category=gate_issue.category, message=gate_issue.message))
    return issues
