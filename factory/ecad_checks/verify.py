"""Generic Stage 4 (`4_ecad_and_harness_verification`) gate for any product workspace."""

from __future__ import annotations

import csv
import json
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from factory.icd.models import ICDDocument
from factory.icd.validator import load_and_validate_icd
from factory.plugins.profiles import resolve_domain_profile
from factory.plugins.registry import get_default_registry

AWG_AMPACITY_A: dict[int, float] = {
    14: 32.0,
    16: 22.0,
    18: 14.0,
    20: 11.0,
    22: 7.0,
    24: 3.5,
    26: 2.2,
    28: 1.4,
}

# Copper conductor DC resistance in Ohm/m at 20 C (IEC 60228 / ASTM B258)
AWG_OHM_PER_M: dict[int, float] = {
    14: 0.008286,
    16: 0.01317,
    18: 0.02095,
    20: 0.03331,
    22: 0.05296,
    24: 0.08422,
    26: 0.1339,
    28: 0.2129,
}


@dataclass(frozen=True)
class ECADCheckIssue:
    category: str
    message: str


def diff_netlist_against_icd(netlist_path: Path, icd: ICDDocument) -> list[ECADCheckIssue]:
    """Parse KiCad XML netlist and verify 100% match against spec/icd.yaml MCU pin assignments."""
    issues: list[ECADCheckIssue] = []
    if not netlist_path.is_file():
        return [ECADCheckIssue("missing_netlist", f"Netlist missing: {netlist_path}")]

    tree = ET.parse(netlist_path)
    root = tree.getroot()

    mcu_ref = "U1"
    pin_to_net: dict[str, str] = {}
    for net in root.findall("./nets/net"):
        net_name = net.attrib.get("name", "").lstrip("/")
        for node in net.findall("node"):
            if node.attrib.get("ref") == mcu_ref:
                pin_num = node.attrib.get("pin", "")
                pin_to_net[pin_num] = net_name

    for entry in icd.electrical_architecture.pin_assignments.pins:
        key = f"GPIO{entry.gpio}"
        actual = pin_to_net.get(key) or pin_to_net.get(str(entry.gpio))
        if actual is None:
            issues.append(
                ECADCheckIssue(
                    "missing_icd_pin_in_netlist",
                    f"MCU pin {key} ({entry.signal} -> {entry.net_name}) missing from netlist.xml",
                )
            )
        elif actual != entry.net_name:
            issues.append(
                ECADCheckIssue(
                    "netlist_pin_mismatch",
                    f"MCU pin {key} ({entry.signal}) connected to '{actual}', "
                    f"expected ICD net '{entry.net_name}'",
                )
            )

    return issues


def verify_bom_derating(
    bom_path: Path,
    icd: ICDDocument,
    sizing: dict[str, Any] | None = None,
) -> list[ECADCheckIssue]:
    """Verify BOM component V_max, I_max, P_max fields against ICD rails & Stage 3 sizing."""
    issues: list[ECADCheckIssue] = []
    if not bom_path.is_file():
        return [ECADCheckIssue("missing_bom", f"BOM CSV missing: {bom_path}")]

    rails = {r.id: r for r in icd.electrical_architecture.power_rails}
    policy = icd.electrical_architecture.derating_policy
    v_factor = 1.0 - policy.min_voltage_margin_pct / 100.0
    i_factor = 1.0 - policy.min_current_margin_pct / 100.0
    p_factor = 1.0 - policy.min_power_margin_pct / 100.0

    sim_peak_bus_a = 0.0
    if sizing is not None:
        sim_peak_bus_a = float(sizing.get("power_estimate", {}).get("peak_vbus_current_a", 0.0))

    with bom_path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        rows = list(reader)

    if not rows:
        return [ECADCheckIssue("empty_bom", "BOM CSV contains zero component rows")]

    required_cols = {
        "Reference",
        "Value",
        "Rail",
        "V_max",
        "I_max",
        "P_max",
        "Load_I_A",
        "Load_P_W",
    }
    missing_cols = required_cols - set(rows[0].keys())
    if missing_cols:
        return [
            ECADCheckIssue(
                "missing_bom_columns",
                f"BOM CSV missing required rating columns: {sorted(missing_cols)}",
            )
        ]

    for row in rows:
        ref = row["Reference"].strip()
        rail_id = row["Rail"].strip()
        if rail_id not in rails:
            issues.append(
                ECADCheckIssue("unknown_bom_rail", f"{ref} references unknown rail '{rail_id}'")
            )
            continue
        rail = rails[rail_id]
        try:
            v_max = float(row["V_max"])
            i_max = float(row["I_max"])
            p_max = float(row["P_max"])
            load_i = float(row["Load_I_A"])
            load_p = float(row["Load_P_W"])
        except ValueError as exc:
            issues.append(
                ECADCheckIssue("invalid_bom_rating", f"{ref} has non-numeric rating field: {exc}")
            )
            continue

        v_limit = v_max * v_factor
        if rail.transient_clamp_max_v > v_limit + 1e-6:
            issues.append(
                ECADCheckIssue(
                    "voltage_derating_violation",
                    f"{ref} ({row['Value']}) V_max={v_max:.1f} V derated limit {v_limit:.2f} V "
                    f"< rail {rail_id} clamp {rail.transient_clamp_max_v:.2f} V",
                )
            )

        path_role = str(row.get("Path_Role", "")).strip().lower()
        is_series_bus_part = (
            path_role == "series_main"
            or (not path_role and rail_id == "VBUS_24V" and load_i >= 0.5)
        )
        effective_i = max(load_i, sim_peak_bus_a if is_series_bus_part else 0.0)
        i_limit = i_max * i_factor
        if effective_i > i_limit + 1e-6:
            issues.append(
                ECADCheckIssue(
                    "current_derating_violation",
                    f"{ref} ({row['Value']}) load {effective_i:.2f} A exceeds derated limit "
                    f"{i_limit:.2f} A (I_max={i_max:.2f} A)",
                )
            )

        p_limit = p_max * p_factor
        if load_p > p_limit + 1e-6:
            issues.append(
                ECADCheckIssue(
                    "power_derating_violation",
                    f"{ref} ({row['Value']}) power {load_p:.2f} W exceeds derated limit "
                    f"{p_limit:.2f} W (P_max={p_max:.2f} W)",
                )
            )

    return issues


def verify_harnesses_and_ampacity(product_root: Path, icd: ICDDocument) -> list[ECADCheckIssue]:
    """Verify WireViz harness artifacts exist and cable AWG gauges satisfy ampacity margins."""
    issues: list[ECADCheckIssue] = []
    harness_files = sorted((product_root / "ecad/harnesses").glob("*.yml"))
    if not harness_files:
        return [
            ECADCheckIssue("missing_harness_yaml", "No WireViz *.yml found under ecad/harnesses/")
        ]

    out_dir = product_root / "artifacts/ecad/harnesses"
    rails_by_id = {r.id: r for r in icd.electrical_architecture.power_rails}
    vbus_max_a = next(
        (r.max_current_a for r in icd.electrical_architecture.power_rails if r.id == "VBUS_24V"),
        icd.electrical_architecture.power_rails[0].max_current_a,
    )
    drv_max_a = max(
        (d.configured_current_limit_a for d in icd.electrical_architecture.actuator_drivers),
        default=0.0,
    )
    i_factor = 1.0 - icd.electrical_architecture.derating_policy.min_current_margin_pct / 100.0

    for harness_yml in harness_files:
        stem = harness_yml.stem
        svg_path = out_dir / f"{stem}.svg"
        bom_path = out_dir / f"{stem}.bom.tsv"
        if not svg_path.is_file() or not bom_path.is_file():
            issues.append(
                ECADCheckIssue(
                    "missing_wireviz_outputs",
                    f"Compiled WireViz outputs ({stem}.svg / {stem}.bom.tsv) missing",
                )
            )

        data = yaml.safe_load(harness_yml.read_text(encoding="utf-8"))
        cables = dict(data.get("cables", {}))
        for cable_id, cable_cfg in cables.items():
            gauge_str = str(cable_cfg.get("gauge", ""))
            try:
                awg = int(gauge_str.split()[0])
            except (ValueError, IndexError):
                issues.append(
                    ECADCheckIssue(
                        "invalid_gauge", f"Cable '{cable_id}' invalid gauge '{gauge_str}'"
                    )
                )
                continue

            # Explicit metadata overrides legacy substring heuristics (`P4-R06`)
            cid_up = cable_id.upper()
            explicit_rail_id = cable_cfg.get("rail")
            if "max_current_a" in cable_cfg:
                expected_a = float(cable_cfg["max_current_a"])
            elif explicit_rail_id and str(explicit_rail_id) in rails_by_id:
                expected_a = rails_by_id[str(explicit_rail_id)].max_current_a
            elif "UMBILICAL" in cid_up or "PWR" in cid_up or "LED" in cid_up:
                expected_a = vbus_max_a
            elif "MOT" in cid_up:
                expected_a = drv_max_a
            else:
                expected_a = 0.20

            ampacity = AWG_AMPACITY_A.get(awg)
            if ampacity is None or expected_a > ampacity * i_factor:
                issues.append(
                    ECADCheckIssue(
                        "ampacity_violation",
                        f"Cable '{cable_id}' ({awg} AWG, {ampacity} A) insufficient for "
                        f"{expected_a:.2f} A with derating",
                    )
                )

            # Optional DC voltage-drop verification (`P4-R06`: 2 * I * L * R_awg)
            if "max_voltage_drop_pct" in cable_cfg and "length" in cable_cfg:
                length_m = float(cable_cfg["length"])
                rail_obj = (
                    rails_by_id.get(str(explicit_rail_id))
                    if explicit_rail_id
                    else icd.electrical_architecture.power_rails[0]
                )
                nom_v = rail_obj.nominal_v if rail_obj is not None else 5.0
                r_per_m = AWG_OHM_PER_M.get(awg)
                if r_per_m is not None and nom_v > 0:
                    v_drop = 2.0 * expected_a * length_m * r_per_m
                    v_drop_pct = 100.0 * v_drop / nom_v
                    max_pct = float(cable_cfg["max_voltage_drop_pct"])
                    if v_drop_pct > max_pct + 1e-6:
                        issues.append(
                            ECADCheckIssue(
                                "voltage_drop_exceeded",
                                f"Cable '{cable_id}' ({awg} AWG, {length_m:.2f} m @ "
                                f"{expected_a:.2f} A on {nom_v:.1f} V) drops {v_drop:.3f} V "
                                f"({v_drop_pct:.2f}% > {max_pct:.1f}% limit)",
                            )
                        )

    return issues


def run_kicad_cli_checks(product_root: Path, export_step: bool = True) -> list[ECADCheckIssue]:
    """Run headless `kicad-cli` schematic ERC/exports + PCB DRC/STEP for any product."""
    kicad_cli = shutil.which("kicad-cli")
    if kicad_cli is None:
        return []

    issues: list[ECADCheckIssue] = []
    kicad_dir = product_root / "ecad/kicad"
    sch_files = sorted(kicad_dir.glob("*.kicad_sch"))
    if sch_files:
        sch_path = sch_files[0]
        with tempfile.TemporaryDirectory() as tmpdir:
            erc_json = Path(tmpdir) / "erc_report.json"
            proc_erc = subprocess.run(
                [
                    kicad_cli,
                    "sch",
                    "erc",
                    "--format",
                    "json",
                    "--severity-error",
                    "--exit-code-violations",
                    "-o",
                    str(erc_json),
                    str(sch_path),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            if proc_erc.returncode != 0:
                issues.append(
                    ECADCheckIssue(
                        "kicad_erc_error",
                        f"kicad-cli schematic ERC failed (rc={proc_erc.returncode}): "
                        f"{proc_erc.stderr.strip()}",
                    )
                )

        netlist_out = product_root / "artifacts/ecad/netlist.xml"
        netlist_out.parent.mkdir(parents=True, exist_ok=True)
        proc_net = subprocess.run(
            [
                kicad_cli,
                "sch",
                "export",
                "netlist",
                "--format",
                "kicadxml",
                "-o",
                str(netlist_out),
                str(sch_path),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc_net.returncode != 0 or not netlist_out.is_file():
            issues.append(
                ECADCheckIssue(
                    "kicad_netlist_export_failed",
                    f"kicad-cli netlist export failed: {proc_net.stderr.strip()}",
                )
            )

        bom_out = product_root / "artifacts/ecad/bom.csv"
        bom_fields = "Reference,Value,Description,Rail,V_max,I_max,P_max,Load_I_A,Load_P_W"
        proc_bom = subprocess.run(
            [
                kicad_cli,
                "sch",
                "export",
                "bom",
                "--fields",
                bom_fields,
                "--labels",
                bom_fields,
                "--group-by",
                "Value,Rail,V_max,I_max,P_max,Load_I_A,Load_P_W",
                "-o",
                str(bom_out),
                str(sch_path),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc_bom.returncode != 0 or not bom_out.is_file():
            issues.append(
                ECADCheckIssue(
                    "kicad_bom_export_failed",
                    f"kicad-cli BOM export failed: {proc_bom.stderr.strip()}",
                )
            )

    pcb_files = sorted(kicad_dir.glob("*.kicad_pcb"))
    if not pcb_files:
        return issues
    pcb_path = pcb_files[0]

    with tempfile.TemporaryDirectory() as tmpdir:
        drc_json = Path(tmpdir) / "drc_report.json"
        proc = subprocess.run(
            [
                kicad_cli,
                "pcb",
                "drc",
                "--format",
                "json",
                "--severity-error",
                "--exit-code-violations",
                "-o",
                str(drc_json),
                str(pcb_path),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0:
            issues.append(
                ECADCheckIssue(
                    "kicad_drc_error",
                    f"kicad-cli PCB DRC failed (rc={proc.returncode}): {proc.stderr.strip()}",
                )
            )

    if export_step:
        step_out = product_root / "artifacts/ecad/pcb.step"
        step_out.parent.mkdir(parents=True, exist_ok=True)
        proc_step = subprocess.run(
            [
                kicad_cli,
                "pcb",
                "export",
                "step",
                "--subst-models",
                "-o",
                str(step_out),
                str(pcb_path),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if proc_step.returncode != 0 or not step_out.is_file():
            issues.append(
                ECADCheckIssue(
                    "kicad_step_export_failed",
                    f"kicad-cli STEP export failed: {proc_step.stderr.strip()}",
                )
            )

    return issues


def verify_stage4_ecad(
    repo_root: Path,
    run_kicad_cli: bool = True,
) -> tuple[dict[str, Any], list[ECADCheckIssue]]:
    """Run complete Stage 4 blocking verification gate on a product workspace."""
    product_root = repo_root
    icd, _req, s1_issues = load_and_validate_icd(
        product_root / "spec/icd.yaml", repo_root=product_root
    )
    if s1_issues:
        return {}, [ECADCheckIssue("stage1_invalid", i.message) for i in s1_issues]

    sizing: dict[str, Any] | None = None
    sizing_path = product_root / "artifacts/sim/actuator_sizing.json"
    if sizing_path.is_file():
        sizing = json.loads(sizing_path.read_text(encoding="utf-8"))

    issues: list[ECADCheckIssue] = []
    if run_kicad_cli:
        issues.extend(run_kicad_cli_checks(product_root, export_step=True))
    issues.extend(diff_netlist_against_icd(product_root / "artifacts/ecad/netlist.xml", icd))
    issues.extend(verify_bom_derating(product_root / "artifacts/ecad/bom.csv", icd, sizing=sizing))
    issues.extend(verify_harnesses_and_ampacity(product_root, icd))

    # Execute domain-specific ElectricalRulePlugin checks (`P4-D04`)
    profile = resolve_domain_profile(icd)
    reg = get_default_registry()
    sim_ctx: dict[str, Any] = {"sizing": sizing}
    for rule_id in profile.electrical_rule_ids:
        if rule_id in reg.electrical_rules:
            rule_plugin = reg.get_electrical(rule_id)
            for gi in rule_plugin.verify_electrical(product_root, icd, sim_ctx):
                issues.append(ECADCheckIssue(gi.category, gi.message))

    summary = {
        "product_id": icd.product_metadata.id,
        "verified_icd_pins": len(icd.electrical_architecture.pin_assignments.pins),
        "kicad_cli_available": shutil.which("kicad-cli") is not None,
        "pcb_step_present": (product_root / "artifacts/ecad/pcb.step").is_file(),
        "issue_count": len(issues),
    }
    return summary, issues
