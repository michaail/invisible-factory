"""Stage 4 (`4_ecad_and_harness_verification`) deterministic verification gate.

Enforces context/foundation/factory-spec.yaml & R-03 / SC-03:
  1. Optional headless `kicad-cli` PCB DRC & 3D STEP export (`artifacts/ecad/pcb.step`)
  2. Semantic netlist-to-ICD diff: verifies 100% of `spec/icd.yaml` MCU GPIO pin -> net_name links
  3. Semantic BOM V/I/P derating check: enforces >= 30% V and >= 25% I/P margins against
     `spec/icd.yaml` rails and Stage 3 `artifacts/sim/actuator_sizing.json`
  4. WireViz harness freshness & wire-gauge AWG ampacity verification
"""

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

# Conservative chassis-wiring ampacity table (A) by AWG gauge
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

    # Build map: MCU ref ("U1") pin number (int GPIO or pin string) -> net name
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

        # Check rail peak voltage (nominal + transient clamp) against >= 30% voltage derating
        v_limit = v_max * v_factor
        if rail.transient_clamp_max_v > v_limit + 1e-6:
            issues.append(
                ECADCheckIssue(
                    "voltage_derating_violation",
                    f"{ref} ({row['Value']}) V_max={v_max:.1f} V derated limit {v_limit:.2f} V "
                    f"< rail {rail_id} clamp {rail.transient_clamp_max_v:.2f} V",
                )
            )

        # Cross-check VBUS_24V series power-path components against Stage 3 simulated bus current
        is_series_bus_part = rail_id == "VBUS_24V" and load_i >= 0.5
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


def verify_harnesses_and_ampacity(repo_root: Path, icd: ICDDocument) -> list[ECADCheckIssue]:
    """Verify WireViz harness artifacts exist and cable AWG gauges satisfy ampacity margins."""
    issues: list[ECADCheckIssue] = []
    harness_yml = repo_root / "ecad/harnesses/pan_tilt_harness.yml"
    out_dir = repo_root / "artifacts/ecad/harnesses"
    svg_path = out_dir / "pan_tilt_harness.svg"
    bom_path = out_dir / "pan_tilt_harness.bom.tsv"

    if not harness_yml.is_file():
        return [
            ECADCheckIssue("missing_harness_yaml", "ecad/harnesses/pan_tilt_harness.yml missing")
        ]
    if not svg_path.is_file() or not bom_path.is_file():
        issues.append(
            ECADCheckIssue(
                "missing_wireviz_outputs",
                "Compiled WireViz outputs (SVG/BOM TSV) missing in artifacts/ecad/harnesses/",
            )
        )

    data = yaml.safe_load(harness_yml.read_text(encoding="utf-8"))
    cables = dict(data.get("cables", {}))
    vbus_max_a = next(
        r.max_current_a for r in icd.electrical_architecture.power_rails if r.id == "VBUS_24V"
    )
    drv_max_a = max(
        d.configured_current_limit_a for d in icd.electrical_architecture.actuator_drivers
    )
    i_factor = 1.0 - icd.electrical_architecture.derating_policy.min_current_margin_pct / 100.0

    required_loads = {
        "W_UMBILICAL": vbus_max_a,
        "W_PAN_MOT": drv_max_a,
        "W_TILT_MOT": drv_max_a,
        "W_PAN_ENC": 0.15,
        "W_TILT_ENC": 0.15,
    }
    for cable_id, expected_a in required_loads.items():
        if cable_id not in cables:
            issues.append(ECADCheckIssue("missing_cable", f"Cable '{cable_id}' missing in harness"))
            continue
        gauge_str = str(cables[cable_id].get("gauge", ""))
        try:
            awg = int(gauge_str.split()[0])
        except (ValueError, IndexError):
            issues.append(
                ECADCheckIssue("invalid_gauge", f"Cable '{cable_id}' invalid gauge '{gauge_str}'")
            )
            continue
        ampacity = AWG_AMPACITY_A.get(awg)
        if ampacity is None or expected_a > ampacity * i_factor:
            issues.append(
                ECADCheckIssue(
                    "ampacity_violation",
                    f"Cable '{cable_id}' ({awg} AWG, {ampacity} A) insufficient for "
                    f"{expected_a:.2f} A with derating",
                )
            )

    return issues


def run_kicad_cli_checks(repo_root: Path, export_step: bool = True) -> list[ECADCheckIssue]:
    """Run headless `kicad-cli` schematic ERC/exports + PCB DRC/STEP when kicad-cli is present."""
    kicad_cli = shutil.which("kicad-cli")
    if kicad_cli is None:
        return []

    issues: list[ECADCheckIssue] = []
    sch_path = repo_root / "ecad/kicad/pan_tilt_controller.kicad_sch"
    if sch_path.is_file():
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

        # Export live netlist.xml & bom.csv directly from pan_tilt_controller.kicad_sch
        netlist_out = repo_root / "artifacts/ecad/netlist.xml"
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

        bom_out = repo_root / "artifacts/ecad/bom.csv"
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

    pcb_path = repo_root / "ecad/kicad/pan_tilt_controller.kicad_pcb"
    if not pcb_path.is_file():
        return issues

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
        step_out = repo_root / "artifacts/ecad/pcb.step"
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
    """Run complete Stage 4 blocking verification gate."""
    icd, _req, s1_issues = load_and_validate_icd(repo_root / "spec/icd.yaml", repo_root=repo_root)
    if s1_issues:
        return {}, [ECADCheckIssue("stage1_invalid", i.message) for i in s1_issues]

    sizing: dict[str, Any] | None = None
    sizing_path = repo_root / "artifacts/sim/actuator_sizing.json"
    if sizing_path.is_file():
        sizing = json.loads(sizing_path.read_text(encoding="utf-8"))

    issues: list[ECADCheckIssue] = []
    if run_kicad_cli:
        issues.extend(run_kicad_cli_checks(repo_root, export_step=True))
    issues.extend(diff_netlist_against_icd(repo_root / "artifacts/ecad/netlist.xml", icd))
    issues.extend(verify_bom_derating(repo_root / "artifacts/ecad/bom.csv", icd, sizing=sizing))
    issues.extend(verify_harnesses_and_ampacity(repo_root, icd))

    summary = {
        "product_id": icd.product_metadata.id,
        "verified_icd_pins": len(icd.electrical_architecture.pin_assignments.pins),
        "kicad_cli_available": shutil.which("kicad-cli") is not None,
        "pcb_step_present": (repo_root / "artifacts/ecad/pcb.step").is_file(),
        "issue_count": len(issues),
    }
    return summary, issues
