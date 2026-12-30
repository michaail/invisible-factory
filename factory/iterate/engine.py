"""Spec & Human-Input Iteration Engine (`P3-D03`).

Enables engineers and AI agents to edit `<product>/spec/icd.yaml` (or apply human input
rationale), automatically:
  1. Snapshot baseline metrics before rebuild.
  2. Diff the ICD against git `HEAD` (or an explicit baseline YAML) to detect exact
     changed fields, changed sections, impacted pipeline stages (1..6), and triggered
     HITL governance gates (`context/foundation/factory-spec.yaml`).
  3. Cascade impacted deterministic stages (Stage 1 compile, Stage 2 MCAD if `build123d`
     is available, Stage 3 MuJoCo/CalculiX if installed, Stage 4 KiCad schematic &
     semantic ECAD checks, Stage 5 C11 firmware & proto3 checks, Stage 6 MuJoCo SiL).
  4. Compute structured Before/After engineering deltas and append an auditable record
     to `<product>/spec/iterations.yaml`.
"""

from __future__ import annotations

import importlib.util
import json
import shutil
import subprocess
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import yaml

from factory.ecad_checks.breadboard_builder import build_breadboard_artifacts
from factory.ecad_checks.sch_builder import build_kicad_schematic
from factory.ecad_checks.verify import verify_stage4_ecad
from factory.icd.compiler import compile_stage1
from factory.icd.models import IterationLedger, IterationRecord
from factory.icd.validator import compute_sha256, load_and_validate_icd, load_yaml
from factory.mcad_checks.verify import verify_stage2_mcad
from factory.plugins.profiles import (
    BUILTIN_PROFILES,
    resolve_domain_profile,
    resolve_geometry_provider_id,
)
from factory.plugins.registry import get_default_registry
from factory.sim.dynamics_and_fea import (
    run_linear_static_fea,
    run_workspace_and_inverse_dynamics,
    verify_stage3_sim,
)
from factory.software_checks.verify import verify_stage5_software


class IterationApprovalRequiredError(PermissionError):
    """Raised when an ICD change triggers a HITL gate that lacks explicit human approval."""


@dataclass(frozen=True)
class FieldChange:
    section: str
    path: str
    before: Any
    after: Any


@dataclass(frozen=True)
class IcdDiffReport:
    base_icd_sha256: str
    new_icd_sha256: str
    changed_fields: list[FieldChange]
    changed_sections: list[str]
    impacted_stages: list[int]
    triggered_hitl_gates: list[str]


def _flatten_diff(
    old: Any,
    new: Any,
    prefix: str = "",
    out: list[FieldChange] | None = None,
) -> list[FieldChange]:
    if out is None:
        out = []
    if type(old) is not type(new):
        section = ".".join(prefix.split(".")[:2]) if prefix else "root"
        out.append(FieldChange(section=section, path=prefix or "root", before=old, after=new))
        return out
    if isinstance(old, dict):
        all_keys = sorted(set(old.keys()) | set(new.keys()))
        for k in all_keys:
            child = f"{prefix}.{k}" if prefix else str(k)
            if k not in old:
                section = ".".join(child.split(".")[:2])
                out.append(FieldChange(section=section, path=child, before=None, after=new[k]))
            elif k not in new:
                section = ".".join(child.split(".")[:2])
                out.append(FieldChange(section=section, path=child, before=old[k], after=None))
            else:
                _flatten_diff(old[k], new[k], child, out)
    elif isinstance(old, list):
        if old != new:
            # Match list-of-dicts by `id` or `signal` when possible for readable diffs
            if (
                old
                and new
                and all(isinstance(x, dict) and ("id" in x or "signal" in x) for x in old)
                and all(isinstance(x, dict) and ("id" in x or "signal" in x) for x in new)
            ):
                key_name = "id" if "id" in old[0] else "signal"
                old_map = {str(x[key_name]): x for x in old}
                new_map = {str(x[key_name]): x for x in new}
                for item_k in sorted(set(old_map.keys()) | set(new_map.keys())):
                    child = f"{prefix}[{item_k}]"
                    if item_k not in old_map:
                        section = ".".join(prefix.split(".")[:2])
                        out.append(
                            FieldChange(
                                section=section, path=child, before=None, after=new_map[item_k]
                            )
                        )
                    elif item_k not in new_map:
                        section = ".".join(prefix.split(".")[:2])
                        out.append(
                            FieldChange(
                                section=section, path=child, before=old_map[item_k], after=None
                            )
                        )
                    else:
                        _flatten_diff(old_map[item_k], new_map[item_k], child, out)
            else:
                section = ".".join(prefix.split(".")[:2])
                out.append(FieldChange(section=section, path=prefix, before=old, after=new))
    elif old != new:
        section = ".".join(prefix.split(".")[:2]) if prefix else "root"
        out.append(FieldChange(section=section, path=prefix, before=old, after=new))
    return out


def _map_sections_to_stages_and_gates(
    changed_sections: list[str],
    changed_fields: list[FieldChange],
    domain_profile_id: str = "mechatronics-motion",
) -> tuple[list[int], list[str]]:
    stages: set[int] = {1}
    gates: set[str] = set()
    profile = BUILTIN_PROFILES.get(domain_profile_id, BUILTIN_PROFILES["mechatronics-motion"])
    stage_map = profile.impacted_stages_by_section

    for sec in changed_sections:
        top = sec.split(".")[0]
        if top in stage_map:
            stages.update(stage_map[top])
        if top == "electrical_architecture":
            if any(
                k in sec
                for k in ("power_rails", "actuator_drivers", "pin_assignments", "buses")
            ):
                gates.add("commit_pcb_layout_for_high_current_or_rf_nets")
        elif top == "verification_targets" and any(
            f.section.startswith("verification_targets") for f in changed_fields
        ):
            gates.add("waive_drc_erc_or_fea_warning")

    return sorted(stages), sorted(gates)


def load_baseline_icd_from_git(
    repo_root: Path,
    product_root: Path,
) -> tuple[dict[str, Any] | None, str | None]:
    """Read `HEAD:<rel_icd>` from git if available."""
    try:
        rel = (product_root / "spec/icd.yaml").resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        return None, None
    proc = subprocess.run(
        ["git", "-C", str(repo_root), "show", f"HEAD:{rel}"],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0 or not proc.stdout.strip():
        return None, None
    import hashlib

    raw_bytes = proc.stdout.encode("utf-8")
    data = yaml.safe_load(proc.stdout)
    if not isinstance(data, dict):
        return None, None
    return data, hashlib.sha256(raw_bytes).hexdigest()


def diff_product_icd(
    product_root: Path,
    repo_root: Path | None = None,
    baseline_icd_path: Path | None = None,
) -> IcdDiffReport:
    """Compare current `<product>/spec/icd.yaml` against baseline YAML or git `HEAD`."""
    icd_path = product_root / "spec/icd.yaml"
    new_data = load_yaml(icd_path)
    new_sha = compute_sha256(icd_path)

    old_data: dict[str, Any] | None = None
    old_sha: str | None = None

    if baseline_icd_path is not None and baseline_icd_path.is_file():
        old_data = load_yaml(baseline_icd_path)
        old_sha = compute_sha256(baseline_icd_path)
    elif repo_root is not None:
        old_data, old_sha = load_baseline_icd_from_git(repo_root, product_root)

    if old_data is None or old_sha is None:
        old_data = new_data
        old_sha = new_sha

    changes = _flatten_diff(old_data, new_data)
    sections = sorted({c.section for c in changes})
    profile_id = str(
        new_data.get("product_metadata", {}).get("domain_profile", "mechatronics-motion")
    )
    stages, gates = _map_sections_to_stages_and_gates(
        sections, changes, domain_profile_id=profile_id
    )
    return IcdDiffReport(
        base_icd_sha256=old_sha,
        new_icd_sha256=new_sha,
        changed_fields=changes,
        changed_sections=sections,
        impacted_stages=stages,
        triggered_hitl_gates=gates,
    )


def snapshot_product_metrics(product_root: Path) -> dict[str, Any]:
    """Capture a lightweight, deterministic engineering KPI snapshot from current artifacts."""
    snap: dict[str, Any] = {
        "icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
    }
    mp_path = product_root / "artifacts/mcad/mass_properties.json"
    if mp_path.is_file():
        mp = json.loads(mp_path.read_text(encoding="utf-8"))
        snap["dry_mass_kg"] = mp.get("total_dry_mass_kg")
        snap["mass_budget_kg"] = mp.get("mass_budget_kg")
        snap["interferences"] = len(mp.get("interferences", []))
        snap["envelope_mm"] = mp.get("assembly_bbox_mm", {}).get("size")

    sizing_path = product_root / "artifacts/sim/actuator_sizing.json"
    if sizing_path.is_file():
        sz = json.loads(sizing_path.read_text(encoding="utf-8"))
        snap["reachability_pct"] = sz.get("workspace_check", {}).get("reachability_pct")
        snap["max_effort_utilization_pct"] = sz.get("max_torque_utilization_pct")
        snap["peak_electrical_w"] = sz.get("power_estimate", {}).get("peak_electrical_w")

    fea_path = product_root / "artifacts/fea/fea_summary.json"
    if fea_path.is_file():
        fea = json.loads(fea_path.read_text(encoding="utf-8"))
        snap["fea_safety_factor"] = fea.get("safety_factor")
        snap["fea_max_von_mises_mpa"] = fea.get("max_von_mises_mpa")

    sil_path = product_root / "artifacts/sim/traceability_report.json"
    if sil_path.is_file():
        sil = json.loads(sil_path.read_text(encoding="utf-8"))
        snap["sil_passed"] = sil.get("scenarios_passed")
        snap["sil_total"] = sil.get("scenarios_total")
        snap["sil_all_passed"] = sil.get("all_passed")

    return snap


def compute_metric_deltas(
    before: dict[str, Any],
    after: dict[str, Any],
) -> dict[str, dict[str, Any]]:
    """Compute numeric Before/After deltas for engineering KPIs."""
    numeric_keys = (
        "dry_mass_kg",
        "mass_budget_kg",
        "interferences",
        "reachability_pct",
        "max_effort_utilization_pct",
        "peak_electrical_w",
        "fea_safety_factor",
        "fea_max_von_mises_mpa",
        "sil_passed",
    )
    deltas: dict[str, dict[str, Any]] = {}
    for key in numeric_keys:
        v_before = before.get(key)
        v_after = after.get(key)
        if v_before is None and v_after is None:
            continue
        delta: float | None = None
        if isinstance(v_before, (int, float)) and isinstance(v_after, (int, float)):
            delta = round(float(v_after) - float(v_before), 6)
        deltas[key] = {"before": v_before, "after": v_after, "delta": delta}
    return deltas


def load_iteration_ledger(product_root: Path) -> IterationLedger:
    """Load or initialize `<product>/spec/iterations.yaml`."""
    ledger_path = product_root / "spec/iterations.yaml"
    if ledger_path.is_file():
        raw = load_yaml(ledger_path)
        return IterationLedger.model_validate(raw)
    icd, _, _ = load_and_validate_icd(product_root / "spec/icd.yaml", repo_root=product_root)
    return IterationLedger(product_id=icd.product_metadata.id, iterations=[])


def save_iteration_ledger(product_root: Path, ledger: IterationLedger) -> Path:
    ledger_path = product_root / "spec/iterations.yaml"
    ledger_path.parent.mkdir(parents=True, exist_ok=True)
    text = yaml.safe_dump(ledger.model_dump(mode="json"), sort_keys=False, width=100)
    ledger_path.write_text(text, encoding="utf-8")
    return ledger_path


def run_product_iteration(
    product_root: Path,
    human_input_note: str,
    author: str = "engineer",
    human_approvals: list[str] | None = None,
    strict_hitl: bool = True,
    repo_root: Path | None = None,
    baseline_icd_path: Path | None = None,
    run_pipeline: bool = True,
    record_ledger: bool = True,
) -> dict[str, Any]:
    """Execute a spec/human-input iteration: diff -> HITL check -> cascade -> delta -> ledger."""
    approvals = sorted(set(human_approvals or []))
    metrics_before = snapshot_product_metrics(product_root)
    diff = diff_product_icd(
        product_root=product_root,
        repo_root=repo_root,
        baseline_icd_path=baseline_icd_path,
    )

    unapproved_gates = [g for g in diff.triggered_hitl_gates if g not in approvals]
    if strict_hitl and unapproved_gates:
        flags = " ".join(f"--approve-gate {g}" for g in unapproved_gates)
        raise IterationApprovalRequiredError(
            f"ICD edits in {diff.changed_sections} triggered HITL governance gate(s): "
            f"{unapproved_gates}. Re-run with explicit human sign-off ({flags})."
        )

    stage_results: dict[int, dict[str, Any]] = {}
    all_passed = True

    if run_pipeline:
        # Stage 1: always recompile ICD -> JSON Schema, C headers, icd_params.json, pb2
        s1_res, s1_issues = compile_stage1(
            repo_root=product_root, check_diff=False, require_proto=False
        )
        s1_ok = len(s1_issues) == 0 and s1_res is not None
        stage_results[1] = {
            "passed": s1_ok,
            "issues": [f"[{i.category}] {i.message}" for i in s1_issues],
        }
        all_passed = all_passed and s1_ok

        # Stage 2: rebuild/ingest MCAD via resolved GeometryProvider, then verify
        if s1_ok and 2 in diff.impacted_stages and s1_res is not None:
            provider_id = resolve_geometry_provider_id(s1_res.icd)
            rebuilt = False
            has_b3d = importlib.util.find_spec("build123d") is not None
            if provider_id == "brownfield_step" or has_b3d:
                get_default_registry().get_geometry(provider_id).build_or_ingest(product_root)
                rebuilt = True
            _, s2_issues = verify_stage2_mcad(product_root, rebuild_check=False)
            s2_ok = len(s2_issues) == 0
            stage_results[2] = {
                "passed": s2_ok,
                "rebuilt": rebuilt,
                "issues": [f"[{i.category}] {i.message}" for i in s2_issues],
            }
            all_passed = all_passed and s2_ok

        # Stage 3: re-run active DomainProfile physics backends when impacted
        if s1_ok and 3 in diff.impacted_stages and s1_res is not None:
            profile = resolve_domain_profile(s1_res.icd)
            reg = get_default_registry()
            for backend_id in profile.physics_backend_ids:
                if backend_id == "mujoco_kinematics" and importlib.util.find_spec("mujoco"):
                    run_workspace_and_inverse_dynamics(product_root)
                elif (
                    backend_id == "calculix_linear_fea"
                    and shutil.which("ccx") is not None
                    and importlib.util.find_spec("gmsh") is not None
                ):
                    run_linear_static_fea(product_root)
                elif (
                    backend_id not in {"mujoco_kinematics", "calculix_linear_fea"}
                    and backend_id in reg.physics_backends
                ):
                    reg.get_physics(backend_id).run_analysis(product_root, s1_res.icd)
            _, s3_issues = verify_stage3_sim(product_root)
            s3_ok = len(s3_issues) == 0
            stage_results[3] = {
                "passed": s3_ok,
                "issues": [f"[{i.category}] {i.message}" for i in s3_issues],
            }
            all_passed = all_passed and s3_ok

        # Stage 4: regenerate KiCad schematic ONLY when ecad_ownership_mode == "generated" (P4-R03)
        if s1_ok and 4 in diff.impacted_stages:
            icd_obj = s1_res.icd if s1_res is not None else None
            ecad_mode = (
                icd_obj.product_metadata.ecad_ownership_mode
                if icd_obj is not None
                else "generated"
            )
            if ecad_mode == "generated":
                build_kicad_schematic(product_root)
                build_breadboard_artifacts(product_root, compile_wireviz=True)
            _, s4_issues = verify_stage4_ecad(product_root, run_kicad_cli=True)
            s4_ok = len(s4_issues) == 0
            stage_results[4] = {
                "passed": s4_ok,
                "issues": [f"[{i.category}] {i.message}" for i in s4_issues],
            }
            all_passed = all_passed and s4_ok

        # Stage 5: verify HAL isolation, recompile native C11 firmware, verify proto3 contract
        if s1_ok and 5 in diff.impacted_stages:
            _, s5_issues = verify_stage5_software(product_root)
            s5_ok = len(s5_issues) == 0
            stage_results[5] = {
                "passed": s5_ok,
                "issues": [f"[{i.category}] {i.message}" for i in s5_issues],
            }
            all_passed = all_passed and s5_ok

        # Stage 6: closed-loop SiL via resolved EvalRunnerPlugin
        if s1_ok and 6 in diff.impacted_stages and s1_res is not None:
            profile = resolve_domain_profile(s1_res.icd)
            runner = get_default_registry().get_eval(profile.eval_runner_id)
            s6_rep = runner.run_sil_suite(product_root, s1_res.icd)
            stage_results[6] = {
                "passed": s6_rep.passed,
                "issues": [f"[{i.category}] {i.message}" for i in s6_rep.issues],
            }
            all_passed = all_passed and s6_rep.passed

    metrics_after = snapshot_product_metrics(product_root)
    deltas = compute_metric_deltas(metrics_before, metrics_after)

    ledger = load_iteration_ledger(product_root)
    next_num = len(ledger.iterations) + 1
    iter_id = f"ITER-{next_num:04d}"
    record = IterationRecord(
        iteration_id=iter_id,
        timestamp_utc=datetime.now(UTC).isoformat().replace("+00:00", "Z"),
        author=author,
        human_input_note=human_input_note,
        base_icd_sha256=diff.base_icd_sha256,
        new_icd_sha256=diff.new_icd_sha256,
        changed_sections=diff.changed_sections,
        triggered_hitl_gates=diff.triggered_hitl_gates,
        human_approvals=approvals,
        metrics_before=metrics_before,
        metrics_after=metrics_after,
        all_stages_passed=all_passed,
    )
    if record_ledger:
        ledger.iterations.append(record)
        save_iteration_ledger(product_root, ledger)

    return {
        "iteration_id": iter_id,
        "product_id": ledger.product_id,
        "diff": diff,
        "stage_results": stage_results,
        "metric_deltas": deltas,
        "all_stages_passed": all_passed,
        "record": record,
    }
