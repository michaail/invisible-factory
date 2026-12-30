"""Stage 6 MuJoCo closed-loop mechanism SiL & Viser digital twin EvalRunnerPlugin."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from typing import Any

from factory.core.diagnostics import GateIssue, StageGateReport
from factory.icd.models import ICDDocument
from factory.workspace import load_product_sil_runner


class MujocoMechanismEvalPlugin:
    plugin_id = "mujoco_mechanism_sil"

    def run_sil_suite(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        _ = icd
        sil_mod = load_product_sil_runner(product_root)
        if importlib.util.find_spec("mujoco") is not None:
            report, raw_issues = sil_mod.run_sil_eval_suite(product_root)
        else:
            report, raw_issues = sil_mod.verify_stage6_report(product_root)
        issues = tuple(
            GateIssue(stage=6, plugin_id=self.plugin_id, category=i.scenario_id, message=i.message)
            for i in raw_issues
        )
        return StageGateReport(
            stage=6,
            passed=len(issues) == 0,
            issues=issues,
            metrics=report,
            artifacts=("artifacts/sim/traceability_report.json",),
        )

    def verify_committed_report(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        _ = icd
        sil_mod = load_product_sil_runner(product_root)
        report, raw_issues = sil_mod.verify_stage6_report(product_root)
        issues = tuple(
            GateIssue(stage=6, plugin_id=self.plugin_id, category=i.scenario_id, message=i.message)
            for i in raw_issues
        )
        return StageGateReport(
            stage=6,
            passed=len(issues) == 0,
            issues=issues,
            metrics=report,
            artifacts=("artifacts/sim/traceability_report.json",),
        )

    def create_viser_bridge(self, product_root: Path, icd: ICDDocument) -> Any:
        _ = icd
        sil_mod = load_product_sil_runner(product_root)
        return sil_mod.create_twin_controller(product_root)
