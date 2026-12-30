"""Stage 3 MuJoCo kinematics/dynamics & CalculiX linear FEA plugins (`mechatronics-motion`)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from factory.core.diagnostics import GateIssue, StageGateReport
from factory.icd.models import ICDDocument
from factory.sim.dynamics_and_fea import (
    run_linear_static_fea,
    run_workspace_and_inverse_dynamics,
)


class MujocoKinematicsPlugin:
    plugin_id = "mujoco_kinematics"

    def run_analysis(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        sizing = run_workspace_and_inverse_dynamics(product_root)
        return self._evaluate_sizing(sizing, icd)

    def verify_committed_artifacts(
        self, product_root: Path, icd: ICDDocument, expected_icd_sha: str
    ) -> StageGateReport:
        issues: list[GateIssue] = []
        mjcf_path = product_root / "artifacts/sim/robot.mjcf"
        sizing_path = product_root / "artifacts/sim/actuator_sizing.json"
        if not mjcf_path.is_file():
            issues.append(
                GateIssue(3, self.plugin_id, "missing_mjcf", "artifacts/sim/robot.mjcf missing")
            )
        if not sizing_path.is_file():
            issues.append(
                GateIssue(
                    3,
                    self.plugin_id,
                    "missing_sizing",
                    "artifacts/sim/actuator_sizing.json missing; run `factory sim run`.",
                )
            )
            return StageGateReport(stage=3, passed=False, issues=tuple(issues))

        sizing: dict[str, Any] = json.loads(sizing_path.read_text(encoding="utf-8"))
        if sizing.get("source_icd_sha256") != expected_icd_sha:
            issues.append(
                GateIssue(
                    3, self.plugin_id, "stale_sim", "actuator_sizing.json SHA != spec/icd.yaml"
                )
            )
        rep = self._evaluate_sizing(sizing, icd)
        all_issues = (*issues, *rep.issues)
        return StageGateReport(
            stage=3,
            passed=len(all_issues) == 0,
            issues=all_issues,
            metrics=rep.metrics,
            artifacts=("artifacts/sim/robot.mjcf", "artifacts/sim/actuator_sizing.json"),
        )

    def _evaluate_sizing(self, sizing: dict[str, Any], icd: ICDDocument) -> StageGateReport:
        issues: list[GateIssue] = []
        ws = dict(sizing.get("workspace_check", {}))
        if float(ws.get("reachability_pct", 0.0)) < 100.0 or int(
            ws.get("self_collision_count", 1)
        ) > 0:
            issues.append(
                GateIssue(
                    3,
                    self.plugin_id,
                    "workspace_collision",
                    f"Workspace reachability={ws.get('reachability_pct')}% with "
                    f"{ws.get('self_collision_count')} self-collision(s)",
                )
            )
        max_util = float(sizing.get("max_torque_utilization_pct", 999.0))
        target_util = icd.verification_targets.max_torque_utilization_pct
        if max_util > target_util:
            issues.append(
                GateIssue(
                    3,
                    self.plugin_id,
                    "torque_utilization_exceeded",
                    f"Max effort utilization {max_util:.2f}% exceeds target {target_util:.1f}%",
                )
            )
        peak_w = float(sizing.get("power_estimate", {}).get("peak_electrical_w", 999.0))
        if peak_w > icd.electrical_architecture.power_budget_w:
            issues.append(
                GateIssue(
                    3,
                    self.plugin_id,
                    "power_budget_exceeded",
                    f"Peak electrical power {peak_w:.2f} W exceeds budget "
                    f"{icd.electrical_architecture.power_budget_w:.1f} W",
                )
            )
        return StageGateReport(
            stage=3,
            passed=len(issues) == 0,
            issues=tuple(issues),
            metrics={"sizing": sizing},
            artifacts=("artifacts/sim/robot.mjcf", "artifacts/sim/actuator_sizing.json"),
        )


class CalculixLinearFeaPlugin:
    plugin_id = "calculix_linear_fea"

    def run_analysis(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        fea = run_linear_static_fea(product_root)
        return self._evaluate_fea(fea, icd)

    def verify_committed_artifacts(
        self, product_root: Path, icd: ICDDocument, expected_icd_sha: str
    ) -> StageGateReport:
        fea_path = product_root / "artifacts/fea/fea_summary.json"
        if not fea_path.is_file():
            return StageGateReport(
                stage=3,
                passed=False,
                issues=(
                    GateIssue(
                        3, self.plugin_id, "missing_fea", "artifacts/fea/fea_summary.json missing"
                    ),
                ),
            )
        fea: dict[str, Any] = json.loads(fea_path.read_text(encoding="utf-8"))
        issues: list[GateIssue] = []
        if fea.get("source_icd_sha256") != expected_icd_sha:
            issues.append(
                GateIssue(3, self.plugin_id, "stale_fea", "fea_summary.json SHA != spec/icd.yaml")
            )
        rep = self._evaluate_fea(fea, icd)
        all_issues = (*issues, *rep.issues)
        return StageGateReport(
            stage=3,
            passed=len(all_issues) == 0,
            issues=all_issues,
            metrics=rep.metrics,
            artifacts=("artifacts/fea/fea_summary.json",),
        )

    def _evaluate_fea(self, fea: dict[str, Any], icd: ICDDocument) -> StageGateReport:
        issues: list[GateIssue] = []
        sf = float(fea.get("safety_factor", 0.0))
        if sf < icd.verification_targets.min_fea_safety_factor:
            issues.append(
                GateIssue(
                    3,
                    self.plugin_id,
                    "fea_safety_factor_low",
                    f"FEA safety factor {sf:.2f} < target "
                    f"{icd.verification_targets.min_fea_safety_factor:.2f}",
                )
            )
        return StageGateReport(
            stage=3,
            passed=len(issues) == 0,
            issues=tuple(issues),
            metrics={"fea": fea},
            artifacts=("artifacts/fea/fea_summary.json",),
        )
