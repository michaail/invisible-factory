"""Stage 3 Enclosed Thermal Budget PhysicsBackendPlugin (`smart-lighting`).

First-principles steady-state thermal verification for electronics & LEDs enclosed
inside 3D-printed / molded designer shells (`PLA`, `PETG`, `PC/ABS`) without requiring
MuJoCo or CalculiX for 0-DOF static lighting installations.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from factory.core.diagnostics import GateIssue, StageGateReport
from factory.icd.models import ICDDocument
from factory.icd.validator import compute_sha256
from factory.plugins.domains.lighting.spec_plugin import LightingExtension


class EnclosedThermalBudgetPlugin:
    plugin_id = "enclosed_thermal_budget"

    def run_analysis(self, product_root: Path, icd: ICDDocument) -> StageGateReport:
        ext = LightingExtension.model_validate(icd.extensions["lighting"])
        mp_path = product_root / "artifacts/mcad/mass_properties.json"
        mp: dict[str, Any] = json.loads(mp_path.read_text(encoding="utf-8"))

        # Compute outer dissipating surface area (m^2) and minimum shell service temp ceiling
        shell_parts = [
            p
            for p in mp.get("parts", [])
            if p.get("provenance_role") == "designer_immutable"
        ] or list(mp.get("parts", []))
        total_area_mm2 = sum(float(p.get("surface_area_mm2", 0.0)) for p in shell_parts)
        # Exterior convective area ~50% of total closed thin-wall mesh area (inner + outer walls)
        ext_area_m2 = max(1e-4, 0.5 * total_area_mm2 * 1e-6)

        shell_service_temps = [
            float(p["max_service_temp_c"])
            for p in shell_parts
            if p.get("max_service_temp_c") is not None
        ]
        polymer_ceiling_c = (
            0.80 * min(shell_service_temps) if shell_service_temps else ext.max_shell_temp_c
        )
        max_allowed_c = min(ext.max_shell_temp_c, polymer_ceiling_c)

        rails = {r.id: r for r in icd.electrical_architecture.power_rails}
        raw_led_current_a = sum(
            (ch.pixel_count * ch.max_ma_per_pixel) / 1000.0 for ch in ext.led_channels
        )
        capped_current_a = min(raw_led_current_a, ext.abl_current_limit_a)
        led_rail = rails[ext.led_channels[0].supply_rail]
        led_elec_w = capped_current_a * led_rail.nominal_v
        total_dissipated_w = led_elec_w * ext.led_heat_fraction + ext.logic_quiescent_w

        delta_t_c = total_dissipated_w / (ext.thermal_convection_w_m2_k * ext_area_m2)
        est_shell_temp_c = ext.ambient_temp_c + delta_t_c

        thermal_report: dict[str, Any] = {
            "schema_version": "cpf.thermal_budget/v0.1",
            "product_id": icd.product_metadata.id,
            "source_icd_sha256": compute_sha256(product_root / "spec/icd.yaml"),
            "exterior_surface_area_m2": round(ext_area_m2, 5),
            "raw_led_current_a": round(raw_led_current_a, 3),
            "abl_capped_current_a": round(capped_current_a, 3),
            "led_electrical_power_w": round(led_elec_w, 3),
            "total_dissipated_w": round(total_dissipated_w, 3),
            "ambient_temp_c": ext.ambient_temp_c,
            "estimated_shell_temp_c": round(est_shell_temp_c, 2),
            "max_allowed_temp_c": round(max_allowed_c, 2),
            "thermal_margin_c": round(max_allowed_c - est_shell_temp_c, 2),
            "passed": est_shell_temp_c <= max_allowed_c,
        }

        out_path = product_root / "artifacts/sim/thermal_budget.json"
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            json.dumps(thermal_report, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        return self._evaluate_report(thermal_report, icd)

    def verify_committed_artifacts(
        self, product_root: Path, icd: ICDDocument, expected_icd_sha: str
    ) -> StageGateReport:
        report_path = product_root / "artifacts/sim/thermal_budget.json"
        if not report_path.is_file():
            return self.run_analysis(product_root, icd)
        report: dict[str, Any] = json.loads(report_path.read_text(encoding="utf-8"))
        issues: list[GateIssue] = []
        if report.get("source_icd_sha256") != expected_icd_sha:
            issues.append(
                GateIssue(
                    3, self.plugin_id, "stale_thermal", "thermal_budget.json SHA != spec/icd.yaml"
                )
            )
        rep = self._evaluate_report(report, icd)
        all_issues = (*issues, *rep.issues)
        return StageGateReport(
            stage=3,
            passed=len(all_issues) == 0,
            issues=all_issues,
            metrics=rep.metrics,
            artifacts=("artifacts/sim/thermal_budget.json",),
        )

    def _evaluate_report(
        self, thermal: dict[str, Any], icd: ICDDocument
    ) -> StageGateReport:
        issues: list[GateIssue] = []
        est_c = float(thermal.get("estimated_shell_temp_c", 999.0))
        max_c = float(thermal.get("max_allowed_temp_c", 0.0))
        if est_c > max_c + 1e-6:
            issues.append(
                GateIssue(
                    stage=3,
                    plugin_id=self.plugin_id,
                    category="enclosed_thermal_limit_exceeded",
                    message=(
                        f"Estimated shell temp {est_c:.1f} C exceeds polymer limit "
                        f"{max_c:.1f} C (P_diss={thermal['total_dissipated_w']} W)"
                    ),
                )
            )
        led_w = float(thermal.get("led_electrical_power_w", 0.0))
        if led_w > icd.electrical_architecture.power_budget_w + 1e-6:
            issues.append(
                GateIssue(
                    stage=3,
                    plugin_id=self.plugin_id,
                    category="lighting_power_budget_exceeded",
                    message=(
                        f"LED electrical power {led_w:.2f} W exceeds ICD power_budget_w "
                        f"{icd.electrical_architecture.power_budget_w:.1f} W"
                    ),
                )
            )
        return StageGateReport(
            stage=3,
            passed=len(issues) == 0,
            issues=tuple(issues),
            metrics={"thermal": thermal},
            artifacts=("artifacts/sim/thermal_budget.json",),
        )
