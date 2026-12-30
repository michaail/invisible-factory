"""Stage 4 FOC actuator electrical verification plugin (`mechatronics-motion`)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

from factory.core.diagnostics import GateIssue
from factory.icd.models import ICDDocument


class FocActuatorPowerPlugin:
    """Verifies actuator drivers against Stage 3 peak electrical sizing & power rail budgets."""

    plugin_id = "foc_actuator_power"

    def verify_electrical(
        self, product_root: Path, icd: ICDDocument, sim_context: dict[str, Any]
    ) -> list[GateIssue]:
        _ = product_root
        issues: list[GateIssue] = []
        sizing = sim_context.get("sizing")
        if not isinstance(sizing, dict):
            return issues
        peak_i = float(sizing.get("power_estimate", {}).get("peak_vbus_current_a", 0.0))
        vbus = icd.electrical_architecture.power_rails[0]
        if peak_i > vbus.max_current_a + 1e-6:
            issues.append(
                GateIssue(
                    stage=4,
                    plugin_id=self.plugin_id,
                    category="vbus_current_exceeded",
                    message=(
                        f"Simulated peak bus current {peak_i:.2f} A exceeds rail "
                        f"'{vbus.id}' max_current_a ({vbus.max_current_a:.2f} A)"
                    ),
                )
            )
        return issues
