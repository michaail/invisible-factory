"""Mechatronics DomainSpecPlugin (`mechatronics-motion` profile)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from factory.core.diagnostics import GateIssue
from factory.plugins.contracts import DomainExtensionModel

if TYPE_CHECKING:
    from factory.icd.models import ICDDocument


class MechatronicsExtension(DomainExtensionModel):
    """Optional extension block for mechatronics-motion products."""

    control_architecture: str = "closed_loop_motion"
    enable_gravity_compensation: bool = False


class MechatronicsSpecPlugin:
    plugin_id = "mechatronics_spec"
    extension_key = "mechatronics"
    schema_model = MechatronicsExtension

    def validate_icd(
        self, icd: ICDDocument, ext: DomainExtensionModel | None
    ) -> list[GateIssue]:
        _ = ext
        issues: list[GateIssue] = []
        if icd.kinematic_chain.degrees_of_freedom < 1 or not icd.kinematic_chain.joints:
            issues.append(
                GateIssue(
                    stage=1,
                    plugin_id=self.plugin_id,
                    category="mechatronics_requires_dof",
                    message=(
                        "Profile 'mechatronics-motion' requires kinematic_chain.degrees_of_freedom"
                        " >= 1 and at least one joint."
                    ),
                )
            )
        if not icd.electrical_architecture.actuator_drivers:
            issues.append(
                GateIssue(
                    stage=1,
                    plugin_id=self.plugin_id,
                    category="mechatronics_requires_driver",
                    message=(
                        "Profile 'mechatronics-motion' requires at least one actuator_driver."
                    ),
                )
            )
        return issues

    def render_stage1_artifacts(
        self, icd: ICDDocument, ext: DomainExtensionModel | None, icd_sha256: str
    ) -> dict[str, str]:
        _ = (icd, ext, icd_sha256)
        return {}
