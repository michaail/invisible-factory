"""Aero-RC DomainSpecPlugin (`aero-rc` profile, strictly low-order non-CFD per `P4-SC03`)."""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import Field

from factory.core.diagnostics import GateIssue
from factory.plugins.contracts import DomainExtensionModel

if TYPE_CHECKING:
    from factory.icd.models import ICDDocument


class AeroSurfaceSpec(DomainExtensionModel):
    id: str
    airfoil_profile: str
    span_mm: float = Field(gt=0)
    chord_mm: float = Field(gt=0)
    max_deflection_deg: float = Field(gt=0, le=60.0)


class AeroRcExtension(DomainExtensionModel):
    """Low-order analytical / 2D-polar aero parameters (3D CFD remains excluded)."""

    cruise_airspeed_m_s: float = Field(gt=0)
    min_thrust_to_weight: float = Field(default=1.3, gt=0)
    static_margin_pct: float = Field(default=10.0, ge=2.0, le=35.0)
    surfaces: list[AeroSurfaceSpec] = Field(min_length=1)


class AeroRcSpecPlugin:
    plugin_id = "aero_rc_spec"
    extension_key = "aero"

    @property
    def schema_model(self) -> type[DomainExtensionModel]:
        return AeroRcExtension

    def validate_icd(
        self, icd: ICDDocument, ext: DomainExtensionModel | None
    ) -> list[GateIssue]:
        _ = icd
        if not isinstance(ext, AeroRcExtension):
            return [
                GateIssue(
                    stage=1,
                    plugin_id=self.plugin_id,
                    category="missing_aero_extension",
                    message="Profile 'aero-rc' requires `extensions.aero` specification block.",
                )
            ]
        return []

    def render_stage1_artifacts(
        self, icd: ICDDocument, ext: DomainExtensionModel | None, icd_sha256: str
    ) -> dict[str, str]:
        _ = (icd, ext, icd_sha256)
        return {}
