"""Declarative DomainProfile composition for multi-domain products (zero plugin runtime)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from factory.icd.models import ICDDocument


@dataclass(frozen=True)
class DomainProfile:
    """Maps a domain profile ID to the concrete plugins active across Stages 1-6."""

    profile_id: str
    spec_plugin_id: str
    default_geometry_provider_id: str
    physics_backend_ids: tuple[str, ...]
    electrical_rule_ids: tuple[str, ...]
    eval_runner_id: str
    impacted_stages_by_section: dict[str, tuple[int, ...]]


BUILTIN_PROFILES: dict[str, DomainProfile] = {
    "mechatronics-motion": DomainProfile(
        profile_id="mechatronics-motion",
        spec_plugin_id="mechatronics_spec",
        default_geometry_provider_id="build123d_greenfield",
        physics_backend_ids=("mujoco_kinematics", "calculix_linear_fea"),
        electrical_rule_ids=("foc_actuator_power",),
        eval_runner_id="mujoco_mechanism_sil",
        impacted_stages_by_section={
            "mechanical_interfaces": (1, 2, 3, 6),
            "kinematic_chain": (1, 2, 3, 5, 6),
            "electrical_architecture": (1, 4, 5, 6),
            "software_contracts": (1, 5, 6),
            "verification_targets": (1, 2, 3, 4, 5, 6),
            "product_metadata": (1,),
        },
    ),
    "smart-lighting": DomainProfile(
        profile_id="smart-lighting",
        spec_plugin_id="lighting_spec",
        default_geometry_provider_id="brownfield_step",
        physics_backend_ids=("enclosed_thermal_budget",),
        electrical_rule_ids=("led_vdrop_and_injection",),
        eval_runner_id="lighting_pixel_sil",
        impacted_stages_by_section={
            "mechanical_interfaces": (1, 2, 3),
            "extensions": (1, 2, 3, 4, 5, 6),
            "electrical_architecture": (1, 3, 4, 5, 6),
            "software_contracts": (1, 5, 6),
            "verification_targets": (1, 2, 3, 4, 5, 6),
            "product_metadata": (1,),
        },
    ),
    "aero-rc": DomainProfile(
        profile_id="aero-rc",
        spec_plugin_id="aero_rc_spec",
        default_geometry_provider_id="brownfield_step",
        physics_backend_ids=("low_order_aero_polar", "mujoco_kinematics", "calculix_linear_fea"),
        electrical_rule_ids=("aero_esc_bec_budget",),
        eval_runner_id="mujoco_mechanism_sil",
        impacted_stages_by_section={
            "mechanical_interfaces": (1, 2, 3, 6),
            "kinematic_chain": (1, 2, 3, 5, 6),
            "extensions": (1, 3, 4, 6),
            "electrical_architecture": (1, 4, 5, 6),
            "software_contracts": (1, 5, 6),
            "verification_targets": (1, 2, 3, 4, 5, 6),
            "product_metadata": (1,),
        },
    ),
}


def resolve_domain_profile(icd: ICDDocument) -> DomainProfile:
    """Resolve the active DomainProfile for an ICD (defaults to `mechatronics-motion`)."""
    pid = icd.product_metadata.domain_profile
    if pid not in BUILTIN_PROFILES:
        known = sorted(BUILTIN_PROFILES.keys())
        raise ValueError(f"Unknown domain_profile '{pid}'. Registered profiles: {known}")
    return BUILTIN_PROFILES[pid]


def resolve_geometry_provider_id(icd: ICDDocument) -> str:
    """Select the Stage 2 GeometryProvider ID from ownership mode or domain profile default."""
    if icd.product_metadata.mcad_ownership_mode == "brownfield_assisted":
        return "brownfield_step"
    if icd.product_metadata.mcad_ownership_mode == "build123d_master":
        return "build123d_greenfield"
    return resolve_domain_profile(icd).default_geometry_provider_id
