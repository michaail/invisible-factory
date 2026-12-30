"""Lightweight typed plugin protocols, declarative profiles, and static registry (`P4-D03`)."""

from factory.plugins.contracts import (
    DomainExtensionModel,
    DomainSpecPlugin,
    ElectricalRulePlugin,
    EvalRunnerPlugin,
    GeometryMode,
    GeometryProvider,
    PhysicsBackendPlugin,
)
from factory.plugins.profiles import BUILTIN_PROFILES, DomainProfile, resolve_domain_profile
from factory.plugins.registry import PluginRegistry, get_default_registry

__all__ = [
    "BUILTIN_PROFILES",
    "DomainExtensionModel",
    "DomainProfile",
    "DomainSpecPlugin",
    "ElectricalRulePlugin",
    "EvalRunnerPlugin",
    "GeometryMode",
    "GeometryProvider",
    "PhysicsBackendPlugin",
    "PluginRegistry",
    "get_default_registry",
    "resolve_domain_profile",
]
