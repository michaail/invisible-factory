"""Static in-tree plugin registry with optional `importlib.metadata` entry-point discovery."""

from __future__ import annotations

from dataclasses import dataclass, field

from factory.plugins.contracts import (
    DomainSpecPlugin,
    ElectricalRulePlugin,
    EvalRunnerPlugin,
    GeometryProvider,
    PhysicsBackendPlugin,
)


@dataclass
class PluginRegistry:
    """Typed registry of domain spec, geometry, electrical, physics, and eval plugins."""

    spec_plugins: dict[str, DomainSpecPlugin] = field(default_factory=dict)
    geometry_providers: dict[str, GeometryProvider] = field(default_factory=dict)
    electrical_rules: dict[str, ElectricalRulePlugin] = field(default_factory=dict)
    physics_backends: dict[str, PhysicsBackendPlugin] = field(default_factory=dict)
    eval_runners: dict[str, EvalRunnerPlugin] = field(default_factory=dict)

    def register_spec(self, plugin: DomainSpecPlugin) -> None:
        self.spec_plugins[plugin.plugin_id] = plugin

    def register_geometry(self, plugin: GeometryProvider) -> None:
        self.geometry_providers[plugin.plugin_id] = plugin

    def register_electrical(self, plugin: ElectricalRulePlugin) -> None:
        self.electrical_rules[plugin.plugin_id] = plugin

    def register_physics(self, plugin: PhysicsBackendPlugin) -> None:
        self.physics_backends[plugin.plugin_id] = plugin

    def register_eval(self, plugin: EvalRunnerPlugin) -> None:
        self.eval_runners[plugin.plugin_id] = plugin

    def get_spec(self, plugin_id: str) -> DomainSpecPlugin:
        return self.spec_plugins[plugin_id]

    def get_geometry(self, plugin_id: str) -> GeometryProvider:
        return self.geometry_providers[plugin_id]

    def get_electrical(self, plugin_id: str) -> ElectricalRulePlugin:
        return self.electrical_rules[plugin_id]

    def get_physics(self, plugin_id: str) -> PhysicsBackendPlugin:
        return self.physics_backends[plugin_id]

    def get_eval(self, plugin_id: str) -> EvalRunnerPlugin:
        return self.eval_runners[plugin_id]


_DEFAULT_REGISTRY: PluginRegistry | None = None


def build_default_registry() -> PluginRegistry:
    """Populate the default in-tree registry with all built-in Phase 4 plugins."""
    from factory.plugins.domains.mechatronics.spec_plugin import MechatronicsSpecPlugin

    reg = PluginRegistry()
    reg.register_spec(MechatronicsSpecPlugin())

    # Optional built-in plugins registered lazily as milestones land
    try:
        from factory.plugins.geometry.build123d_greenfield import Build123dGreenfieldProvider

        reg.register_geometry(Build123dGreenfieldProvider())
    except ImportError:
        pass
    try:
        from factory.plugins.geometry.brownfield_step import BrownfieldStepProvider

        reg.register_geometry(BrownfieldStepProvider())
    except ImportError:
        pass
    try:
        from factory.plugins.domains.mechatronics.physics_plugins import (
            CalculixLinearFeaPlugin,
            MujocoKinematicsPlugin,
        )

        reg.register_physics(MujocoKinematicsPlugin())
        reg.register_physics(CalculixLinearFeaPlugin())
    except ImportError:
        pass
    try:
        from factory.plugins.domains.mechatronics.electrical_plugin import FocActuatorPowerPlugin

        reg.register_electrical(FocActuatorPowerPlugin())
    except ImportError:
        pass
    try:
        from factory.plugins.domains.mechatronics.eval_plugin import MujocoMechanismEvalPlugin

        reg.register_eval(MujocoMechanismEvalPlugin())
    except ImportError:
        pass
    try:
        from factory.plugins.domains.lighting.electrical_plugin import LedVdropAndInjectionPlugin
        from factory.plugins.domains.lighting.eval_plugin import LightingPixelEvalPlugin
        from factory.plugins.domains.lighting.physics_plugin import EnclosedThermalBudgetPlugin
        from factory.plugins.domains.lighting.spec_plugin import LightingSpecPlugin

        reg.register_spec(LightingSpecPlugin())
        reg.register_physics(EnclosedThermalBudgetPlugin())
        reg.register_electrical(LedVdropAndInjectionPlugin())
        reg.register_eval(LightingPixelEvalPlugin())
    except ImportError:
        pass
    try:
        from factory.plugins.domains.aero_rc.spec_plugin import AeroRcSpecPlugin

        reg.register_spec(AeroRcSpecPlugin())
    except ImportError:
        pass

    return reg


def get_default_registry() -> PluginRegistry:
    global _DEFAULT_REGISTRY
    if _DEFAULT_REGISTRY is None:
        _DEFAULT_REGISTRY = build_default_registry()
    return _DEFAULT_REGISTRY


def reset_default_registry() -> None:
    global _DEFAULT_REGISTRY
    _DEFAULT_REGISTRY = None
