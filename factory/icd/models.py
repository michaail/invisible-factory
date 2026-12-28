"""Pydantic v2 schema models for spec/icd.yaml and spec/requirements.yaml.

Strictly enforces context/foundation/factory-spec.yaml invariants:
- Required ICD sections (`icd_contract.required_sections`)
- Canonical SI units (`mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`)
"""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


class StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid")


class CanonicalUnits(StrictModel):
    length: Literal["mm"] = "mm"
    mass: Literal["kg"] = "kg"
    angle: Literal["deg"] = "deg"
    torque: Literal["Nm"] = "Nm"
    force: Literal["N"] = "N"
    voltage: Literal["V"] = "V"
    current: Literal["A"] = "A"
    frequency: Literal["Hz"] = "Hz"


class ProductMetadata(StrictModel):
    id: str = Field(min_length=1)
    name: str = Field(min_length=1)
    version: str = Field(min_length=1)
    target_environment: str = Field(min_length=1)
    safety_class: str = Field(min_length=1)
    mcad_ownership_mode: Literal[
        "build123d_master", "fusion_master", "hybrid_skeleton"
    ] = "build123d_master"


class Vector3MM(StrictModel):
    x: float = Field(gt=0)
    y: float = Field(gt=0)
    z: float = Field(gt=0)


class MountingPattern(StrictModel):
    id: str
    standard: str
    bolt_circle_or_pitch_mm: float = Field(gt=0)
    hole_diameter_mm: float = Field(gt=0)
    hole_count: int = Field(ge=1)
    surface_frame: str


class KeepOutZone(StrictModel):
    id: str
    description: str
    center_mm: tuple[float, float, float]
    size_mm: tuple[float, float, float]
    restricted_domains: list[str] = Field(min_length=1)


class LinkParameters(StrictModel):
    base_to_pan_shoulder_mm: float = Field(gt=0)
    pan_to_tilt_axis_offset_mm: float = Field(gt=0)
    tilt_axis_to_payload_com_mm: float = Field(gt=0)
    base_wall_thickness_mm: float = Field(gt=0)
    yoke_wall_thickness_mm: float = Field(gt=0)
    tilt_bracket_thickness_mm: float = Field(gt=0)
    pcb_outline_mm: Vector3MM
    collision_hull_prefix: str = "COL_"
    joint_frame_prefix: str = "JNT_"


class MechanicalInterfaces(StrictModel):
    envelope_mm: Vector3MM
    mass_budget_kg: float = Field(gt=0)
    mounting_patterns: list[MountingPattern] = Field(min_length=1)
    keep_out_zones: list[KeepOutZone] = Field(min_length=1)
    link_parameters: LinkParameters


class JointSpec(StrictModel):
    id: str
    cad_frame: str
    type: Literal["revolute", "prismatic"]
    parent_link: str
    child_link: str
    axis: tuple[float, float, float]
    origin_mm: tuple[float, float, float]
    gear_ratio: float = Field(gt=0)
    drivetrain_efficiency: float = Field(gt=0, le=1.0)
    motor_continuous_torque_nm: float = Field(gt=0)
    motor_peak_torque_nm: float = Field(gt=0)
    joint_continuous_torque_nm: float = Field(gt=0)
    joint_peak_torque_nm: float = Field(gt=0)
    max_velocity_deg_s: float = Field(gt=0)
    max_accel_deg_s2: float = Field(gt=0)
    encoder_resolution_bits: int = Field(ge=8, le=24)
    estimated_damping_nm_s_rad: float = Field(ge=0)
    estimated_friction_nm: float = Field(ge=0)


class JointMotionLimit(StrictModel):
    min_deg: float
    max_deg: float
    soft_margin_deg: float = Field(ge=0)

    @model_validator(mode="after")
    def _check_bounds(self) -> JointMotionLimit:
        if self.min_deg >= self.max_deg:
            raise ValueError(f"min_deg ({self.min_deg}) must be < max_deg ({self.max_deg})")
        if (self.max_deg - self.min_deg) <= 2.0 * self.soft_margin_deg:
            raise ValueError("soft_margin_deg leaves no usable motion range")
        return self


class TargetWorkspace(StrictModel):
    pan_sweep_deg: tuple[float, float]
    tilt_sweep_deg: tuple[float, float]
    sample_grid_points: int = Field(ge=1)
    allow_self_collision: bool = False


class PayloadProfile(StrictModel):
    nominal_mass_kg: float = Field(gt=0)
    overload_factor: float = Field(ge=1.0)
    overload_mass_kg: float = Field(gt=0)
    com_offset_mm: tuple[float, float, float]
    bounding_box_mm: tuple[float, float, float]

    @model_validator(mode="after")
    def _check_overload(self) -> PayloadProfile:
        expected = self.nominal_mass_kg * self.overload_factor
        if abs(self.overload_mass_kg - expected) > 1e-3:
            raise ValueError(
                f"overload_mass_kg ({self.overload_mass_kg}) must equal "
                f"nominal_mass_kg * overload_factor ({expected:.4f})"
            )
        return self


class KinematicChain(StrictModel):
    degrees_of_freedom: int = Field(ge=1)
    cycle_time_s: float = Field(gt=0)
    joints: list[JointSpec] = Field(min_length=1)
    motion_limits: dict[str, JointMotionLimit]
    target_workspace: TargetWorkspace
    payload_profile: PayloadProfile

    @model_validator(mode="after")
    def _check_joints_and_limits(self) -> KinematicChain:
        if len(self.joints) != self.degrees_of_freedom:
            raise ValueError(
                f"degrees_of_freedom ({self.degrees_of_freedom}) "
                f"!= len(joints) ({len(self.joints)})"
            )
        joint_ids = [j.id for j in self.joints]
        if len(set(joint_ids)) != len(joint_ids):
            raise ValueError("Duplicate joint IDs detected in kinematic_chain.joints")
        for jid in joint_ids:
            if jid not in self.motion_limits:
                raise ValueError(f"Missing motion_limits entry for joint '{jid}'")
        return self


class DeratingPolicy(StrictModel):
    min_voltage_margin_pct: float = Field(ge=0, lt=100)
    min_current_margin_pct: float = Field(ge=0, lt=100)
    min_power_margin_pct: float = Field(ge=0, lt=100)


class PowerRail(StrictModel):
    id: str
    nominal_v: float = Field(gt=0)
    min_v: float = Field(gt=0)
    max_v: float = Field(gt=0)
    transient_clamp_max_v: float = Field(gt=0)
    max_current_a: float = Field(gt=0)
    protection: str

    @model_validator(mode="after")
    def _check_voltage_ordering(self) -> PowerRail:
        if not (self.min_v < self.nominal_v < self.max_v <= self.transient_clamp_max_v):
            raise ValueError(
                f"PowerRail '{self.id}' voltages must satisfy "
                "min_v < nominal_v < max_v <= transient_clamp_max_v"
            )
        return self


class BusDevice(StrictModel):
    id: str
    part: str | None = None
    address: str | None = None
    role: str | None = None
    chip_select_signal: str | None = None


class BusSpec(StrictModel):
    id: str
    protocol: Literal["can_2_0b", "spi", "i2c", "uart", "usb_cdc_jtag"]
    mcu_peripheral: str
    frequency_hz: int = Field(gt=0)
    rail: str
    transceiver: str | None = None
    devices: list[BusDevice] = Field(min_length=1)


class ActuatorDriver(StrictModel):
    id: str
    joint_id: str
    ic_part: str
    supply_rail: str
    rated_operating_max_v: float = Field(gt=0)
    rated_abs_max_v: float = Field(gt=0)
    rated_peak_current_a: float = Field(gt=0)
    rated_rms_current_a: float = Field(gt=0)
    configured_current_limit_a: float = Field(gt=0)
    pwm_frequency_hz: int = Field(gt=0)
    control_mode: str


class PinEntry(StrictModel):
    signal: str
    gpio: int = Field(ge=0)
    direction: Literal["in", "out", "bidir", "analog_in"]
    net_name: str
    subsystem: str


class PinAssignments(StrictModel):
    mcu: str
    reserved_system_pins: list[int] = Field(default_factory=list)
    pins: list[PinEntry] = Field(min_length=1)


class SafetyInterlock(StrictModel):
    id: str
    trigger: str
    action: str
    max_response_ms: float = Field(gt=0)


class ElectricalArchitecture(StrictModel):
    power_budget_w: float = Field(gt=0)
    derating_policy: DeratingPolicy
    power_rails: list[PowerRail] = Field(min_length=1)
    buses: list[BusSpec] = Field(min_length=1)
    actuator_drivers: list[ActuatorDriver] = Field(min_length=1)
    pin_assignments: PinAssignments
    safety_interlocks: list[SafetyInterlock] = Field(min_length=1)


class FaultCodeSpec(StrictModel):
    code: int = Field(ge=0)
    name: str
    severity: Literal["info", "warning", "error", "critical"]
    latching: bool


class SoftwareContracts(StrictModel):
    telemetry_schema_ref: str
    command_schema_ref: str
    control_loop_hz: float = Field(gt=0)
    telemetry_publish_hz: float = Field(gt=0)
    can_heartbeat_timeout_ms: float = Field(gt=0)
    fault_codes: list[FaultCodeSpec] = Field(min_length=1)


class SteadyStateErrorTarget(StrictModel):
    value: float = Field(gt=0)
    unit: Literal["deg", "mm"]


class VerificationTargets(StrictModel):
    max_torque_utilization_pct: float = Field(gt=0, le=100.0)
    min_fea_safety_factor: float = Field(ge=1.0)
    max_settling_time_ms: float = Field(gt=0)
    max_overshoot_pct: float = Field(ge=0, le=100.0)
    max_steady_state_error: SteadyStateErrorTarget


class ICDDocument(StrictModel):
    apiVersion: Literal["cpf.icd/v0.1"]
    kind: Literal["InterfaceControlDocument"]
    canonical_units: CanonicalUnits
    product_metadata: ProductMetadata
    mechanical_interfaces: MechanicalInterfaces
    kinematic_chain: KinematicChain
    electrical_architecture: ElectricalArchitecture
    software_contracts: SoftwareContracts
    verification_targets: VerificationTargets

    @model_validator(mode="after")
    def _check_cross_section_integrity(self) -> ICDDocument:
        prefix = self.mechanical_interfaces.link_parameters.joint_frame_prefix
        joint_ids = {j.id for j in self.kinematic_chain.joints}
        for joint in self.kinematic_chain.joints:
            if not joint.cad_frame.startswith(prefix):
                raise ValueError(
                    f"Joint '{joint.id}' cad_frame '{joint.cad_frame}' must start with '{prefix}'"
                )

        rail_ids = {r.id for r in self.electrical_architecture.power_rails}
        for bus in self.electrical_architecture.buses:
            if bus.rail not in rail_ids:
                raise ValueError(f"Bus '{bus.id}' references unknown rail '{bus.rail}'")
        for drv in self.electrical_architecture.actuator_drivers:
            if drv.joint_id not in joint_ids:
                raise ValueError(f"Driver '{drv.id}' references unknown joint '{drv.joint_id}'")
            if drv.supply_rail not in rail_ids:
                raise ValueError(
                    f"Driver '{drv.id}' references unknown supply rail '{drv.supply_rail}'"
                )

        codes = [f.code for f in self.software_contracts.fault_codes]
        names = [f.name for f in self.software_contracts.fault_codes]
        if len(set(codes)) != len(codes):
            raise ValueError(
                "Duplicate fault code integer values in software_contracts.fault_codes"
            )
        if len(set(names)) != len(names):
            raise ValueError("Duplicate fault code names in software_contracts.fault_codes")
        return self


# --- Requirements Spec Models (`spec/requirements.yaml`) ---


class RequirementEntry(StrictModel):
    id: str
    stage: str
    description: str
    metric: str
    operator: Literal["<=", ">=", "==", "<", ">"]
    threshold: float
    unit: str


class NominalEvalScenario(StrictModel):
    id: str
    name: str
    description: str
    verifies: list[str] = Field(min_length=1)


class FaultEvalScenario(StrictModel):
    id: str
    name: str
    expected_fault_code: str
    max_response_ms: float = Field(gt=0)
    description: str


class EvalScenarios(StrictModel):
    nominal: list[NominalEvalScenario] = Field(min_length=3)
    fault_injection: list[FaultEvalScenario] = Field(min_length=3)


class RequirementsDocument(StrictModel):
    apiVersion: Literal["cpf.requirements/v0.1"]
    kind: Literal["RequirementsSpec"]
    product_id: str
    icd_ref: str
    requirements: list[RequirementEntry] = Field(min_length=1)
    eval_scenarios: EvalScenarios
