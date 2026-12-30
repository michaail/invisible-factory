"""Generalized Pydantic v2 schema models for multi-product spec/icd.yaml & spec/iterations.yaml.

Strictly enforces context/foundation/factory-spec.yaml invariants:
- All 6 required ICD sections (`icd_contract.required_sections`)
- Canonical SI units (`mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`)
- Supports revolute, prismatic, actuated, and passive/underactuated kinematic chains.
"""

from __future__ import annotations

from typing import Any, Literal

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
        "build123d_master", "fusion_master", "hybrid_skeleton", "brownfield_assisted"
    ] = "build123d_master"
    ecad_ownership_mode: Literal["generated", "human_authored"] = "generated"
    domain_profile: str = Field(default="mechatronics-motion")
    topology: str = Field(default="generic_mechanism")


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


class LinkParameters(BaseModel):
    """Product-specific canonical-mm link dimensions (extensible across product topologies)."""

    model_config = ConfigDict(extra="allow")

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
    actuated: bool = True
    gear_ratio: float = Field(default=1.0, gt=0)
    drivetrain_efficiency: float = Field(default=0.85, gt=0, le=1.0)
    # Revolute ratings (Nm, deg/s) or Prismatic ratings (N, mm/s)
    motor_continuous_torque_nm: float = Field(default=0.0, ge=0)
    motor_peak_torque_nm: float = Field(default=0.0, ge=0)
    joint_continuous_torque_nm: float = Field(default=0.0, ge=0)
    joint_peak_torque_nm: float = Field(default=0.0, ge=0)
    joint_continuous_force_n: float = Field(default=0.0, ge=0)
    joint_peak_force_n: float = Field(default=0.0, ge=0)
    max_velocity_deg_s: float = Field(default=0.0, ge=0)
    max_accel_deg_s2: float = Field(default=0.0, ge=0)
    max_velocity_mm_s: float = Field(default=0.0, ge=0)
    max_accel_mm_s2: float = Field(default=0.0, ge=0)
    encoder_resolution_bits: int = Field(default=14, ge=8, le=24)
    estimated_damping_nm_s_rad: float = Field(default=0.01, ge=0)
    estimated_friction_nm: float = Field(default=0.01, ge=0)
    estimated_damping_n_s_m: float = Field(default=0.0, ge=0)
    estimated_friction_n: float = Field(default=0.0, ge=0)

    @model_validator(mode="after")
    def _check_effort_ratings(self) -> JointSpec:
        if self.actuated:
            if self.type == "revolute" and self.joint_peak_torque_nm <= 0:
                raise ValueError(
                    f"Actuated revolute joint '{self.id}' requires joint_peak_torque_nm > 0"
                )
            if self.type == "prismatic" and self.joint_peak_force_n <= 0:
                raise ValueError(
                    f"Actuated prismatic joint '{self.id}' requires joint_peak_force_n > 0"
                )
        return self


class JointMotionLimit(StrictModel):
    min_deg: float | None = None
    max_deg: float | None = None
    soft_margin_deg: float = Field(default=0.0, ge=0)
    min_mm: float | None = None
    max_mm: float | None = None
    soft_margin_mm: float = Field(default=0.0, ge=0)

    @model_validator(mode="after")
    def _check_bounds(self) -> JointMotionLimit:
        has_deg = self.min_deg is not None and self.max_deg is not None
        has_mm = self.min_mm is not None and self.max_mm is not None
        if not has_deg and not has_mm:
            raise ValueError(
                "JointMotionLimit must define either (min_deg, max_deg) or (min_mm, max_mm)"
            )
        if has_deg:
            assert self.min_deg is not None and self.max_deg is not None
            if self.min_deg >= self.max_deg:
                raise ValueError(f"min_deg ({self.min_deg}) must be < max_deg ({self.max_deg})")
            if (self.max_deg - self.min_deg) <= 2.0 * self.soft_margin_deg:
                raise ValueError("soft_margin_deg leaves no usable motion range")
        if has_mm:
            assert self.min_mm is not None and self.max_mm is not None
            if self.min_mm >= self.max_mm:
                raise ValueError(f"min_mm ({self.min_mm}) must be < max_mm ({self.max_mm})")
            if (self.max_mm - self.min_mm) <= 2.0 * self.soft_margin_mm:
                raise ValueError("soft_margin_mm leaves no usable stroke range")
        return self


class TargetWorkspace(BaseModel):
    """Generic workspace specification supporting arbitrary N-DOF joint sweeps."""

    model_config = ConfigDict(extra="allow")

    joint_sweeps: dict[str, tuple[float, float]] = Field(default_factory=dict)
    pan_sweep_deg: tuple[float, float] | None = None
    tilt_sweep_deg: tuple[float, float] | None = None
    sample_grid_points: int = Field(ge=1)
    allow_self_collision: bool = False

    def resolved_sweeps(self) -> dict[str, tuple[float, float]]:
        if self.joint_sweeps:
            return dict(self.joint_sweeps)
        sweeps: dict[str, tuple[float, float]] = {}
        if self.pan_sweep_deg is not None:
            sweeps["pan"] = self.pan_sweep_deg
        if self.tilt_sweep_deg is not None:
            sweeps["tilt"] = self.tilt_sweep_deg
        return sweeps


class PayloadProfile(StrictModel):
    nominal_mass_kg: float = Field(ge=0)
    overload_factor: float = Field(ge=1.0)
    overload_mass_kg: float = Field(ge=0)
    com_offset_mm: tuple[float, float, float]
    bounding_box_mm: tuple[float, float, float]
    attached_link: str | None = None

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
    degrees_of_freedom: int = Field(default=0, ge=0)
    cycle_time_s: float = Field(gt=0)
    joints: list[JointSpec] = Field(default_factory=list)
    motion_limits: dict[str, JointMotionLimit] = Field(default_factory=dict)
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
        for j in self.joints:
            if j.id not in self.motion_limits:
                raise ValueError(f"Missing motion_limits entry for joint '{j.id}'")
            lim = self.motion_limits[j.id]
            if j.type == "revolute" and (lim.min_deg is None or lim.max_deg is None):
                raise ValueError(f"Revolute joint '{j.id}' requires min_deg/max_deg limits")
            if j.type == "prismatic" and (lim.min_mm is None or lim.max_mm is None):
                raise ValueError(f"Prismatic joint '{j.id}' requires min_mm/max_mm limits")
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
    actuator_drivers: list[ActuatorDriver] = Field(default_factory=list)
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
    extensions: dict[str, dict[str, Any]] = Field(default_factory=dict)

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
    nominal: list[NominalEvalScenario] = Field(min_length=1)
    fault_injection: list[FaultEvalScenario] = Field(min_length=1)


class RequirementsDocument(StrictModel):
    apiVersion: Literal["cpf.requirements/v0.1"]
    kind: Literal["RequirementsSpec"]
    product_id: str
    icd_ref: str
    requirements: list[RequirementEntry] = Field(min_length=1)
    eval_scenarios: EvalScenarios


# --- Spec & Human-Input Iteration Ledger (`spec/iterations.yaml`, P3-D03) ---


class IterationRecord(StrictModel):
    iteration_id: str
    timestamp_utc: str
    author: str
    human_input_note: str
    base_icd_sha256: str
    new_icd_sha256: str
    changed_sections: list[str] = Field(default_factory=list)
    triggered_hitl_gates: list[str] = Field(default_factory=list)
    human_approvals: list[str] = Field(default_factory=list)
    metrics_before: dict[str, Any] = Field(default_factory=dict)
    metrics_after: dict[str, Any] = Field(default_factory=dict)
    all_stages_passed: bool = False


class IterationLedger(StrictModel):
    apiVersion: Literal["cpf.iterations/v0.3"] = "cpf.iterations/v0.3"
    kind: Literal["ProductIterationLedger"] = "ProductIterationLedger"
    product_id: str
    iterations: list[IterationRecord] = Field(default_factory=list)
