"""Product workspace scaffolder (`factory init <product_id>`).

Creates a complete, Stage-1-valid self-contained `products/<product_id>/` workspace
with canonical SI units, `spec/icd.yaml`, `spec/requirements.yaml`, `spec/iterations.yaml`,
`spec/contracts/telemetry.proto`, and directory structure for MCAD, ECAD, firmware, and evals.
"""

from __future__ import annotations

from datetime import UTC, datetime
from pathlib import Path
from typing import Literal

from factory.icd.compiler import compile_stage1

TopologyKind = Literal["revolute_2dof", "cart_pole", "prismatic_1dof"]


def _starter_icd_yaml(product_id: str, topology: TopologyKind) -> str:
    if topology == "prismatic_1dof":
        joints_block = """  degrees_of_freedom: 1
  cycle_time_s: 3.0
  joints:
    - id: slider
      cad_frame: "JNT_slider_x"
      type: prismatic
      actuated: true
      parent_link: base
      child_link: carriage
      origin_mm: [0.0, 0.0, 40.0]
      axis: [1.0, 0.0, 0.0]
      gear_ratio: 1.0
      drivetrain_efficiency: 0.90
      motor_continuous_torque_nm: 0.25
      motor_peak_torque_nm: 0.50
      joint_continuous_force_n: 12.0
      joint_peak_force_n: 20.0
      max_velocity_mm_s: 400.0
      max_accel_mm_s2: 1200.0
      encoder_resolution_bits: 14
  motion_limits:
    slider:
      min_mm: -130.0
      max_mm: 130.0
      soft_margin_mm: 10.0
  target_workspace:
    joint_sweeps:
      slider: [-110.0, 110.0]
    sample_grid_points: 25
    allow_self_collision: false"""
        drivers_block = """  actuator_drivers:
    - id: drv_slider
      joint_id: slider
      ic_part: "DRV8316"
      supply_rail: VBUS_24V
      rated_operating_max_v: 35.0
      rated_abs_max_v: 40.0
      rated_peak_current_a: 8.0
      rated_rms_current_a: 5.0
      configured_current_limit_a: 2.5
      pwm_frequency_hz: 25000
      control_mode: "3phase_foc_mcpwm" """
        sse_block = """  max_steady_state_error:
    value: 0.5
    unit: mm"""
    else:
        joints_block = """  degrees_of_freedom: 2
  cycle_time_s: 4.0
  joints:
    - id: axis1
      cad_frame: "JNT_axis1_z"
      type: revolute
      actuated: true
      parent_link: base
      child_link: link1
      origin_mm: [0.0, 0.0, 60.0]
      axis: [0.0, 0.0, 1.0]
      gear_ratio: 5.0
      drivetrain_efficiency: 0.85
      motor_continuous_torque_nm: 0.18
      motor_peak_torque_nm: 0.36
      joint_continuous_torque_nm: 0.765
      joint_peak_torque_nm: 1.53
      max_velocity_deg_s: 120.0
      max_accel_deg_s2: 240.0
      encoder_resolution_bits: 14
    - id: axis2
      cad_frame: "JNT_axis2_y"
      type: revolute
      actuated: true
      parent_link: link1
      child_link: link2
      origin_mm: [0.0, 0.0, 110.0]
      axis: [0.0, 1.0, 0.0]
      gear_ratio: 5.0
      drivetrain_efficiency: 0.85
      motor_continuous_torque_nm: 0.18
      motor_peak_torque_nm: 0.36
      joint_continuous_torque_nm: 0.765
      joint_peak_torque_nm: 1.53
      max_velocity_deg_s: 120.0
      max_accel_deg_s2: 240.0
      encoder_resolution_bits: 14
  motion_limits:
    axis1:
      min_deg: -160.0
      max_deg: 160.0
      soft_margin_deg: 5.0
    axis2:
      min_deg: -50.0
      max_deg: 90.0
      soft_margin_deg: 5.0
  target_workspace:
    joint_sweeps:
      axis1: [-150.0, 150.0]
      axis2: [-45.0, 85.0]
    sample_grid_points: 121
    allow_self_collision: false"""
        drivers_block = """  actuator_drivers:
    - id: drv_axis1
      joint_id: axis1
      ic_part: "DRV8316"
      supply_rail: VBUS_24V
      rated_operating_max_v: 35.0
      rated_abs_max_v: 40.0
      rated_peak_current_a: 8.0
      rated_rms_current_a: 5.0
      configured_current_limit_a: 2.5
      pwm_frequency_hz: 25000
      control_mode: "3phase_foc_mcpwm" """
        sse_block = """  max_steady_state_error:
    value: 0.5
    unit: deg"""

    return f"""apiVersion: cpf.icd/v0.1
kind: InterfaceControlDocument

canonical_units:
  length: mm
  mass: kg
  angle: deg
  torque: Nm
  force: N
  voltage: V
  current: A
  frequency: Hz

product_metadata:
  id: {product_id}
  name: "{product_id.replace('_', ' ').title()} Cyber-Physical Mechanism"
  version: "0.1.0"
  target_environment: "indoor_lab_and_desktop_0_to_40C"
  safety_class: "class_1_low_voltage_pinch_limited"
  mcad_ownership_mode: "build123d_master"

mechanical_interfaces:
  envelope_mm:
    x: 320.0
    y: 160.0
    z: 220.0
  mass_budget_kg: 1.50
  mounting_patterns:
    - id: base_mount
      standard: "4x_M4_square"
      bolt_circle_or_pitch_mm: 90.0
      hole_diameter_mm: 4.5
      hole_count: 4
      surface_frame: "base_bottom"
  keep_out_zones:
    - id: pcb_rf_antenna_keepout
      description: "RF keep-out for ESP32-S3 PCB antenna"
      center_mm: [35.0, 0.0, 18.0]
      size_mm: [20.0, 18.0, 15.0]
      restricted_domains: ["mcad_metal", "ecad_copper"]
  link_parameters:
    pcb_outline_mm:
      x: 70.0
      y: 70.0
      z: 1.6
    joint_frame_prefix: "JNT_"
    collision_hull_prefix: "COL_"

kinematic_chain:
{joints_block}
  payload_profile:
    nominal_mass_kg: 0.30
    overload_factor: 1.20
    overload_mass_kg: 0.36
    com_offset_mm: [0.0, 0.0, 40.0]
    bounding_box_mm: [50.0, 50.0, 40.0]

electrical_architecture:
  power_budget_w: 60.0
  derating_policy:
    min_voltage_margin_pct: 30.0
    min_current_margin_pct: 25.0
    min_power_margin_pct: 25.0
  power_rails:
    - id: VBUS_24V
      nominal_v: 24.0
      min_v: 21.6
      max_v: 26.4
      transient_clamp_max_v: 28.0
      max_current_a: 3.0
      protection: "SMBJ24A TVS + 4A fuse + reverse polarity FET"
    - id: VLOGIC_3V3
      nominal_v: 3.3
      min_v: 3.15
      max_v: 3.45
      transient_clamp_max_v: 3.6
      max_current_a: 0.8
      protection: "LDO + UVLO"
  buses:
    - id: SPI_SENSORS
      protocol: spi
      mcu_peripheral: SPI2
      frequency_hz: 4000000
      rail: VLOGIC_3V3
      devices:
        - id: enc_primary
          part: "AS5048A"
          chip_select_signal: ENC1_CS_N
    - id: I2C_SYS
      protocol: i2c
      mcu_peripheral: I2C0
      frequency_hz: 400000
      rail: VLOGIC_3V3
      devices:
        - id: bus_power_monitor
          part: "INA226"
          address: "0x40"
    - id: CAN0
      protocol: can_2_0b
      mcu_peripheral: TWAI0
      frequency_hz: 500000
      rail: VLOGIC_3V3
      transceiver: "SN65HVD230"
      devices:
        - id: host_controller
          address: "0x100"
          role: command_master
{drivers_block}
  pin_assignments:
    mcu: "ESP32-S3-WROOM-1"
    reserved_system_pins: [0, 3, 26, 27, 28, 29, 30, 31, 32, 45, 46]
    pins:
      - {{signal: SPI_SCK, gpio: 36, direction: out, net_name: NET_SPI_SCK, subsystem: SPI_SENSORS}}
      - signal: SPI_MOSI
        gpio: 35
        direction: out
        net_name: NET_SPI_MOSI
        subsystem: SPI_SENSORS
      - signal: SPI_MISO
        gpio: 37
        direction: in
        net_name: NET_SPI_MISO
        subsystem: SPI_SENSORS
      - signal: ENC1_CS_N
        gpio: 38
        direction: out
        net_name: NET_ENC1_CS_N
        subsystem: SPI_SENSORS
      - {{signal: I2C_SDA, gpio: 15, direction: bidir, net_name: NET_I2C_SDA, subsystem: I2C_SYS}}
      - {{signal: I2C_SCL, gpio: 16, direction: out, net_name: NET_I2C_SCL, subsystem: I2C_SYS}}
      - {{signal: CAN_TX, gpio: 17, direction: out, net_name: NET_CAN_TX, subsystem: CAN0}}
      - {{signal: CAN_RX, gpio: 18, direction: in, net_name: NET_CAN_RX, subsystem: CAN0}}
      - {{signal: DRV1_EN, gpio: 4, direction: out, net_name: NET_DRV1_EN, subsystem: actuator}}
      - {{signal: ESTOP_IN_N, gpio: 21, direction: in, net_name: NET_ESTOP_IN_N, subsystem: safety}}
      - signal: VBUS_SENSE_ADC
        gpio: 2
        direction: analog_in
        net_name: NET_VBUS_SENSE
        subsystem: power
  safety_interlocks:
    - id: INTERLOCK_ESTOP
      trigger: "ESTOP_IN_N asserted low"
      action: "Disable actuator drivers immediately"
      max_response_ms: 5.0
    - id: INTERLOCK_BROWNOUT
      trigger: "VBUS_24V < 21.6 V for > 5 ms"
      action: "Safe disable and latch FAULT_BUS_BROWNOUT"
      max_response_ms: 15.0

software_contracts:
  telemetry_schema_ref: "spec/contracts/telemetry.proto#{product_id}.v1.TelemetryFrame"
  command_schema_ref: "spec/contracts/telemetry.proto#{product_id}.v1.CommandFrame"
  control_loop_hz: 1000.0
  telemetry_publish_hz: 50.0
  can_heartbeat_timeout_ms: 250.0
  fault_codes:
    - {{code: 0, name: FAULT_NONE, severity: info, latching: false}}
    - {{code: 1, name: FAULT_ACTUATOR_OVERCURRENT, severity: critical, latching: true}}
    - {{code: 2, name: FAULT_ENCODER_DROPOUT, severity: critical, latching: true}}
    - {{code: 3, name: FAULT_BUS_BROWNOUT, severity: error, latching: true}}
    - {{code: 4, name: FAULT_CAN_HEARTBEAT_TIMEOUT, severity: error, latching: true}}
    - {{code: 7, name: FAULT_HARDWARE_ESTOP, severity: critical, latching: true}}

verification_targets:
  max_torque_utilization_pct: 70.0
  min_fea_safety_factor: 2.0
  max_settling_time_ms: 800.0
  max_overshoot_pct: 8.0
{sse_block}
"""


def _starter_requirements_yaml(product_id: str) -> str:
    return f"""apiVersion: cpf.requirements/v0.1
kind: RequirementsSpec
product_id: {product_id}
icd_ref: spec/icd.yaml

requirements:
  - id: REQ-MECH-01
    stage: 2_mcad_sync_and_geometry_check
    description: "Dry mass within ICD mass budget"
    metric: total_dry_mass_kg
    operator: "<="
    threshold: 1.50
    unit: kg
  - id: REQ-SIM-01
    stage: 3_kinematics_dynamics_and_fea
    description: "Peak actuator utilization <= 70%"
    metric: max_torque_utilization_pct
    operator: "<="
    threshold: 70.0
    unit: "%"
  - id: REQ-FEA-01
    stage: 3_kinematics_dynamics_and_fea
    description: "Structural safety factor >= 2.0"
    metric: min_fea_safety_factor
    operator: ">="
    threshold: 2.0
    unit: ratio

eval_scenarios:
  nominal:
    - id: EVAL-NOM-01
      name: "Nominal Step Response"
      description: "Primary setpoint step and settle within KPI targets."
      verifies: [REQ-SIM-01]
    - id: EVAL-NOM-02
      name: "Continuous Tracking Trajectory"
      description: "Smooth trajectory tracking within effort utilization budget."
      verifies: [REQ-SIM-01]
    - id: EVAL-NOM-03
      name: "Boundary Soft-Stop Clamping"
      description: "Command beyond soft limits clamps safely without collision."
      verifies: [REQ-MECH-01]
  fault_injection:
    - id: EVAL-FLT-01
      name: "Actuator Overcurrent Stall"
      expected_fault_code: FAULT_ACTUATOR_OVERCURRENT
      max_response_ms: 20.0
      description: "Trip safely on overcurrent stall."
    - id: EVAL-FLT-02
      name: "Encoder SPI Dropout"
      expected_fault_code: FAULT_ENCODER_DROPOUT
      max_response_ms: 10.0
      description: "Trip safely on 3 consecutive encoder CRC errors."
    - id: EVAL-FLT-03
      name: "24 V Rail Brownout"
      expected_fault_code: FAULT_BUS_BROWNOUT
      max_response_ms: 15.0
      description: "Trip safely when VBUS_24V drops below 21.6 V."
"""


def _starter_proto(product_id: str) -> str:
    return f"""syntax = "proto3";

package {product_id}.v1;

enum ControlMode {{
  CONTROL_MODE_DISABLED = 0;
  CONTROL_MODE_ACTIVE = 1;
}}

enum FaultCode {{
  FAULT_NONE = 0;
  FAULT_ACTUATOR_OVERCURRENT = 1;
  FAULT_ENCODER_DROPOUT = 2;
  FAULT_BUS_BROWNOUT = 3;
  FAULT_CAN_HEARTBEAT_TIMEOUT = 4;
  FAULT_HARDWARE_ESTOP = 7;
}}

message JointTelemetry {{
  float position = 1;
  float velocity = 2;
  float effort = 3;
  float phase_current_a = 4;
  uint32 encoder_raw_counts = 5;
}}

message TelemetryFrame {{
  uint64 timestamp_us = 1;
  uint32 sequence_id = 2;
  ControlMode mode = 3;
  JointTelemetry primary = 4;
  JointTelemetry secondary = 5;
  float bus_voltage_v = 6;
  float bus_current_a = 7;
  float pcb_temp_c = 8;
  FaultCode active_fault = 9;
  bool safety_enabled = 10;
}}

message CommandFrame {{
  uint64 timestamp_us = 1;
  uint32 sequence_id = 2;
  ControlMode mode = 3;
  float primary_target = 4;
  float secondary_target = 5;
  float max_effort_limit = 6;
  bool clear_latched_faults = 7;
  bool heartbeat_ack = 8;
}}
"""


def scaffold_product(
    repo_root: Path,
    product_id: str,
    topology: TopologyKind = "revolute_2dof",
) -> Path:
    """Create a Stage-1-valid `products/<product_id>/` workspace and compile Stage 1."""
    if not product_id.replace("_", "").isalnum() or not product_id[0].isalpha():
        raise ValueError("product_id must be snake_case alphanumeric starting with a letter")

    product_root = repo_root / "products" / product_id
    if product_root.exists():
        raise FileExistsError(f"Product workspace already exists: {product_root}")

    for rel in (
        "spec/contracts",
        "spec/schemas",
        f"mcad/{product_id}",
        "ecad/kicad",
        "ecad/harnesses",
        "firmware/src",
        "firmware/generated",
        "firmware/hal/host_mock",
        "firmware/hal/esp32s3",
        "evals/sil",
        "artifacts/mcad",
        "artifacts/sim",
        "artifacts/fea",
        "artifacts/ecad",
        "artifacts/firmware",
        "artifacts/params",
        "artifacts/cloud",
    ):
        (product_root / rel).mkdir(parents=True, exist_ok=True)

    (product_root / "spec/icd.yaml").write_text(
        _starter_icd_yaml(product_id, topology), encoding="utf-8"
    )
    (product_root / "spec/requirements.yaml").write_text(
        _starter_requirements_yaml(product_id), encoding="utf-8"
    )
    (product_root / "spec/contracts/telemetry.proto").write_text(
        _starter_proto(product_id), encoding="utf-8"
    )

    result, issues = compile_stage1(repo_root=product_root, check_diff=False, require_proto=False)
    if issues or result is None:
        raise RuntimeError(f"Scaffolded product failed Stage 1: {issues}")

    now_iso = datetime.now(UTC).isoformat().replace("+00:00", "Z")
    (product_root / "spec/iterations.yaml").write_text(
        f"""apiVersion: cpf.iterations/v0.3
kind: ProductIterationLedger
product_id: {product_id}
iterations:
  - iteration_id: ITER-0001
    timestamp_utc: "{now_iso}"
    author: "factory-init"
    human_input_note: "Initial product scaffold ({topology}) via `factory init`"
    base_icd_sha256: "{result.icd_sha256}"
    new_icd_sha256: "{result.icd_sha256}"
    changed_sections: []
    triggered_hitl_gates: []
    human_approvals: []
    metrics_before: {{}}
    metrics_after: {{}}
    all_stages_passed: false
""",
        encoding="utf-8",
    )
    return product_root
