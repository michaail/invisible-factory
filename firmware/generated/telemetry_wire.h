/* AUTO-GENERATED FROM spec/icd.yaml & spec/contracts/telemetry.proto — DO NOT EDIT.
 * Zero-heap proto3 binary wire codec (nanopb-compatible wire format) for ESP32-S3 & host SiL.
 * Source ICD SHA-256: 47884ae46a9bd08d5f5669e1cb4120c389fa260df6942269092d94b7a9e30644
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float position_deg;
    float velocity_deg_s;
    float torque_nm;
    float phase_current_a;
    uint32_t encoder_raw_counts;
} wire_joint_state_t;

typedef struct {
    uint64_t timestamp_us;
    uint32_t sequence_id;
    uint32_t mode;
    wire_joint_state_t pan;
    wire_joint_state_t tilt;
    float bus_voltage_v;
    float bus_current_a;
    float pcb_temp_c;
    uint32_t active_fault;
    bool safety_enabled;
} wire_telemetry_frame_t;

typedef struct {
    uint64_t timestamp_us;
    uint32_t sequence_id;
    uint32_t mode;
    float pan_target;
    float tilt_target;
    float max_torque_limit_nm;
    bool clear_latched_faults;
    bool heartbeat_ack;
} wire_command_frame_t;

/* Encodes pan_tilt.v1.TelemetryFrame to proto3 bytes; returns encoded length or 0 on overflow. */
size_t telemetry_wire_encode_frame(
    const wire_telemetry_frame_t *frame,
    uint8_t *out_buf,
    size_t out_cap
);

/* Decodes proto3 bytes into pan_tilt.v1.CommandFrame; returns true on valid wire syntax. */
bool telemetry_wire_decode_command(
    const uint8_t *in_buf,
    size_t in_len,
    wire_command_frame_t *out_cmd
);

#ifdef __cplusplus
}
#endif
