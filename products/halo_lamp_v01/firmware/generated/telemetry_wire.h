/* AUTO-GENERATED FROM spec/icd.yaml & spec/contracts/telemetry.proto — DO NOT EDIT.
 * Zero-heap proto3 binary wire codec (nanopb-compatible wire format) for embedded & host SiL.
 * Product: halo_lamp_v01 v0.1.0
 * Source ICD SHA-256: d2c383fbfb08b5c52fe27c4561e3d551b6c9372905fd3ae2cdd944e9d49fa022
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WIRE_CHANNEL_COUNT (0U)
#define WIRE_CHANNEL_ARRAY_LEN (1U)

typedef struct {
    float position;
    float velocity;
    float effort;
    float phase_current_a;
    uint32_t encoder_raw_counts;
} wire_channel_state_t;

typedef struct {
    uint64_t timestamp_us;
    uint32_t sequence_id;
    uint32_t mode;
    wire_channel_state_t channels[WIRE_CHANNEL_ARRAY_LEN];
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
    float targets[WIRE_CHANNEL_ARRAY_LEN];
    float max_effort_limit;
    bool clear_latched_faults;
    bool heartbeat_ack;
} wire_command_frame_t;

/* Encodes product TelemetryFrame to proto3 bytes; returns encoded length or 0 on overflow. */
size_t telemetry_wire_encode_frame(
    const wire_telemetry_frame_t *frame,
    uint8_t *out_buf,
    size_t out_cap
);

/* Decodes proto3 bytes into product CommandFrame; returns true on valid wire syntax. */
bool telemetry_wire_decode_command(
    const uint8_t *in_buf,
    size_t in_len,
    wire_command_frame_t *out_cmd
);

#ifdef __cplusplus
}
#endif
