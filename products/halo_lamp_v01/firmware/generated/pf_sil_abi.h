/* AUTO-GENERATED FROM spec/icd.yaml — DO NOT EDIT MANUALLY.
 * Unified Vectorized Host-HAL SiL C-ABI (`pf_sil_v1`, `P4-D05`).
 * Product: halo_lamp_v01 v0.1.0
 * Domain Profile: smart-lighting
 * Source ICD SHA-256: d2c383fbfb08b5c52fe27c4561e3d551b6c9372905fd3ae2cdd944e9d49fa022
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PF_STATE_DIM (0U)
#define PF_ACTUATOR_DIM (0U)
#define PF_PIXEL_BUF_BYTES (88U)

#define PF_STATE_ARR_LEN (1U)
#define PF_ACTUATOR_ARR_LEN (1U)
#define PF_PIXEL_ARR_LEN (88U)

typedef struct {
    float dt_s;
    uint32_t mode;
    float state_pos[PF_STATE_ARR_LEN];
    float state_vel[PF_STATE_ARR_LEN];
    float targets[PF_ACTUATOR_ARR_LEN];
    float channel_currents_a[PF_ACTUATOR_ARR_LEN];
    float bus_voltage_v;
    float pcb_temp_c;
    uint32_t comm_crc_errors;
    uint32_t digital_inputs_mask; /* Bit 0: ESTOP_OK, Bits 1..N: limit/interlock inputs */
    bool heartbeat_valid;
    bool clear_latched_faults;
} pf_sil_in_t;

typedef struct {
    float efforts[PF_ACTUATOR_ARR_LEN];
    uint8_t pixel_rgbw[PF_PIXEL_ARR_LEN];
    float estimated_power_w;
    int32_t active_fault;
    bool safety_enabled;
    bool limit_clamped;
} pf_sil_out_t;

void pf_sil_init(void);
void pf_sil_step(const pf_sil_in_t *in, pf_sil_out_t *out);

#ifdef __cplusplus
}
#endif
