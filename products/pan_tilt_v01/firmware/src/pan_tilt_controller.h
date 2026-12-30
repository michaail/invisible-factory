/* HAL-Isolated Portable Control & Safety Core for pan_tilt_v01
 * Zero MCU/ESP-IDF register headers permitted in firmware/src/ (hal_isolation: mandatory).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "icd_limits.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CTRL_MODE_DISABLED = 0,
    CTRL_MODE_POSITION_DEG = 1,
    CTRL_MODE_VELOCITY_DEG_S = 2,
    CTRL_MODE_TORQUE_NM = 3,
    CTRL_MODE_HOMING = 4,
} ctrl_mode_t;

typedef struct {
    float dt_s;
    float pan_pos_deg;
    float pan_vel_deg_s;
    float tilt_pos_deg;
    float tilt_vel_deg_s;
    float pan_current_a;
    float tilt_current_a;
    float bus_voltage_v;
    float pcb_temp_c;
    uint32_t enc_spi_crc_errors;
    bool estop_ok;             /* true = normal run; false = ESTOP asserted (LOW) */
    bool heartbeat_valid;      /* true on tick when CAN heartbeat received */
    bool clear_latched_faults;
    uint32_t mode;             /* ctrl_mode_t */
    float pan_target_deg;
    float tilt_target_deg;
} pan_tilt_inputs_t;

typedef struct {
    float pan_torque_nm;
    float tilt_torque_nm;
    int32_t active_fault;      /* icd_fault_code_t */
    bool safety_enabled;
    bool soft_limit_clamped;
} pan_tilt_outputs_t;

typedef struct {
    float pan_integral;
    float tilt_integral;
    float ms_since_heartbeat;
    float brownout_ms;
    float jam_ms;
    float enc_frozen_ms;
    float prev_pan_pos_deg;
    float prev_tilt_pos_deg;
    float prev_pan_torque_nm;
    float prev_tilt_torque_nm;
    int32_t latched_fault;
    bool initialized;
} pan_tilt_controller_t;

void pan_tilt_init(pan_tilt_controller_t *ctrl);
void pan_tilt_step(
    pan_tilt_controller_t *ctrl,
    const pan_tilt_inputs_t *in,
    pan_tilt_outputs_t *out
);

#ifdef __cplusplus
}
#endif
