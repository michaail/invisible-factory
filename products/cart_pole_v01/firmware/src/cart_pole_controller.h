/* HAL-isolated 1000 Hz LQR balancing controller for `cart_pole_v01`.
 * Strictly free of MCU/ESP-IDF headers (`R-06` HAL isolation invariant).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "icd_limits.h"

typedef enum {
    CART_CTRL_MODE_DISABLED = 0,
    CART_CTRL_MODE_LQR_BALANCE = 1,
    CART_CTRL_MODE_HOME = 2,
    CART_CTRL_MODE_FAULT_SAFE = 3,
} cart_ctrl_mode_t;

typedef struct {
    float dt_s;
    float cart_pos_mm;
    float cart_vel_mm_s;
    float pend_pos_deg;
    float pend_vel_deg_s;
    float cart_current_a;
    float bus_voltage_v;
    float pcb_temp_c;
    uint32_t enc_spi_crc_errors;
    bool limit_left_ok;
    bool limit_right_ok;
    bool estop_ok;
    bool heartbeat_valid;
    bool clear_latched_faults;
    uint32_t mode;
    float cart_target_mm;
} cart_pole_inputs_t;

typedef struct {
    float cart_force_n;
    int32_t active_fault;
    bool safety_enabled;
    bool soft_limit_clamped;
} cart_pole_outputs_t;

typedef struct {
    icd_fault_code_t latched_fault;
    float brownout_timer_ms;
    float overcurrent_timer_ms;
    float heartbeat_lost_ms;
    float cart_err_int_m_s;
} cart_pole_state_t;

void cart_pole_controller_init(cart_pole_state_t *st);
void cart_pole_controller_step(
    cart_pole_state_t *st,
    const cart_pole_inputs_t *in,
    cart_pole_outputs_t *out
);

