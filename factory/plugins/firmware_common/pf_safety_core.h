/* Header-only portable C11 Safety Interlock State Machine (`P4-D05`).
 * Zero MCU/ESP-IDF dependencies (`hal_isolation: mandatory`).
 * Reusable across motion controllers, smart-lighting pixel engines, and aero mixers.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float vbus_min_v;
    float max_temp_c;
    float max_current_a;
    float heartbeat_timeout_ms;
    float brownout_debounce_ms;
    float overcurrent_debounce_ms;
    int32_t fault_none;
    int32_t fault_estop;
    int32_t fault_overcurrent;
    int32_t fault_brownout;
    int32_t fault_thermal;
    int32_t fault_comm_timeout;
} pf_safety_config_t;

typedef struct {
    int32_t latched_fault;
    float brownout_ms;
    float overcurrent_ms;
    float heartbeat_lost_ms;
} pf_safety_state_t;

static inline void pf_safety_init(pf_safety_state_t *st, int32_t fault_none) {
    st->latched_fault = fault_none;
    st->brownout_ms = 0.0f;
    st->overcurrent_ms = 0.0f;
    st->heartbeat_lost_ms = 0.0f;
}

static inline int32_t pf_safety_evaluate(
    pf_safety_state_t *st,
    const pf_safety_config_t *cfg,
    float dt_ms,
    bool estop_ok,
    float bus_voltage_v,
    float current_a,
    float temp_c,
    bool heartbeat_valid,
    bool clear_latched
) {
    if (clear_latched && estop_ok && bus_voltage_v >= cfg->vbus_min_v &&
        temp_c <= cfg->max_temp_c && current_a <= cfg->max_current_a) {
        pf_safety_init(st, cfg->fault_none);
    }

    if (!estop_ok) {
        st->latched_fault = cfg->fault_estop;
    }

    if (bus_voltage_v < cfg->vbus_min_v) {
        st->brownout_ms += dt_ms;
        if (st->brownout_ms >= cfg->brownout_debounce_ms) {
            st->latched_fault = cfg->fault_brownout;
        }
    } else {
        st->brownout_ms = 0.0f;
    }

    if (current_a > cfg->max_current_a) {
        st->overcurrent_ms += dt_ms;
        if (st->overcurrent_ms >= cfg->overcurrent_debounce_ms) {
            st->latched_fault = cfg->fault_overcurrent;
        }
    } else {
        st->overcurrent_ms = 0.0f;
    }

    if (temp_c > cfg->max_temp_c) {
        st->latched_fault = cfg->fault_thermal;
    }

    if (!heartbeat_valid) {
        st->heartbeat_lost_ms += dt_ms;
    } else {
        st->heartbeat_lost_ms = 0.0f;
    }

    if (st->latched_fault != cfg->fault_none) {
        return st->latched_fault;
    }
    if (cfg->heartbeat_timeout_ms > 0.0f && st->heartbeat_lost_ms > cfg->heartbeat_timeout_ms) {
        return cfg->fault_comm_timeout;
    }
    return cfg->fault_none;
}
