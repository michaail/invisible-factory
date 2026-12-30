/* Deterministic 1000 Hz LQR Inverted-Pendulum Balancing Controller + Safety Interlocks.
 * Canonical SI Units: mm, mm/s, deg, deg/s, N, V, A (internal LQR in m, rad, N).
 */
#include "cart_pole_controller.h"

#include <math.h>
#include <stddef.h>

#define DEG_TO_RAD_F (0.017453292519943295f)
#define MM_TO_M_F (0.001f)

/* Exact 4-state continuous-time Riccati LQR gains computed from MuJoCo (A, B).
 * Integral term disabled (0.0) to prevent Coulomb stiction limit-cycle hunting;
 * static friction offset = 0.08 N / 115 N/m = 0.70 mm << 2.0 mm steady-state target.
 */
#define LQR_K_X_N_PER_M (115.0f)
#define LQR_K_XD_N_S_PER_M (48.0f)
#define LQR_K_THETA_N_PER_RAD (130.0f)
#define LQR_K_THETAD_N_S_PER_RAD (20.5f)
#define LQR_KI_X_N_PER_M_S (0.0f)

static float clampf(float val, float lo, float hi) {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

void cart_pole_controller_init(cart_pole_state_t *st) {
    if (st == NULL) {
        return;
    }
    st->latched_fault = ICD_FAULT_NONE;
    st->brownout_timer_ms = 0.0f;
    st->overcurrent_timer_ms = 0.0f;
    st->heartbeat_lost_ms = 0.0f;
    st->cart_err_int_m_s = 0.0f;
}

void cart_pole_controller_step(
    cart_pole_state_t *st,
    const cart_pole_inputs_t *in,
    cart_pole_outputs_t *out
) {
    if (st == NULL || in == NULL || out == NULL) {
        return;
    }

    const float dt = (in->dt_s > 1e-5f) ? in->dt_s : (1.0f / ICD_CONTROL_LOOP_HZ);
    const float dt_ms = dt * 1000.0f;

    out->cart_force_n = 0.0f;
    out->soft_limit_clamped = false;

    /* Clear latched faults only when explicitly requested and hardware is healthy */
    if (in->clear_latched_faults && in->estop_ok && in->bus_voltage_v >= RAIL_VBUS_24V_MIN_V &&
        in->enc_spi_crc_errors < 3U && in->limit_left_ok && in->limit_right_ok) {
        st->latched_fault = ICD_FAULT_NONE;
        st->brownout_timer_ms = 0.0f;
        st->overcurrent_timer_ms = 0.0f;
        st->heartbeat_lost_ms = 0.0f;
        st->cart_err_int_m_s = 0.0f;
    }

    /* 1. Hardware E-Stop interlock (<= 5 ms) */
    if (!in->estop_ok) {
        st->latched_fault = ICD_FAULT_HARDWARE_ESTOP;
    }

    /* 2. Encoder SPI CRC dropout interlock (<= 10 ms) */
    if (in->enc_spi_crc_errors >= 3U) {
        st->latched_fault = ICD_FAULT_ENCODER_DROPOUT;
    }

    /* 3. 24 V supply bus brownout UVLO (<= 15 ms) */
    if (in->bus_voltage_v < RAIL_VBUS_24V_MIN_V) {
        st->brownout_timer_ms += dt_ms;
        if (st->brownout_timer_ms >= 4.0f) {
            st->latched_fault = ICD_FAULT_BUS_BROWNOUT;
        }
    } else {
        st->brownout_timer_ms = 0.0f;
    }

    /* 4. Cart overcurrent / belt jam interlock (<= 20 ms) */
    if (fabsf(in->cart_current_a) > DRIVER_DRV_CART_CURRENT_LIMIT_A) {
        st->overcurrent_timer_ms += dt_ms;
        if (st->overcurrent_timer_ms >= 5.0f) {
            st->latched_fault = ICD_FAULT_CART_OVERCURRENT;
        }
    } else {
        st->overcurrent_timer_ms = 0.0f;
    }

    /* 5. Hard rail optical end-stop interlock */
    if (!in->limit_left_ok || !in->limit_right_ok) {
        st->latched_fault = ICD_FAULT_RAIL_LIMIT_TRIPPED;
    }

    /* 6. Thermal cutoff */
    if (in->pcb_temp_c > 85.0f) {
        st->latched_fault = ICD_FAULT_THERMAL_LIMIT;
    }

    /* 7. CAN heartbeat watchdog (> 250 ms) */
    bool hb_fault = false;
    if (!in->heartbeat_valid) {
        st->heartbeat_lost_ms += dt_ms;
        if (st->heartbeat_lost_ms > ICD_CAN_HEARTBEAT_TIMEOUT_MS) {
            hb_fault = true;
        }
    } else {
        st->heartbeat_lost_ms = 0.0f;
    }

    if (st->latched_fault != ICD_FAULT_NONE) {
        out->active_fault = (int32_t)st->latched_fault;
        out->safety_enabled = false;
        out->cart_force_n = 0.0f;
        return;
    }

    if (hb_fault) {
        out->active_fault = (int32_t)ICD_FAULT_CAN_HEARTBEAT_TIMEOUT;
        out->safety_enabled = false;
        out->cart_force_n = 0.0f;
        return;
    }

    if (in->mode == (uint32_t)CART_CTRL_MODE_DISABLED ||
        in->mode == (uint32_t)CART_CTRL_MODE_FAULT_SAFE) {
        out->active_fault = (int32_t)ICD_FAULT_NONE;
        out->safety_enabled = false;
        out->cart_force_n = 0.0f;
        return;
    }

    /* Clamp cart target to ICD soft travel limits */
    const float soft_min = JOINT_CART_MIN_MM + JOINT_CART_SOFT_MARGIN_MM;
    const float soft_max = JOINT_CART_MAX_MM - JOINT_CART_SOFT_MARGIN_MM;
    float tgt_mm = in->cart_target_mm;
    if (tgt_mm < soft_min) {
        tgt_mm = soft_min;
        out->soft_limit_clamped = true;
    } else if (tgt_mm > soft_max) {
        tgt_mm = soft_max;
        out->soft_limit_clamped = true;
    }

    /* Convert SI state to meters / radians for LQR law */
    const float x_m = in->cart_pos_mm * MM_TO_M_F;
    const float xd_m_s = in->cart_vel_mm_s * MM_TO_M_F;
    const float x_ref_m = tgt_mm * MM_TO_M_F;
    const float theta_rad = in->pend_pos_deg * DEG_TO_RAD_F;
    const float thetad_rad_s = in->pend_vel_deg_s * DEG_TO_RAD_F;

    /* Catch-basin safety guard: disable active balance if pole has fallen > 45 deg */
    if (fabsf(in->pend_pos_deg) > 45.0f) {
        out->active_fault = (int32_t)ICD_FAULT_NONE;
        out->safety_enabled = true;
        out->cart_force_n = clampf(-8.0f * xd_m_s, -6.0f, 6.0f);
        st->cart_err_int_m_s = 0.0f;
        return;
    }

    const float x_err_m = clampf(x_m - x_ref_m, -0.25f, 0.25f);
    const float force_limit = 0.68f * JOINT_CART_PEAK_FORCE_N;

    /* LQI state-feedback balancing law with conditional anti-windup:
     * +theta leans tip toward +X -> +F accelerates cart +X to catch pole upright.
     */
    const float u_pd = LQR_K_X_N_PER_M * x_err_m
                     + LQR_K_XD_N_S_PER_M * xd_m_s
                     + LQR_K_THETA_N_PER_RAD * theta_rad
                     + LQR_K_THETAD_N_S_PER_RAD * thetad_rad_s;
    const float u_trial = u_pd + LQR_KI_X_N_PER_M_S * st->cart_err_int_m_s;
    if (fabsf(u_trial) < force_limit || (u_trial * x_err_m) < 0.0f) {
        st->cart_err_int_m_s = clampf(st->cart_err_int_m_s + x_err_m * dt, -0.25f, 0.25f);
    }
    const float u_raw = u_pd + LQR_KI_X_N_PER_M_S * st->cart_err_int_m_s;

    /* Enforce <= 68% peak force saturation (under 70% verification target) */
    out->cart_force_n = clampf(u_raw, -force_limit, force_limit);
    out->active_fault = (int32_t)ICD_FAULT_NONE;
    out->safety_enabled = true;
}
