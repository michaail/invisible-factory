/* Portable 2-DOF Pan-Tilt Controller & Safety Interlock Core (pan_tilt_v01).
 * Compiled identically for ESP32-S3 (env:esp32s3) and host MuJoCo SiL (env:native).
 */
#include "pan_tilt_controller.h"

#include <math.h>
#include <string.h>

#define DEG_TO_RAD (0.017453292519943295f)
#define MAX_TORQUE_UTIL_FRAC (0.68f) /* Enforce <= 70% ICD torque utilization budget */

static float clampf(float val, float lo, float hi) {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

void pan_tilt_init(pan_tilt_controller_t *ctrl) {
    if (ctrl == NULL) {
        return;
    }
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->latched_fault = ICD_FAULT_NONE;
    ctrl->initialized = true;
}

static void enter_safe_state(pan_tilt_controller_t *ctrl, int32_t fault, bool latch, pan_tilt_outputs_t *out) {
    if (latch && ctrl->latched_fault == ICD_FAULT_NONE) {
        ctrl->latched_fault = fault;
    }
    ctrl->pan_integral = 0.0f;
    ctrl->tilt_integral = 0.0f;
    ctrl->prev_pan_torque_nm = 0.0f;
    ctrl->prev_tilt_torque_nm = 0.0f;
    out->pan_torque_nm = 0.0f;
    out->tilt_torque_nm = 0.0f;
    out->safety_enabled = false;
    out->active_fault = (ctrl->latched_fault != ICD_FAULT_NONE) ? ctrl->latched_fault : fault;
}

void pan_tilt_step(
    pan_tilt_controller_t *ctrl,
    const pan_tilt_inputs_t *in,
    pan_tilt_outputs_t *out
) {
    if (ctrl == NULL || in == NULL || out == NULL) {
        return;
    }
    if (!ctrl->initialized) {
        pan_tilt_init(ctrl);
    }

    const float dt = (in->dt_s > 1e-6f) ? in->dt_s : (1.0f / ICD_CONTROL_LOOP_HZ);
    const float dt_ms = dt * 1000.0f;

    out->pan_torque_nm = 0.0f;
    out->tilt_torque_nm = 0.0f;
    out->soft_limit_clamped = false;

    if (in->clear_latched_faults && in->estop_ok && in->bus_voltage_v >= RAIL_VBUS_24V_MIN_V) {
        ctrl->latched_fault = ICD_FAULT_NONE;
        ctrl->brownout_ms = 0.0f;
        ctrl->jam_ms = 0.0f;
        ctrl->enc_frozen_ms = 0.0f;
    }

    /* 1. Hardware E-Stop interlock (max response 5 ms) */
    if (!in->estop_ok) {
        enter_safe_state(ctrl, ICD_FAULT_HARDWARE_ESTOP, true, out);
        return;
    }

    /* 2. Encoder SPI dropout / frozen count interlock (max response 10 ms) */
    if (in->enc_spi_crc_errors >= 3U) {
        enter_safe_state(ctrl, ICD_FAULT_ENCODER_DROPOUT, true, out);
        return;
    }
    const bool high_torque =
        (fabsf(ctrl->prev_pan_torque_nm) > 0.25f) || (fabsf(ctrl->prev_tilt_torque_nm) > 0.25f);
    const bool angle_frozen =
        (fabsf(in->pan_pos_deg - ctrl->prev_pan_pos_deg) < 1e-5f) &&
        (fabsf(in->tilt_pos_deg - ctrl->prev_tilt_pos_deg) < 1e-5f);
    if (high_torque && angle_frozen) {
        ctrl->enc_frozen_ms += dt_ms;
        if (ctrl->enc_frozen_ms >= 8.0f) {
            enter_safe_state(ctrl, ICD_FAULT_ENCODER_DROPOUT, true, out);
            return;
        }
    } else {
        ctrl->enc_frozen_ms = 0.0f;
    }

    /* 3. Supply rail brownout UVLO interlock (VBUS_24V < 21.6 V, max response 15 ms) */
    if (in->bus_voltage_v < RAIL_VBUS_24V_MIN_V) {
        ctrl->brownout_ms += dt_ms;
        if (ctrl->brownout_ms >= 3.0f) {
            enter_safe_state(ctrl, ICD_FAULT_BUS_BROWNOUT, true, out);
            return;
        }
    } else {
        ctrl->brownout_ms = 0.0f;
    }

    /* 4. Thermal limit interlock */
    if (in->pcb_temp_c > 85.0f) {
        enter_safe_state(ctrl, ICD_FAULT_THERMAL_LIMIT, true, out);
        return;
    }

    /* 5. Overcurrent / hard-stall jam interlock (max response 20 ms) */
    if (fabsf(in->pan_current_a) > DRIVER_DRV_PAN_CURRENT_LIMIT_A ||
        fabsf(in->tilt_current_a) > DRIVER_DRV_TILT_CURRENT_LIMIT_A) {
        enter_safe_state(ctrl, ICD_FAULT_JOINT_JAM_OVERCURRENT, true, out);
        return;
    }

    /* Persist any previously latched critical fault */
    if (ctrl->latched_fault != ICD_FAULT_NONE) {
        enter_safe_state(ctrl, ctrl->latched_fault, true, out);
        return;
    }

    /* 6. CAN command heartbeat watchdog (250 ms timeout, non-latching) */
    if (in->heartbeat_valid) {
        ctrl->ms_since_heartbeat = 0.0f;
    } else {
        ctrl->ms_since_heartbeat += dt_ms;
    }
    if (ctrl->ms_since_heartbeat > ICD_CAN_HEARTBEAT_TIMEOUT_MS) {
        enter_safe_state(ctrl, ICD_FAULT_CAN_HEARTBEAT_TIMEOUT, false, out);
        return;
    }

    /* Disabled mode */
    if (in->mode == CTRL_MODE_DISABLED) {
        ctrl->pan_integral = 0.0f;
        ctrl->tilt_integral = 0.0f;
        out->safety_enabled = false;
        out->active_fault = ICD_FAULT_NONE;
        ctrl->prev_pan_pos_deg = in->pan_pos_deg;
        ctrl->prev_tilt_pos_deg = in->tilt_pos_deg;
        return;
    }

    /* Clamp targets inside ICD soft-stop margins */
    const float pan_lo = JOINT_PAN_MIN_DEG + JOINT_PAN_SOFT_MARGIN_DEG;
    const float pan_hi = JOINT_PAN_MAX_DEG - JOINT_PAN_SOFT_MARGIN_DEG;
    const float tilt_lo = JOINT_TILT_MIN_DEG + JOINT_TILT_SOFT_MARGIN_DEG;
    const float tilt_hi = JOINT_TILT_MAX_DEG - JOINT_TILT_SOFT_MARGIN_DEG;

    float pan_cmd = clampf(in->pan_target_deg, pan_lo, pan_hi);
    float tilt_cmd = clampf(in->tilt_target_deg, tilt_lo, tilt_hi);
    if (pan_cmd != in->pan_target_deg || tilt_cmd != in->tilt_target_deg) {
        out->soft_limit_clamped = true;
    }

    const float pan_err_deg = pan_cmd - in->pan_pos_deg;
    const float tilt_err_deg = tilt_cmd - in->tilt_pos_deg;

    /* Mechanical jam detection: large following error with near-zero velocity under torque */
    const bool pan_stalled =
        (fabsf(pan_err_deg) > 10.0f) && (fabsf(in->pan_vel_deg_s) < 1.5f) &&
        (fabsf(ctrl->prev_pan_torque_nm) > 0.35f);
    const bool tilt_stalled =
        (fabsf(tilt_err_deg) > 10.0f) && (fabsf(in->tilt_vel_deg_s) < 1.5f) &&
        (fabsf(ctrl->prev_tilt_torque_nm) > 0.35f);
    if (pan_stalled || tilt_stalled) {
        ctrl->jam_ms += dt_ms;
        if (ctrl->jam_ms >= 15.0f) {
            enter_safe_state(ctrl, ICD_FAULT_JOINT_JAM_OVERCURRENT, true, out);
            return;
        }
    } else {
        ctrl->jam_ms = 0.0f;
    }

    /* Critically damped PID + gravity feedforward (rad, rad/s -> Nm) */
    const float pan_err_rad = pan_err_deg * DEG_TO_RAD;
    const float tilt_err_rad = tilt_err_deg * DEG_TO_RAD;
    const float pan_vel_rad = in->pan_vel_deg_s * DEG_TO_RAD;
    const float tilt_vel_rad = in->tilt_vel_deg_s * DEG_TO_RAD;

    /* Conditional integration prevents windup during large slews & soft-stop approach */
    if (fabsf(pan_err_deg) < 6.0f) {
        ctrl->pan_integral = clampf(ctrl->pan_integral + pan_err_rad * dt, -0.04f, 0.04f);
    } else {
        ctrl->pan_integral *= 0.90f;
    }
    if (fabsf(tilt_err_deg) < 6.0f) {
        ctrl->tilt_integral = clampf(ctrl->tilt_integral + tilt_err_rad * dt, -0.04f, 0.04f);
    } else {
        ctrl->tilt_integral *= 0.90f;
    }

    const float pan_max_tau = JOINT_PAN_PEAK_TORQUE_NM * MAX_TORQUE_UTIL_FRAC;
    const float tilt_max_tau = JOINT_TILT_PEAK_TORQUE_NM * MAX_TORQUE_UTIL_FRAC;

    /* Gravity compensation opposes +Y pitch gravity torque (+mg*L*sin(tilt)) */
    const float tilt_ff_nm = -0.24f * sinf(in->tilt_pos_deg * DEG_TO_RAD);

    float pan_tau = (4.20f * pan_err_rad) + (24.0f * ctrl->pan_integral) - (0.20f * pan_vel_rad);
    float tilt_tau =
        tilt_ff_nm + (4.60f * tilt_err_rad) + (28.0f * ctrl->tilt_integral) - (0.23f * tilt_vel_rad);

    pan_tau = clampf(pan_tau, -pan_max_tau, pan_max_tau);
    tilt_tau = clampf(tilt_tau, -tilt_max_tau, tilt_max_tau);

    out->pan_torque_nm = pan_tau;
    out->tilt_torque_nm = tilt_tau;
    out->safety_enabled = true;
    out->active_fault = ICD_FAULT_NONE;

    ctrl->prev_pan_pos_deg = in->pan_pos_deg;
    ctrl->prev_tilt_pos_deg = in->tilt_pos_deg;
    ctrl->prev_pan_torque_nm = pan_tau;
    ctrl->prev_tilt_torque_nm = tilt_tau;
}
