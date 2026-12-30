/* Portable C11 Addressable LED Pixel Engine with Automatic Brightness Limiter (ABL)
 * and shared safety interlocks (`pf_safety_core.h`). Compiles identically for host SiL
 * and ESP32-S3 (`hal_isolation: mandatory`).
 */
#include "halo_lamp_controller.h"

#include <math.h>
#include <string.h>

#include "pf_safety_core.h"

static pf_safety_state_t g_safety;

static float clampf(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void halo_lamp_init(void) {
    pf_safety_init(&g_safety, (int32_t)ICD_FAULT_NONE);
}

void halo_lamp_step(const pf_sil_in_t *in, pf_sil_out_t *out) {
    if (in == NULL || out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    const float dt_ms = (in->dt_s > 1e-5f ? in->dt_s : (1.0f / ICD_CONTROL_LOOP_HZ)) * 1000.0f;
    const bool estop_ok = (in->digital_inputs_mask & 1U) != 0U;

    const pf_safety_config_t cfg = {
        .vbus_min_v = RAIL_VLED_5V_MIN_V,
        .max_temp_c = ICD_LED_MAX_SHELL_TEMP_C,
        .max_current_a = RAIL_VLED_5V_MAX_CURRENT_A,
        .heartbeat_timeout_ms = 0.0f,
        .brownout_debounce_ms = 10.0f,
        .overcurrent_debounce_ms = 10.0f,
        .fault_none = (int32_t)ICD_FAULT_NONE,
        .fault_estop = (int32_t)ICD_FAULT_HARDWARE_ESTOP,
        .fault_overcurrent = (int32_t)ICD_FAULT_LED_OVERCURRENT,
        .fault_brownout = (int32_t)ICD_FAULT_BUS_BROWNOUT,
        .fault_thermal = (int32_t)ICD_FAULT_THERMAL_LIMIT,
        .fault_comm_timeout = (int32_t)ICD_FAULT_NONE,
    };

    const int32_t fault = pf_safety_evaluate(
        &g_safety,
        &cfg,
        dt_ms,
        estop_ok,
        in->bus_voltage_v,
        in->channel_currents_a[0],
        in->pcb_temp_c,
        in->heartbeat_valid,
        in->clear_latched_faults
    );

    if (fault != (int32_t)ICD_FAULT_NONE || in->mode == 0U) {
        out->active_fault = fault;
        out->safety_enabled = false;
        out->estimated_power_w = 0.0f;
        return;
    }

    const float brightness = clampf(in->targets[0] / 100.0f, 0.0f, 1.0f);
    const float sim_t = in->state_pos[0];

    float raw_ma = 0.0f;
    for (uint32_t i = 0U; i < ICD_LED_TOTAL_PIXELS; ++i) {
        float r = 0.0f;
        float g = 0.0f;
        float b = 0.0f;
        float w = 0.0f;
        if (in->mode == 1U) {
            /* Warm architectural glow (full-white test exercises ABL cap at 100%) */
            r = 255.0f * brightness;
            g = 210.0f * brightness;
            b = 140.0f * brightness;
            w = 255.0f * brightness;
        } else {
            /* Smooth spatial rainbow wave along brownfield spiral rib */
            float phase = (6.2831853f * (float)i / (float)ICD_LED_TOTAL_PIXELS) + (sim_t * 2.0f);
            r = (0.5f + 0.5f * sinf(phase)) * 255.0f * brightness;
            g = (0.5f + 0.5f * sinf(phase + 2.0943951f)) * 255.0f * brightness;
            b = (0.5f + 0.5f * sinf(phase + 4.1887902f)) * 255.0f * brightness;
            w = 40.0f * brightness;
        }
        out->pixel_rgbw[i * 4U + 0U] = (uint8_t)clampf(r, 0.0f, 255.0f);
        out->pixel_rgbw[i * 4U + 1U] = (uint8_t)clampf(g, 0.0f, 255.0f);
        out->pixel_rgbw[i * 4U + 2U] = (uint8_t)clampf(b, 0.0f, 255.0f);
        out->pixel_rgbw[i * 4U + 3U] = (uint8_t)clampf(w, 0.0f, 255.0f);
        const float ch_sum = (r + g + b + w) / (4.0f * 255.0f);
        raw_ma += ch_sum * ICD_LED_MAX_MA_PER_PIXEL;
    }

    /* Automatic Brightness Limiter (ABL) enforcing ICD current & thermal envelope */
    const float max_ma = ICD_LED_ABL_CURRENT_LIMIT_A * 1000.0f;
    float final_ma = raw_ma;
    if (raw_ma > max_ma && raw_ma > 1e-3f) {
        const float scale = max_ma / raw_ma;
        for (uint32_t k = 0U; k < PF_PIXEL_BUF_BYTES; ++k) {
            out->pixel_rgbw[k] = (uint8_t)((float)out->pixel_rgbw[k] * scale);
        }
        final_ma = max_ma;
        out->limit_clamped = true;
    }

    out->estimated_power_w = (final_ma / 1000.0f) * ICD_LED_SUPPLY_NOMINAL_V;
    out->active_fault = (int32_t)ICD_FAULT_NONE;
    out->safety_enabled = true;
}
