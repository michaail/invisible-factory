/* ESP32-S3 Application Main Loop (`env:esp32s3` ESP-IDF).
 * Drives the HAL-isolated 1000 Hz `pan_tilt_step()` core and publishes 50 Hz proto3 telemetry.
 */
#include <stdbool.h>
#include <stdint.h>

#include "hal_drivers.h"
#include "icd_limits.h"
#include "pan_tilt_controller.h"

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

static pan_tilt_controller_t g_esp_ctrl;

void esp32s3_hal_init_pins(void) {
    esp32s3_hal_init_all();
    pan_tilt_init(&g_esp_ctrl);
}

#ifdef ESP_PLATFORM
void app_main(void) {
    esp32s3_hal_init_pins();
    pan_tilt_inputs_t in = {0};
    pan_tilt_outputs_t out = {0};
    esp32s3_sensors_t sens = {0};
    wire_command_frame_t cmd = {0};
    uint32_t tick = 0U;
    uint32_t seq = 0U;

    in.dt_s = 1.0f / ICD_CONTROL_LOOP_HZ;
    in.mode = CTRL_MODE_DISABLED;

    while (true) {
        esp32s3_hal_read_sensors(&sens);
        in.pan_pos_deg = sens.pan_angle_deg;
        in.tilt_pos_deg = sens.tilt_angle_deg;
        in.pan_current_a = sens.pan_phase_current_a;
        in.tilt_current_a = sens.tilt_phase_current_a;
        in.bus_voltage_v = sens.vbus_voltage_v;
        in.pcb_temp_c = sens.pcb_temp_c;
        in.enc_spi_crc_errors = sens.spi_crc_errors;
        in.estop_ok = sens.estop_ok;

        in.heartbeat_valid = esp32s3_hal_poll_can_command(&cmd);
        if (in.heartbeat_valid) {
            in.mode = cmd.mode;
            in.pan_target_deg = cmd.targets[0];
            in.tilt_target_deg = cmd.targets[1];
            in.clear_latched_faults = cmd.clear_latched_faults;
        } else {
            in.clear_latched_faults = false;
        }

        pan_tilt_step(&g_esp_ctrl, &in, &out);
        esp32s3_hal_apply_torques(out.pan_torque_nm, out.tilt_torque_nm, out.safety_enabled);

        if ((tick % 20U) == 0U) {
            wire_telemetry_frame_t tf = {0};
            tf.timestamp_us = (uint64_t)tick * 1000ULL;
            tf.sequence_id = ++seq;
            tf.mode = in.mode;
            tf.channels[0].position = in.pan_pos_deg;
            tf.channels[0].effort = out.pan_torque_nm;
            tf.channels[1].position = in.tilt_pos_deg;
            tf.channels[1].effort = out.tilt_torque_nm;
            tf.bus_voltage_v = in.bus_voltage_v;
            tf.bus_current_a = sens.vbus_current_a;
            tf.pcb_temp_c = in.pcb_temp_c;
            tf.active_fault = (uint32_t)out.active_fault;
            tf.safety_enabled = out.safety_enabled;
            esp32s3_hal_publish_telemetry(&tf);
        }
        ++tick;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
#endif
