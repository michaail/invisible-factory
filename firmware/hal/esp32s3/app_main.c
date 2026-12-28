/* ESP32-S3 Hardware Abstraction Layer Entrypoint (`env:esp32s3` ESP-IDF).
 * Only files under firmware/hal/esp32s3/ may include ESP-IDF headers or icd_pins.h.
 */
#include <stdbool.h>
#include <stdint.h>

#include "icd_pins.h"
#include "pan_tilt_controller.h"

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif

static pan_tilt_controller_t g_esp_ctrl;

void esp32s3_hal_init_pins(void) {
    /* Pin assignments sourced deterministically from firmware/generated/icd_pins.h */
    (void)PIN_PAN_PWM_A;
    (void)PIN_TILT_PWM_A;
    (void)PIN_SAFETY_ENABLE_OUT;
    (void)PIN_ESTOP_SENSE_IN;
    (void)BUS_CAN0_FREQ_HZ;
    pan_tilt_init(&g_esp_ctrl);
}

#ifdef ESP_PLATFORM
void app_main(void) {
    esp32s3_hal_init_pins();
    pan_tilt_inputs_t in = {0};
    pan_tilt_outputs_t out = {0};
    in.dt_s = 1.0f / ICD_CONTROL_LOOP_HZ;
    in.estop_ok = true;
    in.bus_voltage_v = RAIL_VBUS_24V_NOMINAL_V;
    in.mode = CTRL_MODE_DISABLED;
    while (true) {
        pan_tilt_step(&g_esp_ctrl, &in, &out);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
#endif
