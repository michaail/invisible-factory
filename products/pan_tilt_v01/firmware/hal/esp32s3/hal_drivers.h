/* ESP32-S3 Peripheral Hardware Abstraction Layer (`firmware/hal/esp32s3/`)
 * Maps MCPWM (DRV8316), SPI2 (AS5048A), I2C0 (INA226/TMP117), TWAI0 (CAN 2.0B), and GPIO E-Stop
 * strictly from auto-generated `firmware/generated/icd_pins.h` and `icd_limits.h`.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pan_tilt_controller.h"
#include "telemetry_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float pan_angle_deg;
    float tilt_angle_deg;
    uint32_t spi_crc_errors;
    float vbus_voltage_v;
    float vbus_current_a;
    float pcb_temp_c;
    float pan_phase_current_a;
    float tilt_phase_current_a;
    bool estop_ok;
} esp32s3_sensors_t;

void esp32s3_hal_init_all(void);
void esp32s3_hal_read_sensors(esp32s3_sensors_t *out_sensors);
void esp32s3_hal_apply_torques(float pan_nm, float tilt_nm, bool safety_enabled);
bool esp32s3_hal_poll_can_command(wire_command_frame_t *out_cmd);
void esp32s3_hal_publish_telemetry(const wire_telemetry_frame_t *frame);

#ifdef __cplusplus
}
#endif
