/* ESP32-S3 HAL binding stub for `halo_lamp_v01` (compiles cleanly with icd_pins.h). */
#include <stdint.h>

#include "halo_lamp_controller.h"
#include "icd_pins.h"

typedef struct {
    uint32_t led_data_gpio;
    uint32_t led_pwr_en_gpio;
    uint32_t i2c_sda_gpio;
    uint32_t i2c_scl_gpio;
    uint32_t estop_gpio;
} halo_lamp_esp32s3_pins_t;

halo_lamp_esp32s3_pins_t halo_lamp_hal_get_pins(void) {
    halo_lamp_esp32s3_pins_t cfg = {
        .led_data_gpio = PIN_LED_DATA_OUT,
        .led_pwr_en_gpio = PIN_LED_PWR_EN,
        .i2c_sda_gpio = PIN_SYS_I2C_SDA,
        .i2c_scl_gpio = PIN_SYS_I2C_SCL,
        .estop_gpio = PIN_ESTOP_SENSE_IN,
    };
    return cfg;
}
