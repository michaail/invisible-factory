/* ESP32-S3 HAL binding stub for `cart_pole_v01` (compiles cleanly with icd_pins.h). */
#include <stdbool.h>
#include <stdint.h>

#include "cart_pole_controller.h"
#include "icd_pins.h"

typedef struct {
    int cart_pwm_a_gpio;
    int cart_pwm_b_gpio;
    int cart_pwm_c_gpio;
    int safety_en_gpio;
    int estop_gpio;
    int limit_left_gpio;
    int limit_right_gpio;
    int enc_cart_cs_gpio;
    int enc_pend_cs_gpio;
} esp32s3_cart_pole_pins_t;

esp32s3_cart_pole_pins_t hal_esp32s3_get_pins(void) {
    esp32s3_cart_pole_pins_t cfg = {
        .cart_pwm_a_gpio = PIN_CART_PWM_A,
        .cart_pwm_b_gpio = PIN_CART_PWM_B,
        .cart_pwm_c_gpio = PIN_CART_PWM_C,
        .safety_en_gpio = PIN_SAFETY_ENABLE_OUT,
        .estop_gpio = PIN_ESTOP_SENSE_IN,
        .limit_left_gpio = PIN_LIMIT_LEFT_N,
        .limit_right_gpio = PIN_LIMIT_RIGHT_N,
        .enc_cart_cs_gpio = PIN_ENC_CART_CS_N,
        .enc_pend_cs_gpio = PIN_ENC_PEND_CS_N,
    };
    return cfg;
}

