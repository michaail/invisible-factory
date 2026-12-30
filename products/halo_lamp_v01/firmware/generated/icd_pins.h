/* AUTO-GENERATED FROM spec/icd.yaml — DO NOT EDIT MANUALLY.
 * Product: halo_lamp_v01 v0.1.0
 * MCU: ESP32-S3-WROOM-1
 * Source ICD SHA-256: d2c383fbfb08b5c52fe27c4561e3d551b6c9372905fd3ae2cdd944e9d49fa022
 */
#pragma once

#include <stdint.h>

#define ICD_PRODUCT_ID "halo_lamp_v01"
#define ICD_PRODUCT_VERSION "0.1.0"
#define ICD_SOURCE_SHA256 "d2c383fbfb08b5c52fe27c4561e3d551b6c9372905fd3ae2cdd944e9d49fa022"

/* --- GPIO Pin Assignments (ESP32-S3-WROOM-1) --- */
#define PIN_LED_DATA_OUT (4U) /* out | NET_LED_DATA_OUT | led_driver */
#define PIN_LED_PWR_EN (5U) /* out | NET_LED_PWR_EN | led_driver */
#define PIN_SYS_I2C_SDA (15U) /* bidir | NET_I2C_SDA | I2C_SYS */
#define PIN_SYS_I2C_SCL (16U) /* out | NET_I2C_SCL | I2C_SYS */
#define PIN_USB_D_MINUS (19U) /* bidir | NET_USB_DN | USB_DIAG */
#define PIN_USB_D_PLUS (20U) /* bidir | NET_USB_DP | USB_DIAG */
#define PIN_ESTOP_SENSE_IN (21U) /* in | NET_ESTOP_N | safety */
#define PIN_STATUS_LED (48U) /* out | NET_STATUS_LED | diagnostics */

/* --- Communication Bus Frequencies (Hz) --- */
#define BUS_I2C_SYS_FREQ_HZ (400000UL)
#define BUS_I2C_SYS_BUS_POWER_MONITOR_ADDR (0x40U)
#define BUS_I2C_SYS_SHELL_TEMP_SENSOR_ADDR (0x48U)
#define BUS_USB_DIAG_FREQ_HZ (12000000UL)

