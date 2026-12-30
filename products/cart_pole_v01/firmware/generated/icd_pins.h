/* AUTO-GENERATED FROM spec/icd.yaml — DO NOT EDIT MANUALLY.
 * Product: cart_pole_v01 v0.1.0
 * MCU: ESP32-S3-WROOM-1
 * Source ICD SHA-256: 68efec61055a20ce77b2590d7c59f3aff35f55eab4cabb5d9624ae09b40556d3
 */
#pragma once

#include <stdint.h>

#define ICD_PRODUCT_ID "cart_pole_v01"
#define ICD_PRODUCT_VERSION "0.1.0"
#define ICD_SOURCE_SHA256 "68efec61055a20ce77b2590d7c59f3aff35f55eab4cabb5d9624ae09b40556d3"

/* --- GPIO Pin Assignments (ESP32-S3-WROOM-1) --- */
#define PIN_CART_ISENSE_ADC (1U) /* analog_in | NET_CART_ISENSE | drv_cart */
#define PIN_CART_PWM_A (4U) /* out | NET_CART_PWM_A | drv_cart */
#define PIN_CART_PWM_B (5U) /* out | NET_CART_PWM_B | drv_cart */
#define PIN_CART_PWM_C (6U) /* out | NET_CART_PWM_C | drv_cart */
#define PIN_CART_DRV_NSLEEP (7U) /* out | NET_CART_DRV_NSLEEP | drv_cart */
#define PIN_CART_DRV_NFAULT (8U) /* in | NET_CART_DRV_NFAULT | drv_cart */
#define PIN_LIMIT_LEFT_N (9U) /* in | NET_LIMIT_LEFT_N | safety */
#define PIN_LIMIT_RIGHT_N (10U) /* in | NET_LIMIT_RIGHT_N | safety */
#define PIN_SAFETY_ENABLE_OUT (14U) /* out | NET_SAFETY_ENABLE | safety */
#define PIN_SYS_I2C_SDA (15U) /* bidir | NET_I2C_SDA | I2C_SYS */
#define PIN_SYS_I2C_SCL (16U) /* out | NET_I2C_SCL | I2C_SYS */
#define PIN_CAN_TX (17U) /* out | NET_CAN_TX | CAN0 */
#define PIN_CAN_RX (18U) /* in | NET_CAN_RX | CAN0 */
#define PIN_USB_D_MINUS (19U) /* bidir | NET_USB_DN | USB_DIAG */
#define PIN_USB_D_PLUS (20U) /* bidir | NET_USB_DP | USB_DIAG */
#define PIN_ESTOP_SENSE_IN (21U) /* in | NET_ESTOP_N | safety */
#define PIN_ENC_SPI_MOSI (35U) /* out | NET_SPI_MOSI | SPI_SENSORS */
#define PIN_ENC_SPI_SCK (36U) /* out | NET_SPI_SCK | SPI_SENSORS */
#define PIN_ENC_SPI_MISO (37U) /* in | NET_SPI_MISO | SPI_SENSORS */
#define PIN_ENC_CART_CS_N (38U) /* out | NET_ENC_CART_CS_N | SPI_SENSORS */
#define PIN_ENC_PEND_CS_N (39U) /* out | NET_ENC_PEND_CS_N | SPI_SENSORS */
#define PIN_DRV_CART_CS_N (40U) /* out | NET_DRV_CART_CS_N | SPI_SENSORS */
#define PIN_INA226_ALERT_N (42U) /* in | NET_INA226_ALERT_N | I2C_SYS */
#define PIN_STATUS_LED (48U) /* out | NET_STATUS_LED | diagnostics */

/* --- Communication Bus Frequencies (Hz) --- */
#define BUS_CAN0_FREQ_HZ (500000UL)
#define BUS_CAN0_HOST_CONTROLLER_ADDR (0x100U)
#define BUS_CAN0_CART_POLE_NODE_ADDR (0x210U)
#define BUS_SPI_SENSORS_FREQ_HZ (4000000UL)
#define BUS_I2C_SYS_FREQ_HZ (400000UL)
#define BUS_I2C_SYS_BUS_POWER_MONITOR_ADDR (0x40U)
#define BUS_I2C_SYS_PCB_TEMP_SENSOR_ADDR (0x48U)
#define BUS_USB_DIAG_FREQ_HZ (12000000UL)

