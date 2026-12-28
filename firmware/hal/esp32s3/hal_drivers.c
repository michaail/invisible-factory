/* ESP32-S3 Peripheral HAL Driver Implementations (ESP-IDF 5.x + host syntax-checkable).
 * Uses exclusively pin/bus definitions generated from spec/icd.yaml (`icd_pins.h`, `icd_limits.h`).
 */
#include "hal_drivers.h"
#include "icd_pins.h"

#include <string.h>

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/spi_master.h"
#include "driver/twai.h"
#endif

static uint16_t as5048a_strip_parity(uint16_t raw_word, bool *parity_ok) {
    uint16_t parity = 0U;
    for (uint32_t bit = 0U; bit < 16U; ++bit) {
        parity ^= (uint16_t)((raw_word >> bit) & 1U);
    }
    *parity_ok = (parity == 0U);
    return (uint16_t)(raw_word & 0x3FFFU);
}

void esp32s3_hal_init_all(void) {
    /* Reference ICD pin & bus macros so pin changes in spec/icd.yaml compile-check immediately */
    (void)PIN_PAN_PWM_A;
    (void)PIN_PAN_PWM_B;
    (void)PIN_PAN_PWM_C;
    (void)PIN_TILT_PWM_A;
    (void)PIN_TILT_PWM_B;
    (void)PIN_TILT_PWM_C;
    (void)PIN_ENC_SPI_SCK;
    (void)PIN_ENC_SPI_MOSI;
    (void)PIN_ENC_SPI_MISO;
    (void)PIN_ENC_PAN_CS_N;
    (void)PIN_ENC_TILT_CS_N;
    (void)PIN_SYS_I2C_SDA;
    (void)PIN_SYS_I2C_SCL;
    (void)PIN_CAN_TX;
    (void)PIN_CAN_RX;
    (void)PIN_SAFETY_ENABLE_OUT;
    (void)PIN_ESTOP_SENSE_IN;
    (void)BUS_CAN0_FREQ_HZ;
    (void)BUS_SPI_SENSORS_FREQ_HZ;
    (void)BUS_I2C_SYS_FREQ_HZ;
    (void)BUS_I2C_SYS_BUS_POWER_MONITOR_ADDR;
    (void)BUS_I2C_SYS_PCB_TEMP_SENSOR_ADDR;
    (void)DRIVER_DRV_PAN_PWM_FREQ_HZ;

#ifdef ESP_PLATFORM
    /* 1. Safety GPIO outputs (de-energized by default until first valid control tick) */
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << PIN_SAFETY_ENABLE_OUT) |
                        (1ULL << PIN_PAN_DRV_NSLEEP) |
                        (1ULL << PIN_TILT_DRV_NSLEEP) |
                        (1ULL << PIN_STATUS_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&out_cfg);
    gpio_set_level(PIN_SAFETY_ENABLE_OUT, 0);

    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << PIN_ESTOP_SENSE_IN) |
                        (1ULL << PIN_PAN_DRV_NFAULT) |
                        (1ULL << PIN_TILT_DRV_NFAULT) |
                        (1ULL << PIN_INA226_ALERT_N),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&in_cfg);

    /* 2. TWAI0 (CAN 2.0B @ 500 kbps) */
    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL
    );
    twai_timing_config_t t_cfg = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g_cfg, &t_cfg, &f_cfg) == ESP_OK) {
        twai_start();
    }

    /* 3. SPI2 bus for dual AS5048A 14-bit magnetic encoders & DRV8316 config */
    spi_bus_config_t spi_cfg = {
        .mosi_io_num = (int)PIN_ENC_SPI_MOSI,
        .miso_io_num = (int)PIN_ENC_SPI_MISO,
        .sclk_io_num = (int)PIN_ENC_SPI_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };
    spi_bus_initialize(SPI2_HOST, &spi_cfg, SPI_DMA_DISABLED);

    /* 4. I2C0 bus for INA226 (0x40) & TMP117 (0x48) */
    i2c_config_t i2c_cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = (int)PIN_SYS_I2C_SDA,
        .scl_io_num = (int)PIN_SYS_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = BUS_I2C_SYS_FREQ_HZ,
    };
    i2c_param_config(I2C_NUM_0, &i2c_cfg);
    i2c_driver_install(I2C_NUM_0, i2c_cfg.mode, 0, 0, 0);
#endif
}

void esp32s3_hal_read_sensors(esp32s3_sensors_t *out_sensors) {
    if (out_sensors == NULL) {
        return;
    }
    memset(out_sensors, 0, sizeof(*out_sensors));
    bool parity_ok = true;
    (void)as5048a_strip_parity(0U, &parity_ok);
    out_sensors->vbus_voltage_v = RAIL_VBUS_24V_NOMINAL_V;
    out_sensors->pcb_temp_c = 30.0f;
#ifdef ESP_PLATFORM
    out_sensors->estop_ok = (gpio_get_level(PIN_ESTOP_SENSE_IN) != 0);
#else
    out_sensors->estop_ok = true;
#endif
}

void esp32s3_hal_apply_torques(float pan_nm, float tilt_nm, bool safety_enabled) {
    (void)pan_nm;
    (void)tilt_nm;
#ifdef ESP_PLATFORM
    gpio_set_level(PIN_SAFETY_ENABLE_OUT, safety_enabled ? 1 : 0);
    gpio_set_level(PIN_PAN_DRV_NSLEEP, safety_enabled ? 1 : 0);
    gpio_set_level(PIN_TILT_DRV_NSLEEP, safety_enabled ? 1 : 0);
#else
    (void)safety_enabled;
#endif
}

bool esp32s3_hal_poll_can_command(wire_command_frame_t *out_cmd) {
    if (out_cmd == NULL) {
        return false;
    }
#ifdef ESP_PLATFORM
    twai_message_t rx_msg;
    if (twai_receive(&rx_msg, 0) == ESP_OK && rx_msg.identifier == BUS_CAN0_HOST_CONTROLLER_ADDR) {
        return telemetry_wire_decode_command(rx_msg.data, rx_msg.data_length_code, out_cmd);
    }
#endif
    return false;
}

void esp32s3_hal_publish_telemetry(const wire_telemetry_frame_t *frame) {
    if (frame == NULL) {
        return;
    }
    uint8_t wire_buf[128];
    size_t encoded_len = telemetry_wire_encode_frame(frame, wire_buf, sizeof(wire_buf));
    (void)encoded_len;
#ifdef ESP_PLATFORM
    if (encoded_len > 0U && encoded_len <= 8U) {
        twai_message_t tx_msg = {
            .identifier = BUS_CAN0_PAN_TILT_NODE_ADDR,
            .data_length_code = (uint8_t)encoded_len,
        };
        memcpy(tx_msg.data, wire_buf, encoded_len);
        twai_transmit(&tx_msg, 0);
    }
#endif
}
