#include "bmi160.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "BMI160_I2C";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;

typedef struct {
    bmi160_raw_data_t *accel_raw;
    bmi160_raw_data_t *gyro_raw;
    bmi160_vec3_t     *accel_g;
    bmi160_vec3_t     *gyro_dps;
    volatile bool     *ready;
} bmi160_ctx_t;

static bmi160_ctx_t s_ctx;

static esp_err_t bmi160_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev_handle, buf, sizeof(buf), pdMS_TO_TICKS(50));
}

static esp_err_t bmi160_read_reg(uint8_t reg, uint8_t *data, size_t len) {
    return i2c_master_transmit_receive(s_dev_handle, &reg, 1, data, len, pdMS_TO_TICKS(50));
}

static bool bmi160_hw_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = BMI160_I2C_PORT,
        .scl_io_num = BMI160_I2C_SCL_PIN,
        .sda_io_num = BMI160_I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    if (i2c_new_master_bus(&bus_cfg, &s_bus_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Khoi tao I2C bus that bai");
        return false;
    }

    // Tự dò địa chỉ 0x68 hoặc 0x69
    uint8_t addrs[2] = {BMI160_ADDR_PRIMARY, BMI160_ADDR_SECONDARY};
    bool found = false;

    for (int i = 0; i < 2; i++) {
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = BMI160_I2C_FREQ_HZ,
        };
        if (i2c_master_bus_add_device(s_bus_handle, &dev_cfg, &s_dev_handle) == ESP_OK) {
            uint8_t chip_id = 0;
            if (bmi160_read_reg(BMI160_REG_CHIP_ID, &chip_id, 1) == ESP_OK && chip_id == BMI160_CHIP_ID) {
                ESP_LOGI(TAG, "Tim thay BMI160 tai dia chi 0x%02X", addrs[i]);
                found = true;
                break;
            }
            i2c_master_bus_rm_device(s_dev_handle);
            s_dev_handle = NULL;
        }
    }

    if (!found) {
        ESP_LOGE(TAG, "Khong tim thay BMI160 tren bus I2C!");
        return false;
    }

    // Soft reset & bật Normal Mode cho Accel + Gyro
    bmi160_write_reg(BMI160_REG_CMD, BMI160_CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(15));

    bmi160_write_reg(BMI160_REG_CMD, BMI160_CMD_ACCEL_NORMAL);
    vTaskDelay(pdMS_TO_TICKS(10));

    bmi160_write_reg(BMI160_REG_CMD, BMI160_CMD_GYRO_NORMAL);
    vTaskDelay(pdMS_TO_TICKS(80));

    return true;
}

static void bmi160_reader_task(void *pvParameters) {
    uint8_t buf[12]; // 6 byte Gyro (0x0C..0x11) + 6 byte Accel (0x12..0x17)

    while (1) {
        if (bmi160_read_reg(BMI160_REG_GYRO_DATA, buf, sizeof(buf)) == ESP_OK) {
            int16_t gx = (int16_t)((buf[1] << 8) | buf[0]);
            int16_t gy = (int16_t)((buf[3] << 8) | buf[2]);
            int16_t gz = (int16_t)((buf[5] << 8) | buf[4]);

            int16_t ax = (int16_t)((buf[7] << 8) | buf[6]);
            int16_t ay = (int16_t)((buf[9] << 8) | buf[8]);
            int16_t az = (int16_t)((buf[11] << 8) | buf[10]);

            if (s_ctx.gyro_raw) {
                s_ctx.gyro_raw->x = gx;
                s_ctx.gyro_raw->y = gy;
                s_ctx.gyro_raw->z = gz;
            }
            if (s_ctx.accel_raw) {
                s_ctx.accel_raw->x = ax;
                s_ctx.accel_raw->y = ay;
                s_ctx.accel_raw->z = az;
            }
            // Quy đổi mặc định (±2g -> 16384 LSB/g, ±2000 dps -> 16.4 LSB/dps)
            if (s_ctx.accel_g) {
                s_ctx.accel_g->x = ax / 16384.0f;
                s_ctx.accel_g->y = ay / 16384.0f;
                s_ctx.accel_g->z = az / 16384.0f;
            }
            if (s_ctx.gyro_dps) {
                s_ctx.gyro_dps->x = gx / 16.4f;
                s_ctx.gyro_dps->y = gy / 16.4f;
                s_ctx.gyro_dps->z = gz / 16.4f;
            }
            if (s_ctx.ready) {
                *(s_ctx.ready) = true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(BMI160_SAMPLE_PERIOD_MS));
    }
}

bool bmi160_start_task(bmi160_raw_data_t *accel_raw_out,
                       bmi160_raw_data_t *gyro_raw_out,
                       bmi160_vec3_t *accel_g_out,
                       bmi160_vec3_t *gyro_dps_out,
                       volatile bool *ready_flag) {
    s_ctx.accel_raw = accel_raw_out;
    s_ctx.gyro_raw  = gyro_raw_out;
    s_ctx.accel_g   = accel_g_out;
    s_ctx.gyro_dps  = gyro_dps_out;
    s_ctx.ready     = ready_flag;

    if (!bmi160_hw_init()) return false;

    xTaskCreatePinnedToCore(bmi160_reader_task, "bmi160_task", 3072, NULL, 8, NULL, 0);
    return true;
}