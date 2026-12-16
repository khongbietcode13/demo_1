#include "bmi160.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "BMI160_I2C";
static i2c_master_bus_handle_t s_bus_handle;
static i2c_master_dev_handle_t s_dev_handle;
static QueueHandle_t s_sample_queue;

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    return i2c_master_transmit(s_dev_handle, data, sizeof(data), pdMS_TO_TICKS(50));
}

static esp_err_t read_reg(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev_handle, &reg, 1, data, len, pdMS_TO_TICKS(50));
}

static bool bmi160_hw_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = BMI160_I2C_PORT,
        .scl_io_num = BMI160_I2C_SCL_PIN,
        .sda_io_num = BMI160_I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    if (i2c_new_master_bus(&bus_cfg, &s_bus_handle) != ESP_OK) return false;

    const uint8_t addresses[] = {BMI160_ADDR_PRIMARY, BMI160_ADDR_SECONDARY};
    bool found = false;
    for (int i = 0; i < 2; i++) {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addresses[i],
            .scl_speed_hz = BMI160_I2C_FREQ_HZ,
        };
        if (i2c_master_bus_add_device(s_bus_handle, &cfg, &s_dev_handle) == ESP_OK) {
            uint8_t id = 0;
            if (read_reg(BMI160_REG_CHIP_ID, &id, 1) == ESP_OK && id == BMI160_CHIP_ID) {
                ESP_LOGI(TAG, "BMI160 found at 0x%02X", addresses[i]);
                found = true;
                break;
            }
            i2c_master_bus_rm_device(s_dev_handle);
            s_dev_handle = NULL;
        }
    }
    if (!found) return false;

    if (write_reg(BMI160_REG_CMD, BMI160_CMD_SOFT_RESET) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(15));
    if (write_reg(BMI160_REG_CMD, BMI160_CMD_ACCEL_NORMAL) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(10));
    if (write_reg(BMI160_REG_CMD, BMI160_CMD_GYRO_NORMAL) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(80));

    /* 50 Hz ODR; accelerometer +/-2g; gyroscope +/-2000 dps. */
    if (write_reg(BMI160_REG_ACC_CONF, 0x27) != ESP_OK) return false;
    if (write_reg(BMI160_REG_ACC_RANGE, 0x03) != ESP_OK) return false;
    if (write_reg(BMI160_REG_GYR_CONF, 0x27) != ESP_OK) return false;
    if (write_reg(BMI160_REG_GYR_RANGE, 0x00) != ESP_OK) return false;
    return true;
}

static void bmi160_reader_task(void *arg)
{
    uint8_t buf[12];
    while (1) {
        if (read_reg(BMI160_REG_GYR_DATA, buf, sizeof(buf)) == ESP_OK) {
            int16_t gx = (int16_t)((uint16_t)buf[1] << 8 | buf[0]);
            int16_t gy = (int16_t)((uint16_t)buf[3] << 8 | buf[2]);
            int16_t gz = (int16_t)((uint16_t)buf[5] << 8 | buf[4]);
            int16_t ax = (int16_t)((uint16_t)buf[7] << 8 | buf[6]);
            int16_t ay = (int16_t)((uint16_t)buf[9] << 8 | buf[8]);
            int16_t az = (int16_t)((uint16_t)buf[11] << 8 | buf[10]);

            bmi160_sample_t sample = {
                .timestamp_us = esp_timer_get_time(),
                .channels = {
                    ax / 16384.0f, ay / 16384.0f, az / 16384.0f,
                    gx / 16.4f, gy / 16.4f, gz / 16.4f
                }
            };
            if (xQueueSend(s_sample_queue, &sample, 0) != pdTRUE) {
                /* Queue full: drop newest sample rather than block the sensor task. */
            }
        }
        vTaskDelay(pdMS_TO_TICKS(BMI160_SAMPLE_PERIOD_MS));
    }
}

bool bmi160_start_task(QueueHandle_t sample_queue)
{
    if (sample_queue == NULL) return false;
    s_sample_queue = sample_queue;
    if (!bmi160_hw_init()) {
        ESP_LOGE(TAG, "BMI160 initialization failed");
        return false;
    }
    if (xTaskCreatePinnedToCore(bmi160_reader_task, "bmi160_task", 3072,
                                NULL, 8, NULL, 0) != pdPASS) return false;
    return true;
}
