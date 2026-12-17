
#include "bmi160.h"

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_err.h"

static const char *TAG = "BMI160_I2C";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static i2c_master_dev_handle_t s_dev_handle = NULL;
static QueueHandle_t s_sample_queue = NULL;


/* Ghi 1 byte vào thanh ghi BMI160 */
static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        s_dev_handle,
        data,
        sizeof(data),
        pdMS_TO_TICKS(100)
    );
}


/* Đọc dữ liệu từ thanh ghi BMI160 */
static esp_err_t read_reg(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(
        s_dev_handle,
        &reg,
        1,
        data,
        len,
        pdMS_TO_TICKS(100)
    );
}


/* Ghi thanh ghi và in lỗi cụ thể nếu thất bại */
static bool write_reg_checked(const char *name, uint8_t reg, uint8_t value)
{
    esp_err_t ret = write_reg(reg, value);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG,
                 "Write %s failed: %s (reg=0x%02X, value=0x%02X)",
                 name,
                 esp_err_to_name(ret),
                 reg,
                 value);
        return false;
    }

    ESP_LOGI(TAG, "Write %s OK", name);
    return true;
}


/* Khởi tạo phần cứng BMI160 */
static bool bmi160_hw_init(void)
{
    ESP_LOGI(TAG, "========== BMI160 INITIALIZATION ==========");

    /* Bước 1: Khởi tạo I2C bus */
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = BMI160_I2C_PORT,
        .scl_io_num = BMI160_I2C_SCL_PIN,
        .sda_io_num = BMI160_I2C_SDA_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &s_bus_handle);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG,
                 "Create I2C bus failed: %s",
                 esp_err_to_name(ret));
        return false;
    }

    ESP_LOGI(TAG,
             "I2C bus created: SDA=%d, SCL=%d, FREQ=%d",
             BMI160_I2C_SDA_PIN,
             BMI160_I2C_SCL_PIN,
             BMI160_I2C_FREQ_HZ);


    /* Bước 2: Tìm BMI160 tại địa chỉ 0x68 hoặc 0x69 */
    const uint8_t addresses[] = {
        BMI160_ADDR_PRIMARY,
        BMI160_ADDR_SECONDARY
    };

    bool found = false;

    for (int i = 0; i < 2; i++) {

        uint8_t address = addresses[i];

        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = address,
            .scl_speed_hz = BMI160_I2C_FREQ_HZ,
        };

        ESP_LOGI(TAG, "Checking I2C address 0x%02X...", address);

        ret = i2c_master_bus_add_device(
            s_bus_handle,
            &dev_cfg,
            &s_dev_handle
        );

        if (ret != ESP_OK) {
            ESP_LOGE(TAG,
                     "Add device 0x%02X failed: %s",
                     address,
                     esp_err_to_name(ret));
            continue;
        }

        /* Đọc CHIP_ID tại thanh ghi 0x00 */
        uint8_t chip_id = 0x00;

        ret = read_reg(BMI160_REG_CHIP_ID, &chip_id, 1);

        if (ret != ESP_OK) {
            ESP_LOGE(TAG,
                     "Read CHIP_ID at 0x%02X failed: %s",
                     address,
                     esp_err_to_name(ret));
        } else {
            ESP_LOGI(TAG,
                     "Address=0x%02X, CHIP_ID=0x%02X",
                     address,
                     chip_id);
        }

        if (ret == ESP_OK && chip_id == BMI160_CHIP_ID) {
            ESP_LOGI(TAG,
                     "BMI160 detected successfully at 0x%02X",
                     address);
            found = true;
            break;
        }

        /* Không đúng chip hoặc không đọc được: bỏ device này */
        i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    if (!found) {
        ESP_LOGE(TAG,
                 "BMI160 not found at either 0x68 or 0x69");
        return false;
    }


    /* Bước 3: Reset BMI160 */
    ESP_LOGI(TAG, "Sending soft reset...");

    if (!write_reg_checked(
            "SOFT_RESET",
            BMI160_REG_CMD,
            BMI160_CMD_SOFT_RESET)) {
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(15));


    /* Bước 4: Bật accelerometer */
    ESP_LOGI(TAG, "Enabling accelerometer...");

    if (!write_reg_checked(
            "ACCEL_NORMAL",
            BMI160_REG_CMD,
            BMI160_CMD_ACCEL_NORMAL)) {
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(10));


    /* Bước 5: Bật gyroscope */
    ESP_LOGI(TAG, "Enabling gyroscope...");

    if (!write_reg_checked(
            "GYRO_NORMAL",
            BMI160_REG_CMD,
            BMI160_CMD_GYRO_NORMAL)) {
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(80));


    /* Bước 6: Cấu hình accelerometer */
    ESP_LOGI(TAG, "Configuring accelerometer...");

    if (!write_reg_checked(
            "ACC_CONF",
            BMI160_REG_ACC_CONF,
            0x27)) {
        return false;
    }

    if (!write_reg_checked(
            "ACC_RANGE",
            BMI160_REG_ACC_RANGE,
            0x03)) {
        return false;
    }


    /* Bước 7: Cấu hình gyroscope */
    ESP_LOGI(TAG, "Configuring gyroscope...");

    if (!write_reg_checked(
            "GYR_CONF",
            BMI160_REG_GYR_CONF,
            0x27)) {
        return false;
    }

    if (!write_reg_checked(
            "GYR_RANGE",
            BMI160_REG_GYR_RANGE,
            0x00)) {
        return false;
    }

    ESP_LOGI(TAG, "========== BMI160 INIT SUCCESS ==========");

    return true;
}


/* Task đọc dữ liệu cảm biến */
static void bmi160_reader_task(void *arg)
{
    uint8_t buf[12];

    ESP_LOGI(TAG, "BMI160 reader task started");

    while (1) {

        esp_err_t ret = read_reg(
            BMI160_REG_GYR_DATA,
            buf,
            sizeof(buf)
        );

        if (ret == ESP_OK) {

            /* Gyroscope */
            int16_t gx = (int16_t)(
                ((uint16_t)buf[1] << 8) | buf[0]
            );

            int16_t gy = (int16_t)(
                ((uint16_t)buf[3] << 8) | buf[2]
            );

            int16_t gz = (int16_t)(
                ((uint16_t)buf[5] << 8) | buf[4]
            );

            /* Accelerometer */
            int16_t ax = (int16_t)(
                ((uint16_t)buf[7] << 8) | buf[6]
            );

            int16_t ay = (int16_t)(
                ((uint16_t)buf[9] << 8) | buf[8]
            );

            int16_t az = (int16_t)(
                ((uint16_t)buf[11] << 8) | buf[10]
            );


            /* Chuyển đổi dữ liệu raw sang đơn vị vật lý */
            bmi160_sample_t sample = {
                .timestamp_us = esp_timer_get_time(),

                .channels = {
                    ax / 16384.0f,
                    ay / 16384.0f,
                    az / 16384.0f,

                    gx / 16.4f,
                    gy / 16.4f,
                    gz / 16.4f
                }
            };


            /* Gửi dữ liệu vào queue */
            if (xQueueSend(s_sample_queue, &sample, 0) != pdTRUE) {
                ESP_LOGW(TAG, "Sample queue full, dropping sample");
            }

        } else {
            ESP_LOGW(TAG,
                     "Read sensor data failed: %s",
                     esp_err_to_name(ret));
        }

        vTaskDelay(pdMS_TO_TICKS(BMI160_SAMPLE_PERIOD_MS));
    }
}


/* Hàm khởi chạy BMI160 */
bool bmi160_start_task(QueueHandle_t sample_queue)
{
    if (sample_queue == NULL) {
        ESP_LOGE(TAG, "Sample queue is NULL");
        return false;
    }

    s_sample_queue = sample_queue;

    /* Khởi tạo BMI160 */
    if (!bmi160_hw_init()) {
        ESP_LOGE(TAG, "BMI160 hardware initialization failed");
        return false;
    }

    /* Tạo FreeRTOS task */
    BaseType_t task_ret = xTaskCreatePinnedToCore(
        bmi160_reader_task,
        "bmi160_task",
        3072,
        NULL,
        8,
        NULL,
        0
    );

    if (task_ret != pdPASS) {
        ESP_LOGE(TAG, "Create BMI160 task failed");
        return false;
    }

    ESP_LOGI(TAG, "BMI160 task created successfully");

    return true;
}
