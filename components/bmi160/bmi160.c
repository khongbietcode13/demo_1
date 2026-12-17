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
static TaskHandle_t s_task_handle = NULL;
static volatile bool s_stop_requested = false;
static volatile bool s_task_running = false;

/* Lam tron len + 1 tick de dam bao vTaskDelay ngu it nhat du ms */
static TickType_t ms_to_ticks_min_delay(uint32_t ms)
{
    if (ms == 0) {
        return 0;
    }
    uint64_t ticks = ((uint64_t)ms * (uint64_t)configTICK_RATE_HZ + 999ULL) / 1000ULL;
    return (TickType_t)(ticks + 1ULL);
}

/* Giai phong tai nguyen I2C */
static void bmi160_hw_deinit(void)
{
    if (s_dev_handle != NULL) {
        (void)i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    if (s_bus_handle != NULL) {
        (void)i2c_del_master_bus(s_bus_handle);
        s_bus_handle = NULL;
    }
}

/* Ghi 1 byte vao thanh ghi BMI160 */
static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        s_dev_handle,
        data,
        sizeof(data),
        BMI160_I2C_TIMEOUT_MS
    );
}

/* Doc du lieu tu thanh ghi BMI160 */
static esp_err_t read_reg(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(
        s_dev_handle,
        &reg,
        1,
        data,
        len,
        BMI160_I2C_TIMEOUT_MS
    );
}

/* Ghi thanh ghi va in loi cu the neu that bai */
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

/* Khoi tao phan cung BMI160 */
static bool bmi160_hw_init(void)
{
    ESP_LOGI(TAG, "========== BMI160 INITIALIZATION ==========");

    /* Buoc 1: Khoi tao I2C bus (nen co them tro keo len ngoai 2.2-4.7 kOhm) */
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

    /* Cho bus I2C va nguon BMI160 on dinh */
    vTaskDelay(ms_to_ticks_min_delay(20));

    /* Buoc 2: Tim BMI160 tai dia chi 0x68 hoac 0x69 */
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

        /* Thu doc CHIP_ID (thanh ghi 0x00) toi da 3 lan */
        uint8_t chip_id = 0x00;
        for (int attempt = 0; attempt < 3; attempt++) {
            vTaskDelay(ms_to_ticks_min_delay(10));
            ret = read_reg(BMI160_REG_CHIP_ID, &chip_id, 1);

            if (ret == ESP_OK) {
                ESP_LOGI(TAG,
                         "Address=0x%02X, try=%d, CHIP_ID=0x%02X",
                         address,
                         attempt + 1,
                         chip_id);
                if (chip_id == BMI160_CHIP_ID) {
                    break;
                }
            } else {
                ESP_LOGW(TAG,
                         "Read CHIP_ID at 0x%02X failed (try=%d): %s",
                         address,
                         attempt + 1,
                         esp_err_to_name(ret));
            }
        }

        if (ret == ESP_OK && chip_id == BMI160_CHIP_ID) {
            ESP_LOGI(TAG,
                     "BMI160 detected successfully at 0x%02X",
                     address);
            found = true;
            break;
        }

        /* Khong dung chip hoac khong doc duoc: bo device nay */
        (void)i2c_master_bus_rm_device(s_dev_handle);
        s_dev_handle = NULL;
    }

    if (!found) {
        ESP_LOGE(TAG,
                 "BMI160 not found at either 0x68 or 0x69");
        goto fail;
    }

    /* Buoc 3: Reset BMI160 */
    ESP_LOGI(TAG, "Sending soft reset...");

    if (!write_reg_checked(
            "SOFT_RESET",
            BMI160_REG_CMD,
            BMI160_CMD_SOFT_RESET)) {
        goto fail;
    }

    vTaskDelay(ms_to_ticks_min_delay(15));

    /* Buoc 4: Bat accelerometer */
    ESP_LOGI(TAG, "Enabling accelerometer...");

    if (!write_reg_checked(
            "ACCEL_NORMAL",
            BMI160_REG_CMD,
            BMI160_CMD_ACCEL_NORMAL)) {
        goto fail;
    }

    vTaskDelay(ms_to_ticks_min_delay(10));

    /* Buoc 5: Bat gyroscope */
    ESP_LOGI(TAG, "Enabling gyroscope...");

    if (!write_reg_checked(
            "GYRO_NORMAL",
            BMI160_REG_CMD,
            BMI160_CMD_GYRO_NORMAL)) {
        goto fail;
    }

    vTaskDelay(ms_to_ticks_min_delay(85));

    /* Buoc 6: Cau hinh accelerometer (50 Hz, normal BWP, +-2g) */
    ESP_LOGI(TAG, "Configuring accelerometer...");

    if (!write_reg_checked(
            "ACC_CONF",
            BMI160_REG_ACC_CONF,
            0x27)) {
        goto fail;
    }

    if (!write_reg_checked(
            "ACC_RANGE",
            BMI160_REG_ACC_RANGE,
            0x03)) {
        goto fail;
    }

    /* Buoc 7: Cau hinh gyroscope (50 Hz, normal BWP, +-2000 dps) */
    ESP_LOGI(TAG, "Configuring gyroscope...");

    if (!write_reg_checked(
            "GYR_CONF",
            BMI160_REG_GYR_CONF,
            0x27)) {
        goto fail;
    }

    if (!write_reg_checked(
            "GYR_RANGE",
            BMI160_REG_GYR_RANGE,
            0x00)) {
        goto fail;
    }

    ESP_LOGI(TAG, "========== BMI160 INIT SUCCESS ==========");

    return true;

fail:
    bmi160_hw_deinit();
    return false;
}

/* Task doc du lieu cam bien */
static void bmi160_reader_task(void *arg)
{
    (void)arg;
    uint8_t buf[12];
    const float accel_scale = BMI160_GRAVITY_MPS2 / BMI160_ACCEL_LSB_PER_G;

    TickType_t period_ticks = pdMS_TO_TICKS(BMI160_SAMPLE_PERIOD_MS);
    if (period_ticks == 0) {
        period_ticks = 1;
    }
    TickType_t last_wake_time = xTaskGetTickCount();

    ESP_LOGI(TAG, "BMI160 reader task started");

    while (!s_stop_requested) {
        esp_err_t ret = read_reg(
            BMI160_REG_GYR_DATA,
            buf,
            sizeof(buf)
        );

        if (s_stop_requested) {
            break;
        }

        if (ret == ESP_OK) {
            /* Gyroscope */
            int16_t gx = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
            int16_t gy = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
            int16_t gz = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);

            /* Accelerometer */
            int16_t ax = (int16_t)(((uint16_t)buf[7] << 8) | buf[6]);
            int16_t ay = (int16_t)(((uint16_t)buf[9] << 8) | buf[8]);
            int16_t az = (int16_t)(((uint16_t)buf[11] << 8) | buf[10]);

            /* Chuyen doi raw sang don vi vat ly (accel: m/s^2, gyro: dps) */
            bmi160_sample_t sample = {
                .timestamp_us = esp_timer_get_time(),
                .channels = {
                    ax * accel_scale,
                    ay * accel_scale,
                    az * accel_scale,
                    gx / BMI160_GYRO_LSB_PER_DPS,
                    gy / BMI160_GYRO_LSB_PER_DPS,
                    gz / BMI160_GYRO_LSB_PER_DPS
                }
            };

            /* Gui du lieu vao queue */
            if (xQueueSend(s_sample_queue, &sample, 0) != pdTRUE) {
                ESP_LOGW(TAG, "Sample queue full, dropping sample");
            }
        } else {
            ESP_LOGW(TAG,
                     "Read sensor data failed: %s",
                     esp_err_to_name(ret));
        }

        vTaskDelayUntil(&last_wake_time, period_ticks);
    }

    ESP_LOGI(TAG, "BMI160 reader task stopped");
    s_task_handle = NULL;
    s_task_running = false;
    vTaskDelete(NULL);
}

/* Ham khoi chay BMI160 */
bool bmi160_start_task(QueueHandle_t sample_queue)
{
    if (sample_queue == NULL) {
        ESP_LOGE(TAG, "Sample queue is NULL");
        return false;
    }

    if (s_task_running) {
        ESP_LOGW(TAG, "BMI160 task already running");
        return false;
    }

    s_sample_queue = sample_queue;

    /* Khoi tao BMI160 */
    if (!bmi160_hw_init()) {
        s_sample_queue = NULL;
        ESP_LOGE(TAG, "BMI160 hardware initialization failed");
        return false;
    }

    s_stop_requested = false;
    s_task_running = true;

    /* Tao FreeRTOS task */
    BaseType_t task_ret = xTaskCreatePinnedToCore(
        bmi160_reader_task,
        "bmi160_task",
        3072,
        NULL,
        8,
        &s_task_handle,
        0
    );

    if (task_ret != pdPASS) {
        s_task_running = false;
        s_task_handle = NULL;
        s_sample_queue = NULL;
        bmi160_hw_deinit();
        ESP_LOGE(TAG, "Create BMI160 task failed");
        return false;
    }

    ESP_LOGI(TAG, "BMI160 task created successfully");

    return true;
}

/* Dung task BMI160 va giai phong I2C */
void bmi160_stop(void)
{
    if (!s_task_running && s_bus_handle == NULL && s_dev_handle == NULL) {
        return;
    }

    s_stop_requested = true;

    /* Ep toi thieu 1 tick de khong bi vTaskDelay(0) khi CONFIG_FREERTOS_HZ = 100 */
    TickType_t poll_ticks = pdMS_TO_TICKS(5);
    if (poll_ticks == 0) {
        poll_ticks = 1;
    }

    TickType_t timeout_ticks = pdMS_TO_TICKS(500);
    if (timeout_ticks == 0) {
        timeout_ticks = 1;
    }

    TickType_t waited_ticks = 0;
    while (s_task_running && waited_ticks < timeout_ticks) {
        vTaskDelay(poll_ticks);
        waited_ticks += poll_ticks;
    }

    if (s_task_running) {
        ESP_LOGW(TAG, "BMI160 task did not stop within timeout");
        return;
    }

    bmi160_hw_deinit();
    s_sample_queue = NULL;
    s_stop_requested = false;

    ESP_LOGI(TAG, "BMI160 stopped");
}