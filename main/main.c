#include "esp_log.h"
#include "esp_err.h"

#include "data_buffer.h"
#include "sensor_hub.h"
#include "audio_preprocess.h"
#include "imu_preprocess.h"
#include "app_tasks.h"

static const char *TAG = "MAIN";

static data_buffer_t s_data_buffer = {0};

void app_main(void)
{
    esp_err_t ret;

    ESP_LOGI(TAG, "Starting sensor processing system");

    /* 1. Initialize audio preprocessing */
    ret = audio_preprocess_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Audio preprocessing init failed: %s",
                 esp_err_to_name(ret));
        return;
    }

    /* 2. Initialize IMU preprocessing */
    imu_preprocess_init();

    /* 3. Create shared buffers */
    ret = data_buffer_init(&s_data_buffer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Data buffer init failed: %s",
                 esp_err_to_name(ret));
        return;
    }

    /* 4. Start BMI160 and microphone */
    ret = sensor_hub_start(&s_data_buffer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Sensor hub start failed: %s",
                 esp_err_to_name(ret));
        data_buffer_deinit(&s_data_buffer);
        return;
    }

    /* 5. Start preprocessing tasks */
    ret = app_tasks_start(&s_data_buffer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "App tasks start failed: %s",
                 esp_err_to_name(ret));
        /* Phải dừng sensor task trước khi giải phóng buffer dùng chung */
        sensor_hub_stop();
        data_buffer_deinit(&s_data_buffer);
        return;
    }

    ESP_LOGI(TAG, "System initialized successfully");
}