#include "esp_log.h"
#include "data_buffer.h"
#include "sensor_hub.h"
#include "audio_preprocess.h"
#include "imu_preprocess.h"
#include "app_tasks.h"

static const char *TAG = "MAIN";
static data_buffer_t s_data_buffer;

void app_main(void)
{
    if (audio_preprocess_init() != ESP_OK) {
        ESP_LOGE(TAG, "Audio preprocessing init failed");
        return;
    }
    imu_preprocess_init();

    if (data_buffer_init(&s_data_buffer) != ESP_OK) {
        ESP_LOGE(TAG, "Data buffer init failed");
        return;
    }

    if (sensor_hub_start(&s_data_buffer) != ESP_OK) {
        ESP_LOGE(TAG, "Sensor hub init failed");
        return;
    }

    if (app_tasks_start(&s_data_buffer) != ESP_OK) {
        ESP_LOGE(TAG, "App tasks start failed");
        return;
    }

    ESP_LOGI(TAG, "System initialized successfully");
}