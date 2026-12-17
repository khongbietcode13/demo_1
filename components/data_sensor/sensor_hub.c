#include "sensor_hub.h"
#include "bmi160.h"
#include "mic.h"
#include "esp_log.h"

static const char *TAG = "SENSOR_HUB";

esp_err_t sensor_hub_start(data_buffer_t *buf)
{
    if (buf == NULL || buf->imu_queue == NULL || buf->audio_ring_buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!mic_start_task(buf->audio_ring_buffer)) {
        ESP_LOGE(TAG, "Microphone initialization failed");
        return ESP_FAIL;
    }

    if (!bmi160_start_task(buf->imu_queue)) {
        ESP_LOGE(TAG, "BMI160 initialization failed");
        mic_stop();
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Sensor tasks started");
    return ESP_OK;
}