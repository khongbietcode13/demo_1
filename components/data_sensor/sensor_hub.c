#include "sensor_hub.h"

#include "bmi160.h"
#include "mic.h"
#include "esp_log.h"

static const char *TAG = "SENSOR_HUB";

esp_err_t sensor_hub_start(data_buffer_t *buf)
{
    if (buf == NULL ||
        !buf->initialized ||
        buf->imu_queue == NULL ||
        buf->audio_ring_buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Start microphone first */
    if (!mic_start_task(buf->audio_ring_buffer)) {
        ESP_LOGE(TAG, "Microphone initialization failed");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Microphone task started");

    /* Start BMI160 after microphone */
    if (!bmi160_start_task(buf->imu_queue)) {
        ESP_LOGE(TAG, "BMI160 initialization failed");
        mic_stop();
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "BMI160 task started");
    ESP_LOGI(TAG, "All sensor tasks started");

    return ESP_OK;
}

void sensor_hub_stop(void)
{
    mic_stop();
    bmi160_stop();

    ESP_LOGI(TAG, "All sensor tasks stopped");
}