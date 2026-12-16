#include "sensor_hub.h"
#include "esp_log.h"

static const char *TAG = "SENSOR_HUB";

esp_err_t sensor_hub_start(sensor_data_t *data)
{
    if (data == NULL) return ESP_ERR_INVALID_ARG;

    data->imu_queue = xQueueCreate(IMU_QUEUE_LENGTH, sizeof(bmi160_sample_t));
    data->audio_ring_buffer = xRingbufferCreate(AUDIO_RING_BUFFER_BYTES, RINGBUF_TYPE_NOSPLIT);
    if (data->imu_queue == NULL || data->audio_ring_buffer == NULL) {
        ESP_LOGE(TAG, "Cannot create sensor buffers");
        return ESP_ERR_NO_MEM;
    }

    if (!mic_start_task(data->audio_ring_buffer)) {
        ESP_LOGE(TAG, "Microphone initialization failed");
        return ESP_FAIL;
    }
    if (!bmi160_start_task(data->imu_queue)) {
        ESP_LOGE(TAG, "BMI160 initialization failed");
        mic_stop();
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Sensor queues and tasks started");
    return ESP_OK;
}
