#include "data_buffer.h"
#include "esp_log.h"

static const char *TAG = "DATA_BUFFER";

esp_err_t data_buffer_init(data_buffer_t *buf)
{
    if (buf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    buf->imu_queue = xQueueCreate(IMU_QUEUE_LENGTH, sizeof(bmi160_sample_t));
    buf->audio_ring_buffer = xRingbufferCreate(AUDIO_RING_BUFFER_BYTES, RINGBUF_TYPE_NOSPLIT);

    if (buf->imu_queue == NULL || buf->audio_ring_buffer == NULL) {
        ESP_LOGE(TAG, "Cannot create sensor buffers");
        data_buffer_deinit(buf);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Data buffers initialized (IMU queue=%d, Audio ring=%u bytes)",
             IMU_QUEUE_LENGTH, (unsigned)AUDIO_RING_BUFFER_BYTES);
    return ESP_OK;
}

void data_buffer_deinit(data_buffer_t *buf)
{
    if (buf == NULL) {
        return;
    }

    if (buf->imu_queue != NULL) {
        vQueueDelete(buf->imu_queue);
        buf->imu_queue = NULL;
    }

    if (buf->audio_ring_buffer != NULL) {
        vRingbufferDelete(buf->audio_ring_buffer);
        buf->audio_ring_buffer = NULL;
    }
}