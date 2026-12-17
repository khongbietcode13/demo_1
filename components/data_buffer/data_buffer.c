#include <string.h>

#include "data_buffer.h"
#include "esp_log.h"

static const char *TAG = "DATA_BUFFER";

esp_err_t data_buffer_init(data_buffer_t *buf)
{
    if (buf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(buf, 0, sizeof(*buf));

    /* Queue chứa mẫu BMI160 */
    buf->imu_queue = xQueueCreate(
        IMU_QUEUE_LENGTH,
        sizeof(bmi160_sample_t)
    );

    if (buf->imu_queue == NULL) {
        ESP_LOGE(TAG, "Cannot create IMU queue");
        goto fail;
    }

    /* Ring buffer chứa các block âm thanh */
    buf->audio_ring_buffer = xRingbufferCreate(
        AUDIO_RING_BUFFER_BYTES,
        RINGBUF_TYPE_NOSPLIT
    );

    if (buf->audio_ring_buffer == NULL) {
        ESP_LOGE(TAG, "Cannot create audio ring buffer");
        goto fail;
    }

    buf->initialized = true;

    ESP_LOGI(TAG,
             "Buffers initialized: IMU queue=%d, audio=%u bytes",
             IMU_QUEUE_LENGTH,
             (unsigned int)AUDIO_RING_BUFFER_BYTES);

    return ESP_OK;

fail:
    data_buffer_deinit(buf);
    return ESP_ERR_NO_MEM;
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

    buf->initialized = false;

    ESP_LOGI(TAG, "Buffers released");
}