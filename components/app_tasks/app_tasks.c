#include "app_tasks.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_log.h"
#include "audio_preprocess.h"
#include "imu_preprocess.h"

static const char *TAG = "APP_TASKS";

static data_buffer_t *s_buf = NULL;
static float s_imu_window[IMU_WINDOW_SIZE][IMU_CHANNELS];
static float s_imu_features[IMU_FEATURES];
static float s_audio_features[AUDIO_FEATURE_SIZE];

static void preprocess_and_infer_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Preprocess task started");

    while (1) {
        bmi160_sample_t imu_sample;
        while (xQueueReceive(s_buf->imu_queue, &imu_sample, 0) == pdTRUE) {
            if (imu_preprocess_push(imu_sample.channels, s_imu_window)) {
                imu_extract_features(s_imu_window, s_imu_features);
                ESP_LOGI(TAG, "IMU window ready: %d features, timestamp=%lld us",
                         IMU_FEATURES, (long long)imu_sample.timestamp_us);
            }
        }

        size_t item_size = 0;
        mic_audio_block_t *audio_block = (mic_audio_block_t *)
            xRingbufferReceive(s_buf->audio_ring_buffer, &item_size, 0);

        if (audio_block != NULL) {
            bool audio_window_ready = false;
            audio_status_t status = audio_preprocess_push_samples(
                audio_block->samples, MIC_BLOCK_SAMPLES, &audio_window_ready);

            if (status == AUDIO_OK && audio_window_ready) {
                audio_preprocess_get_features(s_audio_features, AUDIO_FEATURE_SIZE);
                ESP_LOGI(TAG, "Audio window ready: %d MFCC, timestamp=%lld us",
                         AUDIO_FEATURE_SIZE, (long long)audio_block->timestamp_us);
            } else if (status != AUDIO_OK) {
                ESP_LOGW(TAG, "Audio preprocessing status: %d", status);
            }

            vRingbufferReturnItem(s_buf->audio_ring_buffer, audio_block);
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

esp_err_t app_tasks_start(data_buffer_t *buf)
{
    if (buf == NULL || buf->imu_queue == NULL || buf->audio_ring_buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    s_buf = buf;

    BaseType_t ret = xTaskCreatePinnedToCore(
        preprocess_and_infer_task,
        "app_infer_task",
        6144,
        NULL,
        5,
        NULL,
        1
    );

    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create preprocess_and_infer_task");
        return ESP_FAIL;
    }

    return ESP_OK;
}