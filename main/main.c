#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "esp_log.h"
#include "sensor_hub.h"
#include "audio_preprocess.h"
#include "imu_preprocess.h"

static const char *TAG = "MAIN";
static sensor_data_t s_sensors;
static float s_imu_window[IMU_WINDOW_SIZE][IMU_CHANNELS];
static float s_imu_features[IMU_FEATURES];
static float s_audio_features[AUDIO_FEATURE_SIZE];

void app_main(void)
{
    if (audio_preprocess_init() != ESP_OK) {
        ESP_LOGE(TAG, "Audio preprocessing init failed");
        return;
    }
    imu_preprocess_init();

    if (sensor_hub_start(&s_sensors) != ESP_OK) {
        ESP_LOGE(TAG, "Sensor hub init failed");
        return;
    }

    while (1) {
        bmi160_sample_t imu_sample;
        while (xQueueReceive(s_sensors.imu_queue, &imu_sample, 0) == pdTRUE) {
            if (imu_preprocess_push(imu_sample.channels, s_imu_window)) {
                imu_extract_features(s_imu_window, s_imu_features);
                ESP_LOGI(TAG, "IMU window ready: 36 features, timestamp=%lld us",
                         (long long)imu_sample.timestamp_us);
                /* Pass s_imu_features to the model input tensor here. */
            }
        }

        size_t item_size = 0;
        mic_audio_block_t *audio_block = (mic_audio_block_t *)
            xRingbufferReceive(s_sensors.audio_ring_buffer, &item_size, 0);
        if (audio_block != NULL) {
            bool audio_window_ready = false;
            audio_status_t status = audio_preprocess_push_samples(
                audio_block->samples, MIC_BLOCK_SAMPLES, &audio_window_ready);

            if (status == AUDIO_OK && audio_window_ready) {
                audio_preprocess_get_features(s_audio_features, AUDIO_FEATURE_SIZE);
                ESP_LOGI(TAG, "Audio window ready: %d MFCC, timestamp=%lld us",
                         AUDIO_FEATURE_SIZE, (long long)audio_block->timestamp_us);
                /* Pass s_audio_features to the model input tensor here. */
            } else if (status != AUDIO_OK) {
                ESP_LOGW(TAG, "Audio preprocessing status: %d", status);
            }
            vRingbufferReturnItem(s_sensors.audio_ring_buffer, audio_block);
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}
