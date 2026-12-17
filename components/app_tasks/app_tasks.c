#include "app_tasks.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"

#include "esp_log.h"

#include "bmi160.h"
#include "mic.h"
#include "audio_preprocess.h"
#include "imu_preprocess.h"

/* Đảm bảo kích thước block âm thanh khớp với HOP_SIZE của Audio DSP */
_Static_assert(MIC_BLOCK_SAMPLES == AUDIO_HOP_SIZE,
               "MIC_BLOCK_SAMPLES must equal AUDIO_HOP_SIZE (256)");

static const char *TAG = "APP_TASKS";

static data_buffer_t *s_buf = NULL;
static TaskHandle_t s_task_handle = NULL;

static float s_imu_window[IMU_WINDOW_SIZE][IMU_CHANNELS];
static float s_imu_features[IMU_FEATURES];

static audio_feature_window_t s_audio_window;

static void preprocess_task(void *arg)
{
    (void)arg;

    /* Ép tối thiểu 1 tick để không bị làm tròn thành 0 khi CONFIG_FREERTOS_HZ = 100 */
    TickType_t wait_ticks = pdMS_TO_TICKS(10);
    if (wait_ticks == 0) {
        wait_ticks = 1;
    }

    TickType_t yield_interval = pdMS_TO_TICKS(100);
    if (yield_interval == 0) {
        yield_interval = 1;
    }

    TickType_t last_idle_tick = xTaskGetTickCount();

    ESP_LOGI(TAG, "Preprocessing task started");

    while (1) {
        /* 1. Xử lý hết các mẫu IMU đang có trong queue */
        bmi160_sample_t imu_sample;

        while (xQueueReceive(
                   s_buf->imu_queue,
                   &imu_sample,
                   0
               ) == pdTRUE) {

            if (imu_preprocess_push(
                    imu_sample.channels,
                    s_imu_window)) {

                imu_extract_features(
                    s_imu_window,
                    s_imu_features
                );

                ESP_LOGI(
                    TAG,
                    "IMU feature window ready: %d features, ts=%lld us",
                    IMU_FEATURES,
                    (long long)imu_sample.timestamp_us
                );

                /*
                 * TODO: Chuyển s_imu_features + timestamp sang ai_inference / fusion.
                 */
            }
        }

        /* 2. Block tối đa 10 ms chờ audio (nhường CPU cho IDLE1 khi rảnh) */
        size_t item_size = 0;

        mic_audio_block_t *audio_block =
            (mic_audio_block_t *)xRingbufferReceive(
                s_buf->audio_ring_buffer,
                &item_size,
                wait_ticks
            );

        if (audio_block != NULL) {
            if (item_size < sizeof(mic_audio_block_t)) {
                ESP_LOGW(TAG, "Invalid audio block size: %u",
                         (unsigned int)item_size);
            } else {
                bool audio_window_ready = false;

                audio_status_t status =
                    audio_preprocess_push_samples(
                        audio_block->samples,
                        MIC_BLOCK_SAMPLES,
                        audio_block->timestamp_us,
                        &audio_window_ready
                    );

                if (status == AUDIO_OK && audio_window_ready) {
                    if (audio_preprocess_get_latest_window(&s_audio_window)) {
                        /*
                         * Sau khi lấy bản chụp s_audio_window, có thể vừa đọc float
                         * s_audio_window.mfcc vừa gọi audio_preprocess_quantize_window()
                         * mà không bị mất cửa sổ hay data race:
                         *
                         * esp_err_t q_ret = audio_preprocess_quantize_window(
                         *     &s_audio_window, s_audio_q,
                         *     MFCC_MEAN, MFCC_STD, MIC_IN_SCALE, MIC_IN_ZP);
                         */
                        ESP_LOGI(
                            TAG,
                            "Audio feature window ready: %d values, ts=[%lld .. %lld] us",
                            AUDIO_FEATURE_SIZE,
                            (long long)s_audio_window.timestamp_start_us,
                            (long long)s_audio_window.timestamp_end_us
                        );
                    }
                } else if (status == AUDIO_ERR_MIC_DISCONNECTED) {
                    /* audio_preprocess.c đã log cảnh báo mất mic và reset buffer */
                } else if (status != AUDIO_OK) {
                    ESP_LOGW(TAG,
                             "Audio preprocessing error: %d",
                             status);
                }
            }

            vRingbufferReturnItem(
                s_buf->audio_ring_buffer,
                audio_block
            );

            /* Phòng trường hợp buffer đầy liên tục khiến task không bao giờ block */
            if ((xTaskGetTickCount() - last_idle_tick) >= yield_interval) {
                vTaskDelay(1);
                last_idle_tick = xTaskGetTickCount();
            }
        } else {
            /* xRingbufferReceive đã thực sự block chờ, IDLE1 đã có cơ hội chạy */
            last_idle_tick = xTaskGetTickCount();
        }
    }
}

esp_err_t app_tasks_start(data_buffer_t *buf)
{
    if (buf == NULL ||
        !buf->initialized ||
        buf->imu_queue == NULL ||
        buf->audio_ring_buffer == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_task_handle != NULL) {
        ESP_LOGW(TAG, "Preprocessing task already running");
        return ESP_ERR_INVALID_STATE;
    }

    s_buf = buf;

    BaseType_t ret = xTaskCreatePinnedToCore(
        preprocess_task,
        "preprocess_task",
        6144,
        NULL,
        5,
        &s_task_handle,
        1
    );

    if (ret != pdPASS) {
        s_buf = NULL;
        s_task_handle = NULL;

        ESP_LOGE(TAG, "Cannot create preprocessing task");

        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Preprocessing task created");

    return ESP_OK;
}