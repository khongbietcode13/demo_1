#include <stdio.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"

#include "esp_log.h"
#include "esp_err.h"

#include "data_buffer.h"
#include "sensor_hub.h"
#include "bmi160.h"
#include "mic.h"
#include "audio_preprocess.h"
#include "imu_preprocess.h"

/* Tùy chọn mức độ in dữ liệu */
#define PRINT_FULL_MFCC       0   /* 1: in đủ 62x13 = 806 hệ số MFCC; 0: chỉ in khung đầu */
#define PRINT_FULL_IMU_WINDOW 0   /* 1: in thêm cửa sổ IMU 128x6 sau lọc & chuẩn hóa */

_Static_assert(MIC_BLOCK_SAMPLES == AUDIO_HOP_SIZE,
               "MIC_BLOCK_SAMPLES must equal AUDIO_HOP_SIZE (256)");

static const char *TAG = "MAIN_PRINT";

static data_buffer_t s_data_buffer = {0};

static float s_imu_window[IMU_WINDOW_SIZE][IMU_CHANNELS];
static float s_imu_features[IMU_FEATURES];
static audio_feature_window_t s_audio_window;

static void print_imu_features(const float features[IMU_FEATURES], int64_t ts_us)
{
    static const char *k_ch_names[IMU_CHANNELS] = {
        "ax", "ay", "az", "gx", "gy", "gz"
    };

    printf("\n=== IMU FEATURES READY (36 values, ts=%lld us) ===\n",
           (long long)ts_us);
    printf("ch   mean      std       min       max       rms       range\n");

    for (int c = 0; c < IMU_CHANNELS; c++) {
        const float *f = &features[c * 6];
        printf("%-3s %9.4f %9.4f %9.4f %9.4f %9.4f %9.4f\n",
               k_ch_names[c], f[0], f[1], f[2], f[3], f[4], f[5]);
    }
}

#if PRINT_FULL_IMU_WINDOW
static void print_imu_window(const float win[IMU_WINDOW_SIZE][IMU_CHANNELS])
{
    printf("--- IMU NORMALIZED WINDOW (%dx%d) ---\n",
           IMU_WINDOW_SIZE, IMU_CHANNELS);
    for (int i = 0; i < IMU_WINDOW_SIZE; i++) {
        printf("IMU[%03d]: %.4f, %.4f, %.4f, %.4f, %.4f, %.4f\n",
               i,
               win[i][0], win[i][1], win[i][2],
               win[i][3], win[i][4], win[i][5]);
        if ((i & 15) == 15) {
            vTaskDelay(1);
        }
    }
}
#endif

static void print_audio_mfcc(const audio_feature_window_t *win)
{
    printf("\n=== AUDIO MFCC READY (%dx%d=%d values, ts=[%lld .. %lld] us) ===\n",
           AUDIO_NUM_FRAMES, AUDIO_NUM_MFCC, AUDIO_FEATURE_SIZE,
           (long long)win->timestamp_start_us,
           (long long)win->timestamp_end_us);

#if PRINT_FULL_MFCC
    for (int f = 0; f < AUDIO_NUM_FRAMES; f++) {
        printf("MFCC[%02d]:", f);
        for (int c = 0; c < AUDIO_NUM_MFCC; c++) {
            printf(" %.4f", win->mfcc[f][c]);
        }
        printf("\n");
        if ((f & 7) == 7) {
            vTaskDelay(1);
        }
    }
#else
    printf("MFCC[00]:");
    for (int c = 0; c < AUDIO_NUM_MFCC; c++) {
        printf(" %.4f", win->mfcc[0][c]);
    }
    printf("\n");
#endif
}

void app_main(void)
{
    esp_err_t ret;

    ESP_LOGI(TAG, "Starting sensor processing & debug print in main");

    /* 1. Khởi tạo tiền xử lý Audio */
    ret = audio_preprocess_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Audio preprocessing init failed: %s",
                 esp_err_to_name(ret));
        return;
    }

    /* 2. Khởi tạo tiền xử lý IMU */
    imu_preprocess_init();

    /* 3. Tạo buffer dùng chung */
    ret = data_buffer_init(&s_data_buffer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Data buffer init failed: %s",
                 esp_err_to_name(ret));
        return;
    }

    /* 4. Khởi động INMP441 và BMI160 */
    ret = sensor_hub_start(&s_data_buffer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Sensor hub start failed: %s",
                 esp_err_to_name(ret));
        data_buffer_deinit(&s_data_buffer);
        return;
    }

    TickType_t wait_ticks = pdMS_TO_TICKS(10);
    if (wait_ticks == 0) {
        wait_ticks = 1;
    }

    TickType_t yield_interval = pdMS_TO_TICKS(100);
    if (yield_interval == 0) {
        yield_interval = 1;
    }

    TickType_t last_idle_tick = xTaskGetTickCount();

    ESP_LOGI(TAG, "System ready, printing preprocessed IMU & Audio values...");

    while (1) {
        /* Bước A: Rút hết mẫu IMU đang có trong queue */
        bmi160_sample_t imu_sample;
        while (xQueueReceive(s_data_buffer.imu_queue, &imu_sample, 0) == pdTRUE) {
            if (imu_preprocess_push(imu_sample.channels, s_imu_window)) {
                imu_extract_features(s_imu_window, s_imu_features);
                print_imu_features(s_imu_features, imu_sample.timestamp_us);
#if PRINT_FULL_IMU_WINDOW
                print_imu_window(s_imu_window);
#endif
            }
        }

        /* Bước B: Chờ tối đa 10 ms lấy 1 block audio */
        size_t item_size = 0;
        mic_audio_block_t *audio_block = (mic_audio_block_t *)xRingbufferReceive(
            s_data_buffer.audio_ring_buffer,
            &item_size,
            wait_ticks
        );

        if (audio_block != NULL) {
            if (item_size < sizeof(mic_audio_block_t)) {
                ESP_LOGW(TAG, "Invalid audio block size: %u", (unsigned int)item_size);
            } else {
                bool audio_window_ready = false;
                audio_status_t status = audio_preprocess_push_samples(
                    audio_block->samples,
                    MIC_BLOCK_SAMPLES,
                    audio_block->timestamp_us,
                    &audio_window_ready
                );

                if (status == AUDIO_OK && audio_window_ready) {
                    if (audio_preprocess_get_latest_window(&s_audio_window)) {
                        print_audio_mfcc(&s_audio_window);
                    }
                } else if (status == AUDIO_ERR_MIC_DISCONNECTED) {
                    /* audio_preprocess.c đã log cảnh báo mất mic và reset buffer */
                } else if (status != AUDIO_OK) {
                    ESP_LOGW(TAG, "Audio preprocessing error: %d", status);
                }
            }

            vRingbufferReturnItem(s_data_buffer.audio_ring_buffer, audio_block);

            if ((xTaskGetTickCount() - last_idle_tick) >= yield_interval) {
                vTaskDelay(1);
                last_idle_tick = xTaskGetTickCount();
            }
        } else {
            last_idle_tick = xTaskGetTickCount();
        }
    }
}