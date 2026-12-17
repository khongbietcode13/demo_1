#include "mic.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "MIC_INMP441";

static RingbufHandle_t s_audio_ring_buffer = NULL;
static TaskHandle_t s_task_handle = NULL;
static volatile bool s_stop_requested = false;
static volatile bool s_task_running = false;
static bool s_driver_installed = false;

static mic_audio_block_t s_audio_block;

static TickType_t ms_to_ticks_min1(uint32_t ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);
    return (ticks == 0) ? 1 : ticks;
}

static void mic_i2s_deinit(void)
{
    if (s_driver_installed) {
        (void)i2s_stop(MIC_I2S_PORT);
        (void)i2s_driver_uninstall(MIC_I2S_PORT);
        s_driver_installed = false;
    }
}

static void mic_reader_task(void *arg)
{
    (void)arg;

    const TickType_t read_timeout_ticks = ms_to_ticks_min1(50);
    const TickType_t retry_delay_ticks = ms_to_ticks_min1(10);

    ESP_LOGI(TAG, "MIC reader task started");

    while (!s_stop_requested) {
        size_t bytes_read = 0;
        esp_err_t ret = i2s_read(
            MIC_I2S_PORT,
            s_audio_block.samples,
            sizeof(s_audio_block.samples),
            &bytes_read,
            read_timeout_ticks
        );

        if (s_stop_requested) {
            break;
        }

        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "i2s_read failed: %s", esp_err_to_name(ret));
            vTaskDelay(retry_delay_ticks);
            continue;
        }

        if (bytes_read == 0) {
            continue;
        }

        /* Gom đủ 1 block 256 mẫu, không xuất buffer thiếu */
        size_t count = bytes_read / sizeof(int32_t);
        if (count > MIC_BLOCK_SAMPLES) {
            count = MIC_BLOCK_SAMPLES;
        }

        while (count < MIC_BLOCK_SAMPLES && !s_stop_requested) {
            size_t more = 0;
            ret = i2s_read(
                MIC_I2S_PORT,
                &s_audio_block.samples[count],
                (MIC_BLOCK_SAMPLES - count) * sizeof(int32_t),
                &more,
                read_timeout_ticks
            );
            if (ret != ESP_OK || more == 0) {
                break;
            }
            size_t added = more / sizeof(int32_t);
            if (added > (MIC_BLOCK_SAMPLES - count)) {
                added = MIC_BLOCK_SAMPLES - count;
            }
            count += added;
        }

        if (s_stop_requested) {
            break;
        }

        if (count != MIC_BLOCK_SAMPLES) {
            if (ret != ESP_OK) {
                vTaskDelay(retry_delay_ticks);
            }
            continue;
        }

        s_audio_block.timestamp_us = esp_timer_get_time();

        if (xRingbufferSend(s_audio_ring_buffer,
                            &s_audio_block,
                            sizeof(s_audio_block),
                            0) != pdTRUE) {
            ESP_LOGW(TAG, "Audio ring buffer full; dropping one I2S block");
        }
    }

    ESP_LOGI(TAG, "MIC reader task stopped");
    s_task_handle = NULL;
    s_task_running = false;
    vTaskDelete(NULL);
}

bool mic_start_task(RingbufHandle_t audio_ring_buffer)
{
    if (audio_ring_buffer == NULL) {
        ESP_LOGE(TAG, "Audio ring buffer is NULL");
        return false;
    }

    if (s_task_running || s_driver_installed) {
        ESP_LOGW(TAG, "Microphone task already running");
        return false;
    }

    i2s_config_t config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = MIC_SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 4,
        .dma_buf_len = MIC_BLOCK_SAMPLES,
        .use_apll = false,
        .tx_desc_auto_clear = false,
        .fixed_mclk = 0,
    };

    i2s_pin_config_t pins = {
        .bck_io_num = MIC_I2S_BCK_PIN,
        .ws_io_num = MIC_I2S_WS_PIN,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = MIC_I2S_DATA_PIN,
    };

    esp_err_t ret = i2s_driver_install(MIC_I2S_PORT, &config, 0, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2s_driver_install failed: %s", esp_err_to_name(ret));
        return false;
    }
    s_driver_installed = true;

    ret = i2s_set_pin(MIC_I2S_PORT, &pins);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2s_set_pin failed: %s", esp_err_to_name(ret));
        mic_i2s_deinit();
        return false;
    }

    (void)i2s_zero_dma_buffer(MIC_I2S_PORT);

    s_audio_ring_buffer = audio_ring_buffer;
    s_stop_requested = false;
    s_task_running = true;

    BaseType_t task_ret = xTaskCreatePinnedToCore(
        mic_reader_task,
        "mic_task",
        4096,
        NULL,
        10,
        &s_task_handle,
        1
    );

    if (task_ret != pdPASS) {
        s_task_running = false;
        s_task_handle = NULL;
        s_audio_ring_buffer = NULL;
        mic_i2s_deinit();
        ESP_LOGE(TAG, "Create MIC task failed");
        return false;
    }

    ESP_LOGI(TAG, "I2S microphone started: 16 kHz, raw 32-bit blocks of %d samples",
             MIC_BLOCK_SAMPLES);
    return true;
}

void mic_start(void)
{
    if (!s_driver_installed || !s_task_running || s_stop_requested) {
        ESP_LOGW(TAG, "I2S microphone is not initialized; call mic_start_task() first");
    }
}

void mic_stop(void)
{
    if (!s_task_running && !s_driver_installed) {
        return;
    }

    s_stop_requested = true;

    TickType_t poll_ticks = ms_to_ticks_min1(5);
    TickType_t timeout_ticks = ms_to_ticks_min1(500);
    TickType_t waited_ticks = 0;

    while (s_task_running && waited_ticks < timeout_ticks) {
        vTaskDelay(poll_ticks);
        waited_ticks += poll_ticks;
    }

    if (s_task_running) {
        ESP_LOGW(TAG, "MIC task did not stop within timeout");
        return;
    }

    mic_i2s_deinit();
    s_audio_ring_buffer = NULL;
    s_stop_requested = false;

    ESP_LOGI(TAG, "I2S microphone stopped");
}