#include "mic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "MIC_INMP441";
#define I2S_PORT_NUM I2S_NUM_0
static RingbufHandle_t s_audio_ring_buffer;
static volatile bool s_running;
static int32_t s_i2s_raw[MIC_BLOCK_SAMPLES];

static void mic_reader_task(void *arg)
{
    while (1) {
        if (!s_running) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        size_t bytes_read = 0;
        esp_err_t ret = i2s_read(I2S_PORT_NUM, s_i2s_raw, sizeof(s_i2s_raw),
                                 &bytes_read, pdMS_TO_TICKS(100));
        if (ret != ESP_OK || bytes_read == 0) continue;

        /* Accumulate a complete block; do not publish partially-filled buffers. */
        size_t count = bytes_read / sizeof(int32_t);
        while (count < MIC_BLOCK_SAMPLES) {
            size_t more = 0;
            ret = i2s_read(I2S_PORT_NUM, &s_i2s_raw[count],
                           (MIC_BLOCK_SAMPLES - count) * sizeof(int32_t),
                           &more, pdMS_TO_TICKS(100));
            if (ret != ESP_OK || more == 0) break;
            count += more / sizeof(int32_t);
        }
        if (count != MIC_BLOCK_SAMPLES) continue;

        mic_audio_block_t block;
        block.timestamp_us = esp_timer_get_time();
        for (int i = 0; i < MIC_BLOCK_SAMPLES; i++) {
            /* INMP441 24-bit sample is left-aligned in a 32-bit I2S slot. */
            block.samples[i] = (int16_t)(s_i2s_raw[i] >> 16);
        }

        if (xRingbufferSend(s_audio_ring_buffer, &block, sizeof(block), 0) != pdTRUE) {
            ESP_LOGW(TAG, "Audio ring buffer full; dropping one PCM block");
        }
    }
}

bool mic_start_task(RingbufHandle_t audio_ring_buffer)
{
    if (audio_ring_buffer == NULL) return false;
    s_audio_ring_buffer = audio_ring_buffer;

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
    };
    i2s_pin_config_t pins = {
        .bck_io_num = MIC_I2S_BCK_PIN,
        .ws_io_num = MIC_I2S_WS_PIN,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = MIC_I2S_DATA_PIN,
    };

    if (i2s_driver_install(I2S_PORT_NUM, &config, 0, NULL) != ESP_OK) return false;
    if (i2s_set_pin(I2S_PORT_NUM, &pins) != ESP_OK) {
        i2s_driver_uninstall(I2S_PORT_NUM);
        return false;
    }
    s_running = true;
    if (xTaskCreatePinnedToCore(mic_reader_task, "mic_task", 4096,
                                NULL, 10, NULL, 1) != pdPASS) {
        s_running = false;
        i2s_driver_uninstall(I2S_PORT_NUM);
        return false;
    }
    ESP_LOGI(TAG, "I2S microphone started: 16 kHz, PCM16 blocks of 256 samples");
    return true;
}

void mic_start(void)
{
    if (!s_running) {
        i2s_start(I2S_PORT_NUM);
        s_running = true;
    }
}

void mic_stop(void)
{
    if (s_running) {
        s_running = false;
        i2s_stop(I2S_PORT_NUM);
    }
}
