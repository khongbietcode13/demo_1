#include "mic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s.h"
#include "esp_log.h"

static const char *TAG = "MIC_INMP441";
#define I2S_PORT_NUM (I2S_NUM_0)

static int32_t *s_target_buf = NULL;
static uint16_t s_buf_len = 0;
static volatile bool *s_ready_flag = NULL;
static bool g_is_running = false;

static int32_t raw_i2s_dma[MIC_BUFFER_SIZE];

static void mic_reader_task(void *pvParameters) {
    size_t bytes_read = 0;

    while (1) {
        if (g_is_running && s_target_buf != NULL) {
            size_t to_read = s_buf_len * sizeof(int32_t);
            if (to_read > sizeof(raw_i2s_dma)) to_read = sizeof(raw_i2s_dma);

            if (i2s_read(I2S_PORT_NUM, raw_i2s_dma, to_read, &bytes_read, portMAX_DELAY) == ESP_OK && bytes_read > 0) {
                uint16_t samples = bytes_read / sizeof(int32_t);
                for (uint16_t i = 0; i < samples; i++) {
                    // INMP441 đặt 24-bit dữ liệu ở các bit cao của khung 32-bit -> dịch phải 8 bit
                    s_target_buf[i] = raw_i2s_dma[i] >> 8;
                }
                if (s_ready_flag) {
                    *s_ready_flag = true;
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

bool mic_start_task(int32_t *target_buf, uint16_t buf_len, volatile bool *ready_flag) {
    if (!target_buf || buf_len == 0) return false;

    s_target_buf = target_buf;
    s_buf_len    = buf_len;
    s_ready_flag = ready_flag;

    i2s_config_t i2s_config = {
        .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
        .sample_rate = MIC_SAMPLE_RATE,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_STAND_I2S,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
        .dma_buf_count = 4,
        .dma_buf_len = MIC_BUFFER_SIZE,
        .use_apll = false
    };

    i2s_pin_config_t pin_config = {
        .bck_io_num = MIC_I2S_BCK_PIN,
        .ws_io_num = MIC_I2S_WS_PIN,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = MIC_I2S_DATA_PIN
    };

    if (i2s_driver_install(I2S_PORT_NUM, &i2s_config, 0, NULL) != ESP_OK) return false;
    if (i2s_set_pin(I2S_PORT_NUM, &pin_config) != ESP_OK) return false;

    g_is_running = true;
    xTaskCreatePinnedToCore(mic_reader_task, "mic_task", 4096, NULL, 10, NULL, 1);

    ESP_LOGI(TAG, "Mic INMP441 dang chay ngam.");
    return true;
}

void mic_start(void) {
    if (!g_is_running) {
        i2s_start(I2S_PORT_NUM);
        g_is_running = true;
    }
}

void mic_stop(void) {
    if (g_is_running) {
        i2s_stop(I2S_PORT_NUM);
        g_is_running = false;
    }
}