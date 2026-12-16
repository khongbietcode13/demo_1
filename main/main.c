#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sensor_hub.h"
#include "audio_preprocess.h"

static const char *TAG = "MAIN";

// Hệ số lượng tử hóa đầu vào của mô hình TFLite/ESP-NN (thay bằng thông số thực tế từ model của bạn)
#define MODEL_AUDIO_INPUT_SCALE      0.035f
#define MODEL_AUDIO_INPUT_ZERO_POINT 0

static sensor_data_t s_sensor_data = {0};
static int8_t s_audio_input_tensor[AUDIO_FEATURE_SIZE];

void app_main(void) {
    ESP_LOGI(TAG, "Khởi động hệ thống thu thập & tiền xử lý đa cảm biến...");

    if (audio_preprocess_init() != ESP_OK) {
        ESP_LOGE(TAG, "Lỗi khởi tạo Audio Preprocess!");
        return;
    }

    if (SENSOR_INIT(&s_sensor_data) != ESP_OK) {
        ESP_LOGE(TAG, "Lỗi khởi tạo Sensor Hub!");
        return;
    }

    while (1) {
        // 1. Xử lý khối 256 mẫu âm thanh khi micro báo sẵn sàng
        if (s_sensor_data.mic_ready) {
            s_sensor_data.mic_ready = false;

            bool window_ready = false;
            audio_status_t status = audio_preprocess_push_samples(
                s_sensor_data.mic_buffer,
                MIC_BUFFER_SIZE,
                &window_ready
            );

            if (status == AUDIO_ERR_MIC_DISCONNECTED) {
                ESP_LOGW(TAG, "Cảnh báo: Không có tín hiệu từ Micro!");
            } else if (status == AUDIO_OK && window_ready) {
                audio_preprocess_quantize(
                    s_audio_input_tensor,
                    MODEL_AUDIO_INPUT_SCALE,
                    MODEL_AUDIO_INPUT_ZERO_POINT
                );
                ESP_LOGI(TAG, "Đã trích xuất & lượng tử hóa xong tensor MFCC [62x13] (806 bytes)");
                // TODO: Đưa s_audio_input_tensor vào hàm suy luận mạng nơ-ron ESP-NN tại đây
            }
        }

        // 2. Xử lý dữ liệu IMU BMI160 (100Hz)
        if (s_sensor_data.bmi_ready) {
            s_sensor_data.bmi_ready = false;
            // TODO: Đẩy s_sensor_data.bmi_data vào bộ đệm imu_preprocess
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}