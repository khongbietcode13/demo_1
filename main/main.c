#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sensor_hub.h"
#include "audio_preprocess.h"

void app_main(void)
{
    SENSOR_INIT(data);          // Đọc BMI160 + Mic thô tự động vào `data`
    audio_preprocess_init();    // Khởi tạo bộ tiền xử lý MFCC

    static AudioFeatureWindow_t audio_feat;
    static int8_t cnn_input_int8[AUDIO_FRAMES_PER_WINDOW * AUDIO_NUM_MFCC];

    while (1) {
        // Khi mic thu xong 1 hop (256 mẫu) -> đẩy vào chuỗi tiền xử lý
        if (data.mic_ready) {
            data.mic_ready = false;

            if (audio_preprocess_push_hop(data.mic_buf, &audio_feat)) {
                // Đã gom đủ ma trận MFCC [62 x 13] (~1s âm thanh)!
                if (!audio_preprocess_is_faulted()) {
                    audio_preprocess_quantize(&audio_feat, cnn_input_int8);
                    // Đưa audio_feat.mfcc_window hoặc cnn_input_int8 vào CNN / Fusion ở đây
                }
            }
        }

        if (data.bmi_ready) {
            data.bmi_ready = false;
            // Tiền xử lý dữ liệu IMU (data.accel_g, data.gyro_dps)
        }

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}