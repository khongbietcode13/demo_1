#ifndef SENSOR_HUB_H
#define SENSOR_HUB_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "bmi160.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIC_BUFFER_SIZE 256  // 256 mẫu @ 16kHz = 16ms (khớp hop_size của MFCC)

typedef struct {
    // Bộ đệm dữ liệu âm thanh từ I2S Mic
    int16_t mic_buffer[MIC_BUFFER_SIZE];
    volatile bool mic_ready;

    // Dữ liệu cảm biến quán tính 6 trục BMI160
    bmi160_data_t bmi_data;
    volatile bool bmi_ready;
} sensor_data_t;

/**
 * @brief Khởi tạo giao tiếp phần cứng và khởi chạy các FreeRTOS task thu thập dữ liệu
 */
esp_err_t sensor_hub_start(sensor_data_t *data);

// Macro khởi tạo dùng trong main.c
#define SENSOR_INIT(data_ptr) sensor_hub_start(data_ptr)

#ifdef __cplusplus
}
#endif

#endif // SENSOR_HUB_H