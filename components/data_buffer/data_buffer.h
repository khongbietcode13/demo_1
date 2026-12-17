#ifndef DATA_BUFFER_H
#define DATA_BUFFER_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "bmi160.h"
#include "mic.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_QUEUE_LENGTH        32
#define AUDIO_RING_BUFFER_BYTES (MIC_RING_BUFFER_BLOCKS * sizeof(mic_audio_block_t))

typedef struct {
    QueueHandle_t imu_queue;
    RingbufHandle_t audio_ring_buffer;
} data_buffer_t;

esp_err_t data_buffer_init(data_buffer_t *buf);
void data_buffer_deinit(data_buffer_t *buf);

#ifdef __cplusplus
}
#endif

#endif // DATA_BUFFER_H