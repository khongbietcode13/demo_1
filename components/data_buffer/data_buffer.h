#ifndef DATA_BUFFER_H
#define DATA_BUFFER_H

#include <stdint.h>
#include <stdbool.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"

#include "bmi160.h"
#include "mic.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_QUEUE_LENGTH 32

/* Bù thêm căn chỉnh 4 byte và dư 16 byte header cho mỗi block RINGBUF_TYPE_NOSPLIT */
#define AUDIO_RING_BUFFER_SLOT_BYTES \
    (((sizeof(mic_audio_block_t) + 3U) & ~((size_t)3U)) + 16U)

#define AUDIO_RING_BUFFER_BYTES \
    (MIC_RING_BUFFER_BLOCKS * AUDIO_RING_BUFFER_SLOT_BYTES)

typedef struct {
    QueueHandle_t imu_queue;
    RingbufHandle_t audio_ring_buffer;

    bool initialized;
} data_buffer_t;

/* Khởi tạo các buffer dùng chung */
esp_err_t data_buffer_init(data_buffer_t *buf);

/* Giải phóng buffer */
void data_buffer_deinit(data_buffer_t *buf);

#ifdef __cplusplus
}
#endif

#endif