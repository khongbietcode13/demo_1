#ifndef SENSOR_HUB_H
#define SENSOR_HUB_H
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "bmi160.h"
#include "mic.h"

#define IMU_QUEUE_LENGTH 32
#define AUDIO_RING_BUFFER_BYTES (MIC_RING_BUFFER_BLOCKS * sizeof(mic_audio_block_t))

typedef struct {
    QueueHandle_t imu_queue;
    RingbufHandle_t audio_ring_buffer;
} sensor_data_t;

esp_err_t sensor_hub_start(sensor_data_t *data);

#endif
