#ifndef MIC_H
#define MIC_H
#include <stdint.h>
#include <stdbool.h>
#include "hal/gpio_types.h"
#include "freertos/ringbuf.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIC_SAMPLE_RATE 16000
#define MIC_BLOCK_SAMPLES 256
#define MIC_RING_BUFFER_BLOCKS 8
#define MIC_I2S_BCK_PIN GPIO_NUM_4
#define MIC_I2S_WS_PIN GPIO_NUM_5
#define MIC_I2S_DATA_PIN GPIO_NUM_18

typedef struct {
    int64_t timestamp_us;
    int16_t samples[MIC_BLOCK_SAMPLES];
} mic_audio_block_t;

bool mic_start_task(RingbufHandle_t audio_ring_buffer);
void mic_stop(void);
void mic_start(void);

#ifdef __cplusplus
}
#endif
#endif
