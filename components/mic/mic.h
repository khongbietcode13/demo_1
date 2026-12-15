#ifndef MIC_H
#define MIC_H

#include <stdint.h>
#include <stdbool.h>
#include "hal/gpio_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIC_SAMPLE_RATE      (16000)
#define MIC_BUFFER_SIZE      (512)

#define MIC_I2S_BCK_PIN      (GPIO_NUM_4)
#define MIC_I2S_WS_PIN       (GPIO_NUM_5)
#define MIC_I2S_DATA_PIN     (GPIO_NUM_18)

bool mic_start_task(int32_t *target_buf, uint16_t buf_len, volatile bool *ready_flag);
void mic_stop(void);
void mic_start(void);

#ifdef __cplusplus
}
#endif

#endif /* MIC_H */