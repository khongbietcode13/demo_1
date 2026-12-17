#ifndef AUDIO_PREPROCESS_H
#define AUDIO_PREPROCESS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AUDIO_HOP_SIZE      256
#define AUDIO_NUM_FRAMES    62
#define AUDIO_NUM_MFCC      13
#define AUDIO_FEATURE_SIZE  (AUDIO_NUM_FRAMES * AUDIO_NUM_MFCC) /* 806 */

typedef enum {
    AUDIO_OK = 0,
    AUDIO_ERR_INVALID_ARG,
    AUDIO_ERR_MIC_DISCONNECTED
} audio_status_t;

esp_err_t audio_preprocess_init(void);

/* Nhận block 256 mẫu I2S 32-bit thô (INMP441 24-bit căn trái, khớp FINAL3) */
audio_status_t audio_preprocess_push_samples(const int32_t *raw_samples,
                                             size_t num_samples,
                                             bool *window_ready);

bool audio_preprocess_is_hw_faulted(void);

/*
 * Lưu ý: cả 2 hàm dưới đều trượt cửa sổ 31 khung, chỉ gọi 1 hàm cho mỗi cửa sổ sẵn sàng.
 * mfcc_mean / mfcc_std là mảng 13 phần tử từ mic_norm.h (sinh bởi mic_cnn.py).
 */
void audio_preprocess_quantize(int8_t *mfcc_out,
                               const float mfcc_mean[AUDIO_NUM_MFCC],
                               const float mfcc_std[AUDIO_NUM_MFCC],
                               float input_scale,
                               int32_t input_zero_point);

void audio_preprocess_get_features(float *mfcc_out, size_t output_length);

#ifdef __cplusplus
}
#endif

#endif /* AUDIO_PREPROCESS_H */