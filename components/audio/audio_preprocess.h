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
    AUDIO_ERR_MIC_DISCONNECTED,
    AUDIO_ERR_DSP_FAIL
} audio_status_t;

typedef struct {
    float mfcc[AUDIO_NUM_FRAMES][AUDIO_NUM_MFCC]; /* Cũ -> mới theo hàng [0..61] */
    int64_t timestamp_start_us;                   /* Timestamp block của khung cũ nhất (frame 0) */
    int64_t timestamp_end_us;                     /* Timestamp block của khung mới nhất (frame 61) */
} audio_feature_window_t;

esp_err_t audio_preprocess_init(void);

/*
 * Bật/tắt chế độ kiểm chứng bit-exact với mfcc_firmware_ref.py:
 * enable = true -> tắt warm-up, giữ dcOffset = 0, bỏ qua ngắt lỗi mic.
 * Có thể gọi trước hoặc sau audio_preprocess_init().
 */
void audio_preprocess_set_verify_mode(bool enable);

/* Nhận block 256 mẫu I2S 32-bit thô (INMP441 24-bit căn trái) kèm timestamp_us */
audio_status_t audio_preprocess_push_samples(const int32_t *raw_samples,
                                             size_t num_samples,
                                             int64_t timestamp_us,
                                             bool *window_ready);

bool audio_preprocess_is_hw_faulted(void);

/*
 * Lấy bản chụp (snapshot) cửa sổ mới nhất một cách an toàn giữa 2 core.
 * Trả về true nếu có cửa sổ mới được sao chép vào out_window.
 * Sau khi có out_window, có thể gọi quantize_window bao nhiêu lần tùy ý.
 */
bool audio_preprocess_get_latest_window(audio_feature_window_t *out_window);

/* Lượng tử hóa trực tiếp từ bản chụp out_window mà caller đang giữ */
esp_err_t audio_preprocess_quantize_window(const audio_feature_window_t *window,
                                           int8_t *mfcc_out,
                                           const float mfcc_mean[AUDIO_NUM_MFCC],
                                           const float mfcc_std[AUDIO_NUM_MFCC],
                                           float input_scale,
                                           int32_t input_zero_point);

/*
 * Các hàm tiện ích đọc từ snapshot nội bộ đã chốt (an toàn đa luồng,
 * KHÔNG trượt cửa sổ và KHÔNG tiêu thụ snapshot — có thể gọi cả hai cho cùng cửa sổ).
 */
esp_err_t audio_preprocess_get_features(float *mfcc_out, size_t output_length);

esp_err_t audio_preprocess_quantize(int8_t *mfcc_out,
                                    const float mfcc_mean[AUDIO_NUM_MFCC],
                                    const float mfcc_std[AUDIO_NUM_MFCC],
                                    float input_scale,
                                    int32_t input_zero_point);

#ifdef __cplusplus
}
#endif

#endif /* AUDIO_PREPROCESS_H */