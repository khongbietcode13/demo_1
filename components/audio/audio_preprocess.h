#ifndef AUDIO_PREPROCESS_H
#define AUDIO_PREPROCESS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================== THAM SỐ XỬ LÝ TÍN HIỆU (KHỚP PYTHON REF) ================== */
#define AUDIO_SAMPLE_RATE           16000
#define AUDIO_FRAME_LEN             512             // 32 ms
#define AUDIO_HOP_LEN               256             // 16 ms (chồng lấn 50%)
#define AUDIO_FFT_BINS              (AUDIO_FRAME_LEN / 2 + 1) // 257 bins
#define AUDIO_NUM_MEL_FILTERS       26
#define AUDIO_NUM_MFCC              13
#define AUDIO_FRAMES_PER_WINDOW     62              // ~1.0 giây (N_FRAMES trong mic_cnn.py)
#define AUDIO_WINDOW_STRIDE_FRAMES  31              // 31 khung (~0.5s, chồng 50%). Đặt 62 nếu không chồng
#define AUDIO_WARMUP_HOPS           32              // Bỏ ~0.5s đầu chờ bộ lọc DC hội tụ
#define AUDIO_LOG_EPS               1e-6f

/* ================== GIÁM SÁT LỖI TÍN HIỆU MIC ================== */
#define AUDIO_HW_FAULT_ENERGY_THR   1e-10f          // ~ -100 dBFS RMS
#define AUDIO_HW_FAULT_MAX_HOPS     125             // ~2 giây mất tín hiệu liên tục

/* ================== DỮ LIỆU ĐẦU RA SAU TIỀN XỬ LÝ ================== */
typedef struct {
    float   mfcc_window[AUDIO_FRAMES_PER_WINDOW][AUDIO_NUM_MFCC]; // Ma trận [62 x 13] thô (cũ -> mới)
    int64_t timestamp_start_us;                                   // Mốc thời gian khung đầu tiên (us)
    bool    is_valid;                                             // true khi đã gom đủ 1 cửa sổ mới
} AudioFeatureWindow_t;

/* ================== API TIỀN XỬ LÝ ================== */

/**
 * @brief Khởi tạo các bảng tra toán học (Hamming, Mel Filterbank, DCT-II) và FFT.
 */
bool audio_preprocess_init(void);

/**
 * @brief Reset trạng thái bộ lọc và bộ đệm trượt (dùng khi khởi động lại luồng thu).
 */
void audio_preprocess_reset(void);

/**
 * @brief Nạp 1 hop (256 mẫu thô int32_t từ biến `data`) vào chuỗi tiền xử lý.
 * @param raw_hop_256 Mảng 256 mẫu thô đọc từ I2S (24-bit nằm ở byte cao của int32_t).
 * @param out_window  Con trỏ nhận kết quả ma trận MFCC [62 x 13] khi đủ cửa sổ.
 * @return true nếu vừa hoàn thành 1 cửa sổ mới (out_window->is_valid == true), false nếu đang tích lũy.
 */
bool audio_preprocess_push_hop(const int32_t raw_hop_256[AUDIO_HOP_LEN], AudioFeatureWindow_t *out_window);

/**
 * @brief Kiểm tra cờ báo lỗi mất tín hiệu / đứt dây mic.
 */
bool audio_preprocess_is_faulted(void);

/**
 * @brief Chuẩn hóa (Z-score) và lượng tử hóa int8 sẵn sàng nạp vào input tensor của CNN.
 * @param w        Cửa sổ đặc trưng MFCC [62 x 13] đầu vào.
 * @param out_int8 Mảng đầu ra kích thước 62 * 13 = 806 phần tử int8_t.
 */
bool audio_preprocess_quantize(const AudioFeatureWindow_t *w, int8_t *out_int8);

#ifdef __cplusplus
}
#endif

#endif /* AUDIO_PREPROCESS_H */