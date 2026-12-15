#include "audio_preprocess.h"
#include <math.h>
#include <string.h>
#include "esp_timer.h"
#include "esp_log.h"
#include "dsps_fft2r.h"

static const char *TAG = "AUDIO_PREPROC";

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// Nạp header tham số chuẩn hóa & lượng tử hóa do mic_cnn.py sinh ra (nếu có)
#if defined(__has_include)
  #if __has_include("mic_norm.h") && __has_include("mic_head.h")
    #include "mic_norm.h"   // MIC_N_MFCC, MFCC_MEAN[], MFCC_STD[]
    #include "mic_head.h"   // MIC_IN_SCALE, MIC_IN_ZP
    #define HAVE_MODEL_HEADERS 1
  #else
    #define HAVE_MODEL_HEADERS 0
  #endif
#else
  #define HAVE_MODEL_HEADERS 0
#endif

#if HAVE_MODEL_HEADERS
_Static_assert(MIC_N_MFCC == AUDIO_NUM_MFCC, "mic_norm.h khong khop AUDIO_NUM_MFCC");
#endif

/* ================== TRẠNG THÁI NỘI BỘ BỘ TIỀN XỬ LÝ ================== */
// Bộ đệm trượt miền thời gian [512]
static float s_filtered_ring[AUDIO_FRAME_LEN];

// Lịch sử các khung MFCC [62 x 13] và timestamp
static float   s_mfcc_hist[AUDIO_FRAMES_PER_WINDOW][AUDIO_NUM_MFCC];
static int64_t s_ts_hist[AUDIO_FRAMES_PER_WINDOW];
static int     s_hist_head   = 0;
static int     s_hist_filled = 0;
static int     s_since_emit  = 0;

// Trạng thái bộ lọc DC (IIR) & Pre-emphasis (FIR)
static float       s_dc_offset   = 0.0f;
static bool        s_dc_inited   = false;
static const float s_dc_alpha    = 0.001f;
static const float s_hp_alpha    = 0.97f;
static float       s_hp_prev_in  = 0.0f;
static int         s_warmup_left = AUDIO_WARMUP_HOPS;

// Giám sát năng lượng phát hiện lỗi phần cứng
static int           s_fault_hop_cnt = 0;
static volatile bool s_hw_fault_flag = false;

// Bảng tra tính sẵn (Lookup Tables)
static float s_hamming_win[AUDIO_FRAME_LEN];
static float s_mel_filterbank[AUDIO_NUM_MEL_FILTERS][AUDIO_FFT_BINS];
static int   s_mel_start[AUDIO_NUM_MEL_FILTERS];
static int   s_mel_end[AUDIO_NUM_MEL_FILTERS];
static float s_dct_table[AUDIO_NUM_MFCC][AUDIO_NUM_MEL_FILTERS];

// Vùng nhớ căn chỉnh 16-byte cho esp-dsp FFT
__attribute__((aligned(16))) static float s_fft_work[AUDIO_FRAME_LEN * 2];
static float s_power_spec[AUDIO_FFT_BINS];

/* ============================================================================
 * KHỞI TẠO CÁC BẢNG TRA TOÁN HỌC (HAMMING, MEL FILTERBANK, DCT-II)
 * ============================================================================ */
static inline float hz_to_mel(float hz)  { return 2595.0f * log10f(1.0f + hz / 700.0f); }
static inline float mel_to_hz(float mel) { return 700.0f * (powf(10.0f, mel / 2595.0f) - 1.0f); }

static void build_hamming_window(void) {
    for (int i = 0; i < AUDIO_FRAME_LEN; i++) {
        s_hamming_win[i] = 0.54f - 0.46f * cosf(2.0f * (float)M_PI * i / (AUDIO_FRAME_LEN - 1));
    }
}

static void build_dct_table(void) {
    for (int c = 0; c < AUDIO_NUM_MFCC; c++) {
        for (int m = 0; m < AUDIO_NUM_MEL_FILTERS; m++) {
            s_dct_table[c][m] = cosf((float)M_PI / AUDIO_NUM_MEL_FILTERS * (m + 0.5f) * c);
        }
    }
}

static void build_mel_filterbank(void) {
    memset(s_mel_filterbank, 0, sizeof(s_mel_filterbank));
    float mel_low  = hz_to_mel(0.0f);
    float mel_high = hz_to_mel((float)AUDIO_SAMPLE_RATE / 2.0f);

    float mel_points[AUDIO_NUM_MEL_FILTERS + 2];
    int   bin_idx[AUDIO_NUM_MEL_FILTERS + 2];

    for (int i = 0; i < AUDIO_NUM_MEL_FILTERS + 2; i++) {
        mel_points[i] = mel_low + (mel_high - mel_low) * i / (AUDIO_NUM_MEL_FILTERS + 1);
        bin_idx[i]    = (int)floorf((AUDIO_FRAME_LEN + 1) * mel_to_hz(mel_points[i]) / AUDIO_SAMPLE_RATE);
    }

    for (int m = 1; m <= AUDIO_NUM_MEL_FILTERS; m++) {
        int left   = bin_idx[m - 1];
        int center = bin_idx[m];
        int right  = bin_idx[m + 1];

        float left_w  = (float)(center - left);  if (left_w < 1.0f)  left_w = 1.0f;
        float right_w = (float)(right - center); if (right_w < 1.0f) right_w = 1.0f;

        for (int k = left; k < center; k++) {
            if (k >= 0 && k < AUDIO_FFT_BINS)
                s_mel_filterbank[m - 1][k] = (float)(k - left) / left_w;
        }
        for (int k = center; k < right; k++) {
            if (k >= 0 && k < AUDIO_FFT_BINS)
                s_mel_filterbank[m - 1][k] = (float)(right - k) / right_w;
        }

        s_mel_start[m - 1] = (left < 0) ? 0 : left;
        s_mel_end[m - 1]   = (right > AUDIO_FFT_BINS) ? AUDIO_FFT_BINS : right;
    }
}

/* ============================================================================
 * KHỐI 1: LỌC MIỀN THỜI GIAN (KHỬ DC IIR + PRE-EMPHASIS FIR) & GIÁM SÁT LỖI MIC
 * Input : raw_in[256] (int32_t từ biến `data`)
 * Output: filtered_out[256] (float chuẩn hóa [-1.0, 1.0])
 * ============================================================================ */
static void block1_dc_remove_and_preemphasis(const int32_t raw_in[AUDIO_HOP_LEN],
                                             float filtered_out[AUDIO_HOP_LEN]) {
    // Khởi tạo giá trị DC ban đầu từ trung bình hop đầu tiên để tránh quá độ dài
    if (!s_dc_inited) {
        double sum = 0.0;
        for (int i = 0; i < AUDIO_HOP_LEN; i++) {
            sum += (double)(raw_in[i] >> 8) / 8388608.0;
        }
        s_dc_offset = (float)(sum / AUDIO_HOP_LEN);
        s_dc_inited = true;
    }

    float energy_sum = 0.0f;
    for (int i = 0; i < AUDIO_HOP_LEN; i++) {
        // Dịch phải 8 bit lấy đúng 24-bit có dấu -> đưa về [-1.0, 1.0)
        float sample = (float)(raw_in[i] >> 8) / 8388608.0f;

        // 1a. Khử thành phần một chiều (DC offset removal)
        s_dc_offset += s_dc_alpha * (sample - s_dc_offset);
        float sample_no_dc = sample - s_dc_offset;

        // Tích lũy năng lượng sau khử DC để kiểm tra tình trạng mic
        energy_sum += sample_no_dc * sample_no_dc;

        // 1b. Bộ lọc thông cao Pre-emphasis: y[n] = x[n] - 0.97 * x[n-1]
        filtered_out[i] = sample_no_dc - s_hp_alpha * s_hp_prev_in;
        s_hp_prev_in = sample_no_dc;
    }

    // Nhánh phụ: Kiểm tra ngưỡng năng lượng phát hiện mất tín hiệu / đứt dây mic
    float avg_energy = energy_sum / (float)AUDIO_HOP_LEN;
    if (avg_energy < AUDIO_HW_FAULT_ENERGY_THR) {
        if (s_fault_hop_cnt < AUDIO_HW_FAULT_MAX_HOPS) s_fault_hop_cnt++;
        if (s_fault_hop_cnt >= AUDIO_HW_FAULT_MAX_HOPS && !s_hw_fault_flag) {
            s_hw_fault_flag = true;
            ESP_LOGW(TAG, "Canh bao: Nang luong mic qua thap (mat tin hieu / dut day)!");
        }
    } else {
        s_fault_hop_cnt = 0;
        s_hw_fault_flag = false;
    }
}

/* ============================================================================
 * KHỐI 2: CỬA SỔ TRƯỢT CHỒNG LẤN 50% (SLIDING RING BUFFER)
 * Input : new_hop[256] (float)
 * Output: s_filtered_ring[512] (256 mẫu cũ + 256 mẫu mới)
 * ============================================================================ */
static void block2_update_sliding_ring(const float new_hop[AUDIO_HOP_LEN]) {
    memmove(s_filtered_ring,
            s_filtered_ring + AUDIO_HOP_LEN,
            (AUDIO_FRAME_LEN - AUDIO_HOP_LEN) * sizeof(float));

    memcpy(s_filtered_ring + (AUDIO_FRAME_LEN - AUDIO_HOP_LEN),
           new_hop,
           AUDIO_HOP_LEN * sizeof(float));
}

/* ============================================================================
 * KHỐI 3: CỬA SỔ HÓA HAMMING & NẠP BUFFER PHỨC CHO FFT
 * Input : s_filtered_ring[512]
 * Output: s_fft_work[1024] (xen kẽ Re, Im=0)
 * ============================================================================ */
static void block3_apply_hamming_window(void) {
    for (int i = 0; i < AUDIO_FRAME_LEN; i++) {
        s_fft_work[2 * i]     = s_filtered_ring[i] * s_hamming_win[i];
        s_fft_work[2 * i + 1] = 0.0f;
    }
}

/* ============================================================================
 * KHỐI 4: BIẾN ĐỔI FFT 512 ĐIỂM -> PHỔ CÔNG SUẤT |X[k]|^2
 * Input : s_fft_work[1024]
 * Output: s_power_spec[257] (từ 0 Hz đến 8000 Hz)
 * ============================================================================ */
static void block4_compute_fft_power_spectrum(void) {
    dsps_fft2r_fc32(s_fft_work, AUDIO_FRAME_LEN);
    dsps_bit_rev_fc32(s_fft_work, AUDIO_FRAME_LEN);

    for (int k = 0; k < AUDIO_FFT_BINS; k++) {
        float re = s_fft_work[2 * k];
        float im = s_fft_work[2 * k + 1];
        s_power_spec[k] = re * re + im * im;
    }
}

/* ============================================================================
 * KHỐI 5: NGÂN HÀNG LỌC MEL (26 DẢI) + NÉN LOGARIT TỰ NHIÊN
 * Input : s_power_spec[257]
 * Output: log_mel[26]
 * ============================================================================ */
static void block5_mel_filterbank_and_log(float log_mel[AUDIO_NUM_MEL_FILTERS]) {
    for (int m = 0; m < AUDIO_NUM_MEL_FILTERS; m++) {
        float sum = 0.0f;
        for (int k = s_mel_start[m]; k < s_mel_end[m]; k++) {
            sum += s_power_spec[k] * s_mel_filterbank[m][k];
        }
        log_mel[m] = logf(sum + AUDIO_LOG_EPS);
    }
}

/* ============================================================================
 * KHỐI 6: BIẾN ĐỔI COSINE RỜI RẠC (DCT-II) -> 13 HỆ SỐ MFCC
 * Input : log_mel[26]
 * Output: mfcc_out[13]
 * ============================================================================ */
static void block6_dct_to_mfcc(const float log_mel[AUDIO_NUM_MEL_FILTERS],
                               float mfcc_out[AUDIO_NUM_MFCC]) {
    for (int c = 0; c < AUDIO_NUM_MFCC; c++) {
        float sum = 0.0f;
        for (int m = 0; m < AUDIO_NUM_MEL_FILTERS; m++) {
            sum += log_mel[m] * s_dct_table[c][m];
        }
        mfcc_out[c] = sum;
    }
}

/* ============================================================================
 * KHỐI 7: TÍCH LŨY LỊCH SỬ KHUNG TRƯỢT & XUẤT CỬA SỔ ĐẶC TRƯNG [62 x 13]
 * ============================================================================ */
static bool block7_accumulate_and_emit_window(const float mfcc_frame[AUDIO_NUM_MFCC],
                                              int64_t ts_us,
                                              AudioFeatureWindow_t *out_window) {
    memcpy(s_mfcc_hist[s_hist_head], mfcc_frame, AUDIO_NUM_MFCC * sizeof(float));
    s_ts_hist[s_hist_head] = ts_us;

    s_hist_head = (s_hist_head + 1) % AUDIO_FRAMES_PER_WINDOW;
    if (s_hist_filled < AUDIO_FRAMES_PER_WINDOW) s_hist_filled++;
    s_since_emit++;

    // Đủ 62 khung và trượt đủ bước nhảy (stride = 31 khung) -> đóng gói ma trận đầu ra
    if (s_hist_filled == AUDIO_FRAMES_PER_WINDOW && s_since_emit >= AUDIO_WINDOW_STRIDE_FRAMES) {
        s_since_emit = 0;
        if (out_window != NULL) {
            for (int r = 0; r < AUDIO_FRAMES_PER_WINDOW; r++) {
                int src_row = (s_hist_head + r) % AUDIO_FRAMES_PER_WINDOW;
                memcpy(out_window->mfcc_window[r], s_mfcc_hist[src_row], AUDIO_NUM_MFCC * sizeof(float));
            }
            out_window->timestamp_start_us = s_ts_hist[s_hist_head];
            out_window->is_valid = true;
        }
        return true;
    }
    return false;
}

/* ============================================================================
 * PUBLIC API IMPLEMENTATION
 * ============================================================================ */
void audio_preprocess_reset(void) {
    memset(s_filtered_ring, 0, sizeof(s_filtered_ring));
    memset(s_mfcc_hist, 0, sizeof(s_mfcc_hist));
    memset(s_ts_hist, 0, sizeof(s_ts_hist));
    s_hist_head   = 0;
    s_hist_filled = 0;
    s_since_emit  = 0;
    s_dc_offset   = 0.0f;
    s_dc_inited   = false;
    s_hp_prev_in  = 0.0f;
    s_warmup_left = AUDIO_WARMUP_HOPS;
    s_fault_hop_cnt = 0;
    s_hw_fault_flag = false;
}

bool audio_preprocess_init(void) {
    if (dsps_fft2r_init_fc32(NULL, AUDIO_FRAME_LEN) != ESP_OK) {
        ESP_LOGE(TAG, "Khoi tao esp-dsp FFT that bai");
        return false;
    }
    build_hamming_window();
    build_dct_table();
    build_mel_filterbank();
    audio_preprocess_reset();

    ESP_LOGI(TAG, "Audio Preprocess (256 hop -> MFCC 62x13) da san sang.");
    return true;
}

bool audio_preprocess_push_hop(const int32_t raw_hop_256[AUDIO_HOP_LEN], AudioFeatureWindow_t *out_window) {
    if (out_window != NULL) out_window->is_valid = false;
    if (raw_hop_256 == NULL) return false;

    float new_filtered[AUDIO_HOP_LEN];
    float log_mel[AUDIO_NUM_MEL_FILTERS];
    float mfcc_frame[AUDIO_NUM_MFCC];

    // Khối 1: Khử DC + Pre-emphasis + Kiểm tra năng lượng mic
    block1_dc_remove_and_preemphasis(raw_hop_256, new_filtered);

    // Khối 2: Cập nhật Ring Buffer 512 mẫu (overlap 50%)
    block2_update_sliding_ring(new_filtered);

    // Bỏ qua các hop khởi động chờ bộ lọc DC hội tụ
    if (s_warmup_left > 0) {
        s_warmup_left--;
        return false;
    }

    // Khối 3: Cửa sổ hóa Hamming
    block3_apply_hamming_window();

    // Khối 4: FFT 512 điểm -> Phổ công suất 257 bins
    block4_compute_fft_power_spectrum();

    // Khối 5: Mel Filterbank (26 dải) + Logarit
    block5_mel_filterbank_and_log(log_mel);

    // Khối 6: DCT-II -> 13 hệ số MFCC
    block6_dct_to_mfcc(log_mel, mfcc_frame);

    // Khối 7: Gom 62 khung thành ma trận [62 x 13]
    return block7_accumulate_and_emit_window(mfcc_frame, esp_timer_get_time(), out_window);
}

bool audio_preprocess_is_faulted(void) {
    return s_hw_fault_flag;
}

// Khối 8 (Tùy chọn): Chuẩn hóa Z-score & lượng tử hóa int8 cho CNN
bool audio_preprocess_quantize(const AudioFeatureWindow_t *w, int8_t *out_int8) {
#if HAVE_MODEL_HEADERS
    if (!w || !out_int8) return false;
    for (int f = 0; f < AUDIO_FRAMES_PER_WINDOW; f++) {
        for (int c = 0; c < AUDIO_NUM_MFCC; c++) {
            float x = (w->mfcc_window[f][c] - MFCC_MEAN[c]) / MFCC_STD[c];
            long q = lroundf(x / MIC_IN_SCALE + (float)MIC_IN_ZP);
            if (q > 127) q = 127;
            if (q < -128) q = -128;
            out_int8[f * AUDIO_NUM_MFCC + c] = (int8_t)q;
        }
    }
    return true;
#else
    (void)w;
    (void)out_int8;
    return false;
#endif
}