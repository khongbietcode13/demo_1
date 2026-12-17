#include "audio_preprocess.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_dsp.h"

static const char *TAG = "AUDIO_DSP";

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define SAMPLE_RATE                      16000
#define FRAME_SIZE                       512               /* 32 ms */
#define HOP_SIZE                         AUDIO_HOP_SIZE    /* 16 ms (256 mẫu) */
#define NUM_MEL_FILTERS                  26
#define NUM_MFCC                         AUDIO_NUM_MFCC    /* 13 */
#define NUM_FRAMES                       AUDIO_NUM_FRAMES  /* ~1 giây (62 * 16 ms = 992 ms) */
#define SLIDE_STEP                       31                /* Trượt 0.5 giây (chồng 50%) */

/* Tham số khớp mic_mfcc_full_final3_2.ino / mfcc_firmware_ref.py */
#define DC_ALPHA                         0.001f
#define PRE_EMPH_ALPHA                   0.97f
#define LOG_EPS                          1e-6f
#define WARMUP_HOPS                      32                /* ~0.5 s ổn định DC */
#define HW_FAULT_NORM_ENERGY_THRESHOLD   1e-10f            /* ~ -100 dBFS RMS */
#define HW_FAULT_CONSECUTIVE_HOPS        125               /* ~2 s liên tục */
#define MEL_WEIGHT_POOL_SIZE             600

typedef struct {
    uint16_t start_bin;
    uint16_t length;
    uint16_t weight_offset;
} mel_filter_t;

/* Bộ đệm căn chỉnh 16-byte để tối ưu SIMD trên ESP32-S3 */
__attribute__((aligned(16))) static float s_ring_buf[FRAME_SIZE];
__attribute__((aligned(16))) static float s_window[FRAME_SIZE];
__attribute__((aligned(16))) static float s_fft_buf[FRAME_SIZE * 2];
__attribute__((aligned(16))) static float s_power_spec[FRAME_SIZE / 2 + 1];

static mel_filter_t s_mel_filters[NUM_MEL_FILTERS];
static float s_mel_weights[MEL_WEIGHT_POOL_SIZE];
static float s_dct_matrix[NUM_MFCC][NUM_MEL_FILTERS];
static float s_mfcc_window[NUM_FRAMES][NUM_MFCC];

static float s_dc_offset = 0.0f;
static bool s_dc_initialized = false;
static float s_preemph_prev = 0.0f;
static int s_warmup_left = WARMUP_HOPS;
static int s_hw_fault_count = 0;
static volatile bool s_mic_hw_fault = false;
static int s_frame_count = 0;
static bool s_initialized = false;

static inline float hz_to_mel(float hz)
{
    return 2595.0f * log10f(1.0f + hz / 700.0f);
}

static inline float mel_to_hz(float mel)
{
    return 700.0f * (powf(10.0f, mel / 2595.0f) - 1.0f);
}

/* Cửa sổ Hamming đối xứng: khớp np.hamming(512) và FINAL3 */
static void init_hamming_window(void)
{
    for (int i = 0; i < FRAME_SIZE; i++) {
        s_window[i] = 0.54f - 0.46f * cosf(2.0f * (float)M_PI * (float)i / (float)(FRAME_SIZE - 1));
    }
}

/* Mel filterbank dạng nén (chỉ lưu vùng khác 0), công thức khớp 100% FINAL3 */
static void init_mel_filterbank(void)
{
    const int n_fft_bins = FRAME_SIZE / 2 + 1;
    float mel_min = hz_to_mel(0.0f);
    float mel_max = hz_to_mel((float)SAMPLE_RATE / 2.0f);

    float mel_points[NUM_MEL_FILTERS + 2];
    int bin_points[NUM_MEL_FILTERS + 2];

    for (int i = 0; i < NUM_MEL_FILTERS + 2; i++) {
        mel_points[i] = mel_min + (mel_max - mel_min) * (float)i / (float)(NUM_MEL_FILTERS + 1);
        float hz = mel_to_hz(mel_points[i]);
        bin_points[i] = (int)floorf((float)(FRAME_SIZE + 1) * hz / (float)SAMPLE_RATE);
    }

    memset(s_mel_filters, 0, sizeof(s_mel_filters));
    memset(s_mel_weights, 0, sizeof(s_mel_weights));

    uint16_t pool_offset = 0;

    for (int m = 1; m <= NUM_MEL_FILTERS; m++) {
        int left = bin_points[m - 1];
        int center = bin_points[m];
        int right = bin_points[m + 1];

        float left_width = (float)(center - left);
        if (left_width < 1.0f) {
            left_width = 1.0f;
        }
        float right_width = (float)(right - center);
        if (right_width < 1.0f) {
            right_width = 1.0f;
        }

        int start = (left < 0) ? 0 : left;
        int end = (right > n_fft_bins) ? n_fft_bins : right; /* [start, end) giống FINAL3 */
        if (start >= end) {
            continue;
        }

        uint16_t len = (uint16_t)(end - start);
        if ((uint32_t)pool_offset + len > MEL_WEIGHT_POOL_SIZE) {
            ESP_LOGE(TAG, "Mel weight pool overflow at filter %d", m - 1);
            break;
        }

        s_mel_filters[m - 1].start_bin = (uint16_t)start;
        s_mel_filters[m - 1].length = len;
        s_mel_filters[m - 1].weight_offset = pool_offset;

        for (int k = start; k < end; k++) {
            float w = 0.0f;
            if (k < center) {
                w = (float)(k - left) / left_width;
            } else {
                w = (float)(right - k) / right_width;
            }
            s_mel_weights[pool_offset + (k - start)] = w;
        }

        pool_offset += len;
    }
}

/* DCT-II không chuẩn hóa (khớp FINAL3 và mfcc_firmware_ref.py) */
static void init_dct_matrix(void)
{
    for (int c = 0; c < NUM_MFCC; c++) {
        for (int m = 0; m < NUM_MEL_FILTERS; m++) {
            s_dct_matrix[c][m] = cosf((float)M_PI / (float)NUM_MEL_FILTERS * ((float)m + 0.5f) * (float)c);
        }
    }
}

esp_err_t audio_preprocess_init(void)
{
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, FRAME_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Khởi tạo FFT thất bại: %s", esp_err_to_name(ret));
        return ret;
    }

    init_hamming_window();
    init_mel_filterbank();
    init_dct_matrix();

    memset(s_ring_buf, 0, sizeof(s_ring_buf));
    memset(s_fft_buf, 0, sizeof(s_fft_buf));
    memset(s_mfcc_window, 0, sizeof(s_mfcc_window));

    s_dc_offset = 0.0f;
    s_dc_initialized = false;
    s_preemph_prev = 0.0f;
    s_warmup_left = WARMUP_HOPS;
    s_hw_fault_count = 0;
    s_mic_hw_fault = false;
    s_frame_count = 0;
    s_initialized = true;

    ESP_LOGI(TAG, "Khởi tạo Audio DSP thành công (16kHz, %dx%d MFCC, khớp FINAL3)",
             NUM_FRAMES, NUM_MFCC);
    return ESP_OK;
}

static void compute_single_frame_mfcc(const float *frame, float *mfcc_out)
{
    /* 1. Nhân cửa sổ Hamming đối xứng và chuẩn bị mảng phức cho FFT */
    for (int i = 0; i < FRAME_SIZE; i++) {
        s_fft_buf[2 * i] = frame[i] * s_window[i];
        s_fft_buf[2 * i + 1] = 0.0f;
    }

    /* 2. Biến đổi FFT 512 điểm (SIMD esp-dsp, không scale - khớp ArduinoFFT) */
    dsps_fft2r_fc32(s_fft_buf, FRAME_SIZE);
    dsps_bit_rev_fc32(s_fft_buf, FRAME_SIZE);

    /* 3. Phổ công suất = |X[k]|^2, KHÔNG chia FRAME_SIZE (khớp FINAL3) */
    const int n_fft_bins = FRAME_SIZE / 2 + 1;
    for (int i = 0; i < n_fft_bins; i++) {
        float re = s_fft_buf[2 * i];
        float im = s_fft_buf[2 * i + 1];
        s_power_spec[i] = re * re + im * im;
    }

    /* 4. Lọc qua Mel Filterbank và lấy log tự nhiên với + LOG_EPS */
    float log_mel[NUM_MEL_FILTERS];
    for (int m = 0; m < NUM_MEL_FILTERS; m++) {
        float energy = 0.0f;
        const mel_filter_t *f = &s_mel_filters[m];
        if (f->length > 0) {
            dsps_dotprod_f32(&s_power_spec[f->start_bin],
                             &s_mel_weights[f->weight_offset],
                             &energy,
                             f->length);
        }
        log_mel[m] = logf(energy + LOG_EPS);
    }

    /* 5. Biến đổi DCT-II không chuẩn hóa trích xuất 13 hệ số MFCC */
    for (int c = 0; c < NUM_MFCC; c++) {
        dsps_dotprod_f32(log_mel, s_dct_matrix[c], &mfcc_out[c], NUM_MEL_FILTERS);
    }
}

audio_status_t audio_preprocess_push_samples(const int32_t *raw_samples,
                                             size_t num_samples,
                                             bool *window_ready)
{
    if (window_ready != NULL) {
        *window_ready = false;
    }

    if (!s_initialized || raw_samples == NULL || num_samples != HOP_SIZE) {
        return AUDIO_ERR_INVALID_ARG;
    }

    /* Khởi tạo dcOffset từ trung bình hop đầu để tránh quá độ dài */
    if (!s_dc_initialized) {
        double sum = 0.0;
        for (size_t i = 0; i < HOP_SIZE; i++) {
            sum += (double)(raw_samples[i] >> 8) / 8388608.0;
        }
        s_dc_offset = (float)(sum / (double)HOP_SIZE);
        s_dc_initialized = true;
    }

    /* Dịch nửa sau của ring sang nửa đầu (overlap 50%) */
    memmove(s_ring_buf, &s_ring_buf[HOP_SIZE], HOP_SIZE * sizeof(float));

    float energy_sum = 0.0f;
    for (size_t i = 0; i < HOP_SIZE; i++) {
        /* INMP441 24-bit có dấu căn trái trong slot 32-bit -> [-1, 1) */
        float sample = (float)(raw_samples[i] >> 8) / 8388608.0f;

        /* Khử DC bằng EMA (alpha = 0.001) */
        s_dc_offset += DC_ALPHA * (sample - s_dc_offset);
        float sample_no_dc = sample - s_dc_offset;

        /* Pre-emphasis FIR (alpha = 0.97) */
        float pre_emph = sample_no_dc - PRE_EMPH_ALPHA * s_preemph_prev;
        s_preemph_prev = sample_no_dc;

        s_ring_buf[HOP_SIZE + i] = pre_emph;
        energy_sum += sample_no_dc * sample_no_dc;
    }

    /* Giám sát lỗi phần cứng mic (mất tín hiệu / đứt dây ~2 s liên tục) */
    float avg_energy = energy_sum / (float)HOP_SIZE;
    if (avg_energy < HW_FAULT_NORM_ENERGY_THRESHOLD) {
        if (s_hw_fault_count < HW_FAULT_CONSECUTIVE_HOPS) {
            s_hw_fault_count++;
        }
        if (s_hw_fault_count >= HW_FAULT_CONSECUTIVE_HOPS && !s_mic_hw_fault) {
            s_mic_hw_fault = true;
            ESP_LOGW(TAG, "Mic mất tín hiệu hoặc đứt dây (avg_energy=%.3e)", avg_energy);
        }
    } else {
        if (s_mic_hw_fault) {
            ESP_LOGI(TAG, "Tín hiệu mic đã phục hồi");
        }
        s_hw_fault_count = 0;
        s_mic_hw_fault = false;
    }

    /* Bỏ WARMUP_HOPS hop đầu để bộ lọc DC ổn định */
    if (s_warmup_left > 0) {
        s_warmup_left--;
        return s_mic_hw_fault ? AUDIO_ERR_MIC_DISCONNECTED : AUDIO_OK;
    }

    /* Chống tràn mảng nếu caller chưa tiêu thụ cửa sổ trước đó */
    if (s_frame_count >= NUM_FRAMES) {
        memmove(s_mfcc_window[0],
                s_mfcc_window[1],
                (NUM_FRAMES - 1) * NUM_MFCC * sizeof(float));
        s_frame_count = NUM_FRAMES - 1;
    }

    compute_single_frame_mfcc(s_ring_buf, s_mfcc_window[s_frame_count]);
    s_frame_count++;

    if (s_frame_count >= NUM_FRAMES && window_ready != NULL) {
        *window_ready = true;
    }

    return s_mic_hw_fault ? AUDIO_ERR_MIC_DISCONNECTED : AUDIO_OK;
}

bool audio_preprocess_is_hw_faulted(void)
{
    return s_mic_hw_fault;
}

void audio_preprocess_get_features(float *mfcc_out, size_t output_length)
{
    const size_t required = NUM_FRAMES * NUM_MFCC;
    if (!s_initialized || mfcc_out == NULL ||
        output_length < required || s_frame_count < NUM_FRAMES) {
        return;
    }

    memcpy(mfcc_out, s_mfcc_window, required * sizeof(float));
    memmove(s_mfcc_window[0],
            s_mfcc_window[SLIDE_STEP],
            (NUM_FRAMES - SLIDE_STEP) * NUM_MFCC * sizeof(float));
    s_frame_count = NUM_FRAMES - SLIDE_STEP;
}

void audio_preprocess_quantize(int8_t *mfcc_out,
                               const float mfcc_mean[AUDIO_NUM_MFCC],
                               const float mfcc_std[AUDIO_NUM_MFCC],
                               float input_scale,
                               int32_t input_zero_point)
{
    if (!s_initialized || mfcc_out == NULL ||
        mfcc_mean == NULL || mfcc_std == NULL ||
        s_frame_count < NUM_FRAMES || input_scale <= 0.0f) {
        return;
    }

    /* Chuẩn hóa từng hệ số MFCC theo thống kê tập train rồi lượng tử hóa int8 [-128, 127] */
    for (int f = 0; f < NUM_FRAMES; f++) {
        for (int c = 0; c < NUM_MFCC; c++) {
            float std_c = (fabsf(mfcc_std[c]) < 1e-6f) ? 1.0f : mfcc_std[c];
            float norm_val = (s_mfcc_window[f][c] - mfcc_mean[c]) / std_c;
            long q_val = lroundf(norm_val / input_scale + (float)input_zero_point);

            if (q_val > 127) {
                q_val = 127;
            } else if (q_val < -128) {
                q_val = -128;
            }

            mfcc_out[f * NUM_MFCC + c] = (int8_t)q_val;
        }
    }

    /* Trượt cửa sổ 31 khung (~0.5 giây) cho lần suy luận tiếp theo */
    memmove(s_mfcc_window[0],
            s_mfcc_window[SLIDE_STEP],
            (NUM_FRAMES - SLIDE_STEP) * NUM_MFCC * sizeof(float));
    s_frame_count = NUM_FRAMES - SLIDE_STEP;
}