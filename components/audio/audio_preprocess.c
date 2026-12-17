#include "audio_preprocess.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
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

/* Dùng chung bảng FFT ở mức tối đa của sdkconfig để tránh xung đột với nhánh IMU */
#ifdef CONFIG_DSP_MAX_FFT_SIZE
#define AUDIO_FFT_INIT_SIZE              CONFIG_DSP_MAX_FFT_SIZE
#else
#define AUDIO_FFT_INIT_SIZE              FRAME_SIZE
#endif

_Static_assert(AUDIO_FFT_INIT_SIZE >= FRAME_SIZE,
               "CONFIG_DSP_MAX_FFT_SIZE must be >= 512 for Audio MFCC");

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

/* Bộ đệm vòng tích lũy khung (tách riêng khỏi snapshot đầu ra) */
static float s_mfcc_hist[NUM_FRAMES][NUM_MFCC];
static int64_t s_ts_hist[NUM_FRAMES];
static int s_frame_head = 0;
static int s_frame_filled = 0;
static int s_since_emit = 0;

/* Snapshot đã chốt và mutex tĩnh bảo vệ an toàn giữa 2 core */
static audio_feature_window_t s_snapshot;
static bool s_snapshot_valid = false;
static bool s_snapshot_is_new = false;
static StaticSemaphore_t s_mutex_buf;
static SemaphoreHandle_t s_mutex = NULL;

/* Trạng thái lọc DC / pre-emphasis / warm-up / lỗi mic */
static float s_dc_offset = 0.0f;
static bool s_dc_initialized = false;
static float s_preemph_prev = 0.0f;
static int s_warmup_left = WARMUP_HOPS;
static int s_hw_fault_count = 0;
static volatile bool s_mic_hw_fault = false;
static bool s_verify_mode = false;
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

static void reset_stream_state(void)
{
    memset(s_ring_buf, 0, sizeof(s_ring_buf));
    memset(s_fft_buf, 0, sizeof(s_fft_buf));
    memset(s_mfcc_hist, 0, sizeof(s_mfcc_hist));
    memset(s_ts_hist, 0, sizeof(s_ts_hist));

    s_frame_head = 0;
    s_frame_filled = 0;
    s_since_emit = 0;

    s_dc_offset = 0.0f;
    s_preemph_prev = 0.0f;

    if (s_verify_mode) {
        s_warmup_left = 0;
        s_dc_initialized = true; /* Giữ dcOffset = 0 khớp Python (dc_init=False) */
    } else {
        s_warmup_left = WARMUP_HOPS;
        s_dc_initialized = false;
    }
}

static void invalidate_snapshot_locked(void)
{
    s_snapshot_valid = false;
    s_snapshot_is_new = false;
}

esp_err_t audio_preprocess_init(void)
{
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutexStatic(&s_mutex_buf);
    }

    /* Khởi tạo bảng FFT toàn cục kích thước CONFIG_DSP_MAX_FFT_SIZE để dùng chung với IMU */
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, AUDIO_FFT_INIT_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Khởi tạo FFT (%d) thất bại: %s",
                 AUDIO_FFT_INIT_SIZE, esp_err_to_name(ret));
        return ret;
    }

    init_hamming_window();
    init_mel_filterbank();
    init_dct_matrix();

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    reset_stream_state();
    invalidate_snapshot_locked();
    s_hw_fault_count = 0;
    s_mic_hw_fault = false;
    s_initialized = true;
    xSemaphoreGive(s_mutex);

    ESP_LOGI(TAG,
             "Khởi tạo Audio DSP thành công (16kHz, %dx%d MFCC, fft_init=%d, verify=%d)",
             NUM_FRAMES, NUM_MFCC, AUDIO_FFT_INIT_SIZE, s_verify_mode ? 1 : 0);
    return ESP_OK;
}

void audio_preprocess_set_verify_mode(bool enable)
{
    if (s_mutex != NULL) {
        xSemaphoreTake(s_mutex, portMAX_DELAY);
    }

    s_verify_mode = enable;
    if (s_initialized) {
        reset_stream_state();
        invalidate_snapshot_locked();
        s_hw_fault_count = 0;
        s_mic_hw_fault = false;
    }

    if (s_mutex != NULL) {
        xSemaphoreGive(s_mutex);
    }

    ESP_LOGI(TAG, "Audio DSP verify mode: %s", enable ? "ON" : "OFF");
}

static esp_err_t compute_single_frame_mfcc(const float *frame, float *mfcc_out)
{
    /* 1. Nhân cửa sổ Hamming đối xứng và chuẩn bị mảng phức cho FFT */
    for (int i = 0; i < FRAME_SIZE; i++) {
        s_fft_buf[2 * i] = frame[i] * s_window[i];
        s_fft_buf[2 * i + 1] = 0.0f;
    }

    /* 2. Biến đổi FFT 512 điểm (SIMD esp-dsp) và kiểm tra mã lỗi */
    esp_err_t ret = dsps_fft2r_fc32(s_fft_buf, FRAME_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "dsps_fft2r_fc32 failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = dsps_bit_rev_fc32(s_fft_buf, FRAME_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "dsps_bit_rev_fc32 failed: %s", esp_err_to_name(ret));
        return ret;
    }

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
            ret = dsps_dotprod_f32(&s_power_spec[f->start_bin],
                                   &s_mel_weights[f->weight_offset],
                                   &energy,
                                   f->length);
            if (ret != ESP_OK) {
                return ret;
            }
        }
        log_mel[m] = logf(energy + LOG_EPS);
    }

    /* 5. Biến đổi DCT-II không chuẩn hóa trích xuất 13 hệ số MFCC */
    for (int c = 0; c < NUM_MFCC; c++) {
        ret = dsps_dotprod_f32(log_mel, s_dct_matrix[c], &mfcc_out[c], NUM_MEL_FILTERS);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    return ESP_OK;
}

audio_status_t audio_preprocess_push_samples(const int32_t *raw_samples,
                                             size_t num_samples,
                                             int64_t timestamp_us,
                                             bool *window_ready)
{
    if (window_ready != NULL) {
        *window_ready = false;
    }

    if (!s_initialized || s_mutex == NULL || raw_samples == NULL || num_samples != HOP_SIZE) {
        return AUDIO_ERR_INVALID_ARG;
    }

    /* Khởi tạo dcOffset từ trung bình hop đầu (bỏ qua khi VERIFY_MODE) */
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

    /* Giám sát lỗi phần cứng mic (bỏ qua khi chạy VERIFY_MODE) */
    if (!s_verify_mode) {
        float avg_energy = energy_sum / (float)HOP_SIZE;
        if (avg_energy < HW_FAULT_NORM_ENERGY_THRESHOLD) {
            if (s_hw_fault_count < HW_FAULT_CONSECUTIVE_HOPS) {
                s_hw_fault_count++;
            }
            if (s_hw_fault_count >= HW_FAULT_CONSECUTIVE_HOPS && !s_mic_hw_fault) {
                s_mic_hw_fault = true;
                ESP_LOGW(TAG, "Mic mất tín hiệu hoặc đứt dây (avg_energy=%.3e)", avg_energy);

                xSemaphoreTake(s_mutex, portMAX_DELAY);
                reset_stream_state();
                invalidate_snapshot_locked();
                xSemaphoreGive(s_mutex);
            }
            if (s_mic_hw_fault) {
                return AUDIO_ERR_MIC_DISCONNECTED;
            }
        } else {
            if (s_mic_hw_fault) {
                ESP_LOGI(TAG, "Tín hiệu mic đã phục hồi -> reset buffer và warm-up lại");
                s_hw_fault_count = 0;
                s_mic_hw_fault = false;

                xSemaphoreTake(s_mutex, portMAX_DELAY);
                reset_stream_state();
                invalidate_snapshot_locked();
                xSemaphoreGive(s_mutex);
                return AUDIO_OK;
            }
            s_hw_fault_count = 0;
        }
    }

    /* Bỏ WARMUP_HOPS hop đầu để bộ lọc DC ổn định */
    if (s_warmup_left > 0) {
        s_warmup_left--;
        return AUDIO_OK;
    }

    /* Tính MFCC vào vị trí head của bộ đệm vòng */
    esp_err_t dsp_ret = compute_single_frame_mfcc(s_ring_buf, s_mfcc_hist[s_frame_head]);
    if (dsp_ret != ESP_OK) {
        return AUDIO_ERR_DSP_FAIL;
    }

    s_ts_hist[s_frame_head] = timestamp_us;
    s_frame_head = (s_frame_head + 1) % NUM_FRAMES;
    if (s_frame_filled < NUM_FRAMES) {
        s_frame_filled++;
    }
    s_since_emit++;

    /*
     * Đủ 62 khung và qua đúng SLIDE_STEP (31) khung từ lần phát trước:
     * chốt 1 bản chụp mới vào s_snapshot (cũ -> mới) kèm timestamp.
     * Lần đầu phát ở khung 62, các lần sau mỗi 31 khung (93, 124, ...).
     */
    if (s_frame_filled == NUM_FRAMES && s_since_emit >= SLIDE_STEP) {
        s_since_emit = 0;

        xSemaphoreTake(s_mutex, portMAX_DELAY);
        for (int r = 0; r < NUM_FRAMES; r++) {
            int src_idx = (s_frame_head + r) % NUM_FRAMES;
            memcpy(s_snapshot.mfcc[r], s_mfcc_hist[src_idx], NUM_MFCC * sizeof(float));
        }
        s_snapshot.timestamp_start_us = s_ts_hist[s_frame_head];
        s_snapshot.timestamp_end_us = s_ts_hist[(s_frame_head + NUM_FRAMES - 1) % NUM_FRAMES];
        s_snapshot_valid = true;
        s_snapshot_is_new = true;
        xSemaphoreGive(s_mutex);

        if (window_ready != NULL) {
            *window_ready = true;
        }
    }

    return AUDIO_OK;
}

bool audio_preprocess_is_hw_faulted(void)
{
    return s_mic_hw_fault;
}

bool audio_preprocess_get_latest_window(audio_feature_window_t *out_window)
{
    if (!s_initialized || s_mutex == NULL || out_window == NULL) {
        return false;
    }

    bool got = false;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_snapshot_valid && s_snapshot_is_new) {
        memcpy(out_window, &s_snapshot, sizeof(*out_window));
        s_snapshot_is_new = false;
        got = true;
    }
    xSemaphoreGive(s_mutex);

    return got;
}

esp_err_t audio_preprocess_quantize_window(const audio_feature_window_t *window,
                                           int8_t *mfcc_out,
                                           const float mfcc_mean[AUDIO_NUM_MFCC],
                                           const float mfcc_std[AUDIO_NUM_MFCC],
                                           float input_scale,
                                           int32_t input_zero_point)
{
    if (window == NULL || mfcc_out == NULL ||
        mfcc_mean == NULL || mfcc_std == NULL ||
        input_scale <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }

    for (int f = 0; f < NUM_FRAMES; f++) {
        for (int c = 0; c < NUM_MFCC; c++) {
            float std_c = (fabsf(mfcc_std[c]) < 1e-6f) ? 1.0f : mfcc_std[c];
            float norm_val = (window->mfcc[f][c] - mfcc_mean[c]) / std_c;
            long q_val = lroundf(norm_val / input_scale + (float)input_zero_point);

            if (q_val > 127) {
                q_val = 127;
            } else if (q_val < -128) {
                q_val = -128;
            }

            mfcc_out[f * NUM_MFCC + c] = (int8_t)q_val;
        }
    }

    return ESP_OK;
}

esp_err_t audio_preprocess_get_features(float *mfcc_out, size_t output_length)
{
    if (!s_initialized || s_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const size_t required = NUM_FRAMES * NUM_MFCC;
    if (mfcc_out == NULL || output_length < required) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_snapshot_valid) {
        memcpy(mfcc_out, s_snapshot.mfcc, required * sizeof(float));
        ret = ESP_OK;
    }
    xSemaphoreGive(s_mutex);

    return ret;
}

esp_err_t audio_preprocess_quantize(int8_t *mfcc_out,
                                    const float mfcc_mean[AUDIO_NUM_MFCC],
                                    const float mfcc_std[AUDIO_NUM_MFCC],
                                    float input_scale,
                                    int32_t input_zero_point)
{
    if (!s_initialized || s_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (mfcc_out == NULL || mfcc_mean == NULL || mfcc_std == NULL || input_scale <= 0.0f) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_snapshot_valid) {
        ret = audio_preprocess_quantize_window(&s_snapshot,
                                               mfcc_out,
                                               mfcc_mean,
                                               mfcc_std,
                                               input_scale,
                                               input_zero_point);
    }
    xSemaphoreGive(s_mutex);

    return ret;
}