#include "audio_preprocess.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_dsp.h"

static const char *TAG = "AUDIO_DSP";

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define SAMPLE_RATE     16000
#define FRAME_SIZE      512     // 32ms
#define HOP_SIZE        256     // 16ms
#define NUM_MEL_FILTERS 26
#define NUM_MFCC        13
#define NUM_FRAMES      62      // ~1 giÃ¢y (62 * 16ms = 992ms)
#define SLIDE_STEP      31      // TrÆ°á»£t 0.5 giÃ¢y
#define PRE_EMPH_ALPHA  0.97f

// Bá»™ Ä‘á»‡m ná»™i bá»™ cÄƒn chá»‰nh 16-byte cho tá»‘i Æ°u SIMD ESP32
__attribute__((aligned(16))) static float s_ring_buf[FRAME_SIZE];
__attribute__((aligned(16))) static float s_window[FRAME_SIZE];
__attribute__((aligned(16))) static float s_fft_buf[FRAME_SIZE * 2];
__attribute__((aligned(16))) static float s_power_spec[FRAME_SIZE / 2 + 1];

static float s_mel_fb[NUM_MEL_FILTERS][FRAME_SIZE / 2 + 1];
static float s_dct_matrix[NUM_MFCC][NUM_MEL_FILTERS];
static float s_mfcc_window[NUM_FRAMES][NUM_MFCC];

static float s_dc_prev_x = 0.0f;
static float s_dc_prev_y = 0.0f;
static float s_preemph_prev = 0.0f;
static int s_frame_count = 0;
static bool s_initialized = false;

static inline float hz_to_mel(float hz) {
    return 2595.0f * log10f(1.0f + hz / 700.0f);
}

static inline float mel_to_hz(float mel) {
    return 700.0f * (powf(10.0f, mel / 2595.0f) - 1.0f);
}

static void init_mel_filterbank(void) {
    const int n_fft_bins = FRAME_SIZE / 2 + 1;
    float mel_min = hz_to_mel(0.0f);
    float mel_max = hz_to_mel((float)SAMPLE_RATE / 2.0f);

    float mel_points[NUM_MEL_FILTERS + 2];
    int bin_points[NUM_MEL_FILTERS + 2];

    for (int i = 0; i < NUM_MEL_FILTERS + 2; i++) {
        mel_points[i] = mel_min + (mel_max - mel_min) * i / (NUM_MEL_FILTERS + 1);
        float hz = mel_to_hz(mel_points[i]);
        bin_points[i] = (int)floorf((FRAME_SIZE + 1) * hz / SAMPLE_RATE);
    }

    memset(s_mel_fb, 0, sizeof(s_mel_fb));
    for (int m = 1; m <= NUM_MEL_FILTERS; m++) {
        int left = bin_points[m - 1];
        int center = bin_points[m];
        int right = bin_points[m + 1];

        for (int k = left; k < center && k < n_fft_bins; k++) {
            if (center != left) {
                s_mel_fb[m - 1][k] = (float)(k - left) / (float)(center - left);
            }
        }
        for (int k = center; k <= right && k < n_fft_bins; k++) {
            if (right != center) {
                s_mel_fb[m - 1][k] = (float)(right - k) / (float)(right - center);
            }
        }
    }
}

static void init_dct_matrix(void) {
    float scale = sqrtf(2.0f / (float)NUM_MEL_FILTERS);
    for (int i = 0; i < NUM_MFCC; i++) {
        for (int j = 0; j < NUM_MEL_FILTERS; j++) {
            s_dct_matrix[i][j] = scale * cosf((float)M_PI * i * (j + 0.5f) / (float)NUM_MEL_FILTERS);
        }
    }
}

esp_err_t audio_preprocess_init(void) {
    esp_err_t ret = dsps_fft2r_init_fc32(NULL, FRAME_SIZE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Khá»Ÿi táº¡o FFT tháº¥t báº¡i: %d", ret);
        return ret;
    }

    dsps_wind_hann_f32(s_window, FRAME_SIZE);
    init_mel_filterbank();
    init_dct_matrix();

    memset(s_ring_buf, 0, sizeof(s_ring_buf));
    memset(s_mfcc_window, 0, sizeof(s_mfcc_window));
    s_dc_prev_x = 0.0f;
    s_dc_prev_y = 0.0f;
    s_preemph_prev = 0.0f;
    s_frame_count = 0;
    s_initialized = true;

    ESP_LOGI(TAG, "Khá»Ÿi táº¡o Audio DSP thÃ nh cÃ´ng (16kHz, 62x13 MFCC)");
    return ESP_OK;
}

static void compute_single_frame_mfcc(const float *frame, float *mfcc_out) {
    // 1. NhÃ¢n cá»­a sá»• + chuáº©n bá»‹ máº£ng phá»©c cho FFT
    for (int i = 0; i < FRAME_SIZE; i++) {
        s_fft_buf[2 * i] = frame[i] * s_window[i];
        s_fft_buf[2 * i + 1] = 0.0f;
    }

    // 2. Biáº¿n Ä‘á»•i FFT 512 Ä‘iá»ƒm (SIMD)
    dsps_fft2r_fc32(s_fft_buf, FRAME_SIZE);
    dsps_bit_rev_fc32(s_fft_buf, FRAME_SIZE);

    // 3. TÃ­nh phá»• cÃ´ng suáº¥t (Power Spectrum)
    const int n_fft_bins = FRAME_SIZE / 2 + 1;
    for (int i = 0; i < n_fft_bins; i++) {
        float re = s_fft_buf[2 * i];
        float im = s_fft_buf[2 * i + 1];
        s_power_spec[i] = (re * re + im * im) / (float)FRAME_SIZE;
    }

    // 4. Lá»c qua Mel Filterbank vÃ  láº¥y Log
    float log_mel[NUM_MEL_FILTERS];
    for (int m = 0; m < NUM_MEL_FILTERS; m++) {
        float energy = 0.0f;
        dsps_dotprod_f32(s_power_spec, s_mel_fb[m], &energy, n_fft_bins);
        if (energy < 1e-10f) {
            energy = 1e-10f;
        }
        log_mel[m] = logf(energy);
    }

    // 5. Biáº¿n Ä‘á»•i DCT-II trÃ­ch xuáº¥t 13 há»‡ sá»‘ MFCC
    for (int i = 0; i < NUM_MFCC; i++) {
        dsps_dotprod_f32(log_mel, s_dct_matrix[i], &mfcc_out[i], NUM_MEL_FILTERS);
    }
}

audio_status_t audio_preprocess_push_samples(const int16_t *samples, size_t num_samples, bool *window_ready) {
    if (!s_initialized || samples == NULL || num_samples != HOP_SIZE) {
        if (window_ready) *window_ready = false;
        return AUDIO_ERR_INVALID_ARG;
    }

    // Dá»‹ch ná»­a sau cá»§a buffer sang ná»­a Ä‘áº§u (overlap 50%)
    memmove(s_ring_buf, &s_ring_buf[HOP_SIZE], HOP_SIZE * sizeof(float));

    float frame_energy = 0.0f;
    for (size_t i = 0; i < HOP_SIZE; i++) {
        // Chuáº©n hÃ³a int16 -> [-1.0, 1.0]
        float x = (float)samples[i] / 32768.0f;

        // Khá»­ trÃ´i DC (IIR High-pass: y[n] = x[n] - x[n-1] + 0.995 * y[n-1])
        float dc_clean = x - s_dc_prev_x + 0.995f * s_dc_prev_y;
        s_dc_prev_x = x;
        s_dc_prev_y = dc_clean;

        // Lá»c nháº¥n máº¡nh táº§n sá»‘ cao Pre-emphasis
        float pre_emph = dc_clean - PRE_EMPH_ALPHA * s_preemph_prev;
        s_preemph_prev = dc_clean;

        s_ring_buf[HOP_SIZE + i] = pre_emph;
        frame_energy += dc_clean * dc_clean;
    }
    (void)frame_energy; /* Silence is valid audio, not proof of a disconnected mic. */

    // TrÃ­ch xuáº¥t MFCC cho khung hiá»‡n táº¡i
    compute_single_frame_mfcc(s_ring_buf, s_mfcc_window[s_frame_count]);
    s_frame_count++;

    if (s_frame_count >= NUM_FRAMES) {
        if (window_ready) *window_ready = true;
        return AUDIO_OK;
    }

    if (window_ready) *window_ready = false;
    return AUDIO_OK;
}

void audio_preprocess_get_features(float *mfcc_out, size_t output_length)
{
    const size_t required = NUM_FRAMES * NUM_MFCC;
    if (mfcc_out == NULL || output_length < required || s_frame_count < NUM_FRAMES) return;
    memcpy(mfcc_out, s_mfcc_window, required * sizeof(float));
    memmove(s_mfcc_window[0], s_mfcc_window[SLIDE_STEP],
            (NUM_FRAMES - SLIDE_STEP) * NUM_MFCC * sizeof(float));
    s_frame_count = NUM_FRAMES - SLIDE_STEP;
}

void audio_preprocess_quantize(int8_t *mfcc_out, float input_scale, int32_t input_zero_point) {
    const int total_elements = NUM_FRAMES * NUM_MFCC; // 62 * 13 = 806
    const float *flat_mfcc = &s_mfcc_window[0][0];

    // 1. TÃ­nh Mean
    float sum = 0.0f;
    for (int i = 0; i < total_elements; i++) {
        sum += flat_mfcc[i];
    }
    float mean = sum / (float)total_elements;

    // 2. TÃ­nh Standard Deviation
    float sq_diff_sum = 0.0f;
    for (int i = 0; i < total_elements; i++) {
        float diff = flat_mfcc[i] - mean;
        sq_diff_sum += diff * diff;
    }
    float std_dev = sqrtf(sq_diff_sum / (float)total_elements);
    if (std_dev < 1e-6f) {
        std_dev = 1e-6f;
    }

    // 3. Chuáº©n hÃ³a Z-score vÃ  lÆ°á»£ng tá»­ hÃ³a sang int8 [-128, 127]
    for (int i = 0; i < total_elements; i++) {
        float norm_val = (flat_mfcc[i] - mean) / std_dev;
        int32_t q_val = (int32_t)roundf(norm_val / input_scale) + input_zero_point;

        if (q_val > 127) q_val = 127;
        else if (q_val < -128) q_val = -128;

        mfcc_out[i] = (int8_t)q_val;
    }

    // 4. TrÆ°á»£t cá»­a sá»• 31 khung (~0.5 giÃ¢y) Ä‘á»ƒ chuáº©n bá»‹ cho láº§n suy luáº­n tiáº¿p theo
    memmove(s_mfcc_window[0], s_mfcc_window[SLIDE_STEP], (NUM_FRAMES - SLIDE_STEP) * NUM_MFCC * sizeof(float));
    s_frame_count = NUM_FRAMES - SLIDE_STEP;
}
