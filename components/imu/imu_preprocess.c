#include "imu_preprocess.h"
#include <math.h>
#include <string.h>

#define EPSILON 1e-6f

/* Coefficients below are designed for fs=50 Hz, fc=15 Hz (3rd-order Butterworth). */
static const float SOS[2][6] = {
    {0.25691560f, 0.51383120f, 0.25691560f, 1.0f, 0.15838444f, 0.0f},
    {1.0f, 1.0f, 0.0f, 1.0f, 0.41885608f, 0.35544676f}
};
static const float ZI[2][2] = {
    {0.63023582f, 0.25691560f},
    {0.11284858f, -0.35544676f}
};

/*
 * Units: ax, ay, az in m/s^2; gx, gy, gz in dps (matches bmi160.c).
 * Thay các giá trị này bằng mean/std thực tế tính từ tập huấn luyện.
 */
static const float CHANNEL_MEAN[6] = {0.150f, -9.520f, 1.240f, 0.120f, -0.180f, 0.040f};
static const float CHANNEL_STD[6] = {3.850f, 4.620f, 3.910f, 45.20f, 52.10f, 38.60f};

typedef struct {
    float z[2][2];
    int initialized;
} sos_filter_t;

static sos_filter_t filters[IMU_CHANNELS];
static float window[IMU_WINDOW_SIZE][IMU_CHANNELS];
static int sample_count;

void imu_preprocess_init(void)
{
    memset(filters, 0, sizeof(filters));
    memset(window, 0, sizeof(window));
    sample_count = 0;
}

static float lowpass_filter(int channel, float input)
{
    sos_filter_t *f = &filters[channel];
    if (!f->initialized) {
        for (int s = 0; s < 2; s++) {
            f->z[s][0] = ZI[s][0] * input;
            f->z[s][1] = ZI[s][1] * input;
        }
        f->initialized = 1;
    }
    float x = input;
    for (int s = 0; s < 2; s++) {
        float y = SOS[s][0] * x + f->z[s][0];
        f->z[s][0] = SOS[s][1] * x - SOS[s][4] * y + f->z[s][1];
        f->z[s][1] = SOS[s][2] * x - SOS[s][5] * y;
        x = y;
    }
    return x;
}

int imu_preprocess_push(const float raw[IMU_CHANNELS],
                        float output[IMU_WINDOW_SIZE][IMU_CHANNELS])
{
    if (raw == NULL || output == NULL || sample_count >= IMU_WINDOW_SIZE) {
        return 0;
    }
    for (int c = 0; c < IMU_CHANNELS; c++) {
        float filtered = lowpass_filter(c, raw[c]);
        float std = fabsf(CHANNEL_STD[c]) < EPSILON ? 1.0f : CHANNEL_STD[c];
        window[sample_count][c] = (filtered - CHANNEL_MEAN[c]) / std;
    }
    sample_count++;
    if (sample_count < IMU_WINDOW_SIZE) {
        return 0;
    }

    memcpy(output, window, sizeof(window));
    memmove(window, &window[IMU_STRIDE],
            sizeof(float) * (IMU_WINDOW_SIZE - IMU_STRIDE) * IMU_CHANNELS);
    sample_count = IMU_WINDOW_SIZE - IMU_STRIDE;
    return 1;
}

/* 6 statistics per channel = 36 features: mean, std, min, max, rms, range. */
void imu_extract_features(float data[IMU_WINDOW_SIZE][IMU_CHANNELS],
                          float features[IMU_FEATURES])
{
    if (data == NULL || features == NULL) {
        return;
    }
    int k = 0;
    for (int c = 0; c < IMU_CHANNELS; c++) {
        float sum = 0.0f;
        float sum_sq = 0.0f;
        float min_v = data[0][c];
        float max_v = data[0][c];

        for (int i = 0; i < IMU_WINDOW_SIZE; i++) {
            float v = data[i][c];
            sum += v;
            sum_sq += v * v;
            if (v < min_v) {
                min_v = v;
            }
            if (v > max_v) {
                max_v = v;
            }
        }

        float mean = sum / (float)IMU_WINDOW_SIZE;

        /* Tính phương sai 2 lượt để tránh sai số triệt tiêu trên float32 */
        float var_sum = 0.0f;
        for (int i = 0; i < IMU_WINDOW_SIZE; i++) {
            float diff = data[i][c] - mean;
            var_sum += diff * diff;
        }
        float variance = var_sum / (float)IMU_WINDOW_SIZE;

        features[k++] = mean;
        features[k++] = sqrtf(variance);
        features[k++] = min_v;
        features[k++] = max_v;
        features[k++] = sqrtf(sum_sq / (float)IMU_WINDOW_SIZE);
        features[k++] = max_v - min_v;
    }
}