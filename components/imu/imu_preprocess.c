#include "imu_preprocess.h"
#include <math.h>
#include <string.h>

#define EPSILON 1e-6f

// Butterworth low-pass bậc 3, fs = 50 Hz, fc = 15 Hz
static const float SOS[2][6] = {
    {0.25691560f, 0.51383120f, 0.25691560f,
     1.0f, 0.15838444f, 0.0f},

    {1.0f, 1.0f, 0.0f,
     1.0f, 0.41885608f, 0.35544676f}
};

// Trạng thái khởi tạo tương ứng sosfilt_zi() của SciPy
static const float ZI[2][2] = {
    {0.63023582f, 0.25691560f},
    {0.11284858f, -0.35544676f}
};

// Thay bằng mean/std tính từ tập Train thực tế
static const float CHANNEL_MEAN[6] = {
    0.150f, -9.520f, 1.240f,
    0.120f, -0.180f, 0.040f
};

static const float CHANNEL_STD[6] = {
    3.850f, 4.620f, 3.910f,
    45.20f, 52.10f, 38.60f
};

typedef struct {
    float z[2][2];
    int initialized;
} sos_filter_t;

static sos_filter_t filters[IMU_CHANNELS];

static float window[IMU_WINDOW_SIZE][IMU_CHANNELS];
static float filtered_window[IMU_WINDOW_SIZE][IMU_CHANNELS];

static int sample_count = 0;

void imu_preprocess_init(void)
{
    memset(filters, 0, sizeof(filters));
    memset(window, 0, sizeof(window));
    memset(filtered_window, 0, sizeof(filtered_window));

    sample_count = 0;
}

// Lọc một mẫu của một kênh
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
        float b0 = SOS[s][0];
        float b1 = SOS[s][1];
        float b2 = SOS[s][2];

        float a1 = SOS[s][4];
        float a2 = SOS[s][5];

        float y = b0 * x + f->z[s][0];

        f->z[s][0] = b1 * x - a1 * y + f->z[s][1];
        f->z[s][1] = b2 * x - a2 * y;

        x = y;
    }

    return x;
}

// Chuẩn hóa Z-score
static float normalize(float value, int channel)
{
    float std = CHANNEL_STD[channel];

    if (fabsf(std) < EPSILON) {
        std = 1.0f;
    }

    return (value - CHANNEL_MEAN[channel]) / std;
}

// Đưa một mẫu IMU vào pipeline
int imu_preprocess_push(
    const float raw[IMU_CHANNELS],
    float output[IMU_WINDOW_SIZE][IMU_CHANNELS])
{
    if (raw == NULL || output == NULL) {
        return 0;
    }

    for (int c = 0; c < IMU_CHANNELS; c++) {
        float filtered = lowpass_filter(c, raw[c]);

        filtered_window[sample_count][c] = filtered;
        window[sample_count][c] = normalize(filtered, c);
    }

    sample_count++;

    if (sample_count < IMU_WINDOW_SIZE) {
        return 0;
    }

    memcpy(
        output,
        window,
        sizeof(float) * IMU_WINDOW_SIZE * IMU_CHANNELS
    );

    // Cửa sổ trượt 50%: giữ lại 64 mẫu cuối
    memmove(
        window,
        &window[IMU_STRIDE],
        sizeof(float) * (IMU_WINDOW_SIZE - IMU_STRIDE)
                              * IMU_CHANNELS
    );

    memmove(
        filtered_window,
        &filtered_window[IMU_STRIDE],
        sizeof(float) * (IMU_WINDOW_SIZE - IMU_STRIDE)
                              * IMU_CHANNELS
    );

    sample_count = IMU_WINDOW_SIZE - IMU_STRIDE;

    return 1;
}