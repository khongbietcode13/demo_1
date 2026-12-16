#ifndef IMU_PREPROCESS_H
#define IMU_PREPROCESS_H

#include <stdint.h>

#define IMU_CHANNELS 6
#define IMU_WINDOW_SIZE 128
#define IMU_STRIDE 64
#define IMU_FEATURES 36

typedef struct {
    float mean[IMU_CHANNELS];
    float std[IMU_CHANNELS];
} imu_normalizer_t;

void imu_preprocess_init(void);

int imu_preprocess_push(
    const float raw[IMU_CHANNELS],
    float output[IMU_WINDOW_SIZE][IMU_CHANNELS]
);

void imu_extract_features(
    float window[IMU_WINDOW_SIZE][IMU_CHANNELS],
    float features[IMU_FEATURES]
);

#endif
