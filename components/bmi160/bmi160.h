#ifndef BMI160_H
#define BMI160_H

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

/* ================= CẤU HÌNH PHẦN CỨNG I2C ================= */
#define BMI160_I2C_PORT         I2C_NUM_0
#define BMI160_I2C_SDA_PIN      GPIO_NUM_21
#define BMI160_I2C_SCL_PIN      GPIO_NUM_22
#define BMI160_I2C_FREQ_HZ      400000      // 400kHz Fast Mode
#define BMI160_SAMPLE_PERIOD_MS 10          // Chu kỳ đọc 10ms (100Hz)

#define BMI160_ADDR_PRIMARY     0x68        // Chân SAO nối GND
#define BMI160_ADDR_SECONDARY   0x69        // Chân SAO nối VCC

/* ================= THANH GHI & LỆNH BMI160 ================= */
#define BMI160_CHIP_ID          0xD1
#define BMI160_REG_CHIP_ID      0x00
#define BMI160_REG_GYRO_DATA    0x0C
#define BMI160_REG_ACCEL_DATA   0x12
#define BMI160_REG_CMD          0x7E

#define BMI160_CMD_ACCEL_NORMAL 0x11
#define BMI160_CMD_GYRO_NORMAL  0x15
#define BMI160_CMD_SOFT_RESET   0xB6

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} bmi160_raw_data_t;

typedef struct {
    float x;
    float y;
    float z;
} bmi160_vec3_t;

bool bmi160_start_task(bmi160_raw_data_t *accel_raw_out,
                       bmi160_raw_data_t *gyro_raw_out,
                       bmi160_vec3_t *accel_g_out,
                       bmi160_vec3_t *gyro_dps_out,
                       volatile bool *ready_flag);

#endif // BMI160_H