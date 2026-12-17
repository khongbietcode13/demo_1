#ifndef BMI160_H
#define BMI160_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "hal/i2c_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BMI160_I2C_PORT         I2C_NUM_0
#define BMI160_I2C_SDA_PIN      GPIO_NUM_8
#define BMI160_I2C_SCL_PIN      GPIO_NUM_9
#define BMI160_I2C_FREQ_HZ      400000
#define BMI160_I2C_TIMEOUT_MS   100
#define BMI160_ADDR_PRIMARY     0x68
#define BMI160_ADDR_SECONDARY   0x69
#define BMI160_CHIP_ID          0xD1
#define BMI160_REG_CHIP_ID      0x00
#define BMI160_REG_GYR_DATA     0x0C
#define BMI160_REG_ACC_CONF     0x40
#define BMI160_REG_ACC_RANGE    0x41
#define BMI160_REG_GYR_CONF     0x42
#define BMI160_REG_GYR_RANGE    0x43
#define BMI160_REG_CMD          0x7E
#define BMI160_CMD_SOFT_RESET   0xB6
#define BMI160_CMD_ACCEL_NORMAL 0x11
#define BMI160_CMD_GYRO_NORMAL  0x15
#define BMI160_SAMPLE_RATE_HZ   50
#define BMI160_SAMPLE_PERIOD_MS (1000 / BMI160_SAMPLE_RATE_HZ)

#define BMI160_GRAVITY_MPS2     9.80665f
#define BMI160_ACCEL_LSB_PER_G  16384.0f
#define BMI160_GYRO_LSB_PER_DPS 16.4f

typedef struct {
    int16_t x, y, z;
} bmi160_raw_data_t;

typedef struct {
    float x, y, z;
} bmi160_vec3_t;

typedef struct {
    int64_t timestamp_us;
    float channels[6]; /* ax, ay, az in m/s^2; gx, gy, gz in dps */
} bmi160_sample_t;

bool bmi160_start_task(QueueHandle_t sample_queue);
void bmi160_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* BMI160_H */