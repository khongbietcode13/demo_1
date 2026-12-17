#ifndef SENSOR_HUB_H
#define SENSOR_HUB_H

#include "esp_err.h"
#include "data_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t sensor_hub_start(data_buffer_t *buf);

#ifdef __cplusplus
}
#endif

#endif // SENSOR_HUB_H