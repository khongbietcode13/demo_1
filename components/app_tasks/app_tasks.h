#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "esp_err.h"
#include "data_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t app_tasks_start(data_buffer_t *buf);

#ifdef __cplusplus
}
#endif

#endif // APP_TASKS_H