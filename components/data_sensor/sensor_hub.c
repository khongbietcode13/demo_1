#include "sensor_hub.h"

void sensor_hub_start(sensor_data_t *data_ptr) {
    if (!data_ptr) return;

    bmi160_start_task(&data_ptr->accel_raw,
                      &data_ptr->gyro_raw,
                      &data_ptr->accel_g,
                      &data_ptr->gyro_dps,
                      &data_ptr->bmi_ready);

    mic_start_task(data_ptr->mic_buf,
                   MIC_BUFFER_SIZE,
                   &data_ptr->mic_ready);
}