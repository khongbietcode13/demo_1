idf_component_register(
    SRCS "app_tasks.c"
    INCLUDE_DIRS "."
    REQUIRES
        data_buffer
        bmi160
        mic
        audio
        imu
        freertos
        log
)