idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        data_buffer
        data_sensor
        app_tasks
        audio
        imu
        log
)