idf_component_register(
    SRCS "sensor_hub.c"
    INCLUDE_DIRS "."
    REQUIRES
        data_buffer
        bmi160
        mic
        freertos
        log
)