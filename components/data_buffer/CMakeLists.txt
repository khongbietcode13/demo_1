idf_component_register(
    SRCS "data_buffer.c"
    INCLUDE_DIRS "."
    REQUIRES
        bmi160
        mic
        freertos
        log
)