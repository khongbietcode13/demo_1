idf_component_register(
    SRCS "sensor_hub.c"
    INCLUDE_DIRS "."
    REQUIRES bmi160 mic driver freertos
)