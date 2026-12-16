idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES data_sensor bmi160 mic audio imu esp-dsp
)
