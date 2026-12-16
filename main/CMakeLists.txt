idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES data_sensor esp-dsp imu_preprocess
)