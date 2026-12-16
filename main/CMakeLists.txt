idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES audio data_sensor bmi160 esp-dsp imu_preprocess
)