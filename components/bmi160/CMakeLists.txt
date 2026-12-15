idf_component_register(
    SRCS "bmi160.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2c driver
)