idf_component_register(SRCS "bmi160.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_driver_gpio esp_timer freertos log)