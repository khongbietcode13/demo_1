idf_component_register(
    SRCS "mic.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer freertos log
)