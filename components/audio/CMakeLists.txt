idf_component_register(
    SRCS "audio_preprocess.c"
    INCLUDE_DIRS "."
    REQUIRES esp-dsp freertos log
)