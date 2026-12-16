# Sensor pipeline changes

- BMI160 driver publishes six-axis samples and timestamps to a FreeRTOS queue.
- INMP441 driver publishes complete 256-sample PCM16 blocks and timestamps to a FreeRTOS no-split ring buffer.
- Main consumes both buffers and feeds the independent IMU/audio preprocessing pipelines.
- Audio MFCC windows are assembled from 256-sample hops; the 512-sample FFT frame remains internal to audio preprocessing.
- IMU windows contain 128 samples with a 64-sample stride. The included feature extractor emits six statistics per channel (36 total).

## Must verify against the trained model / hardware

1. BMI160 ODR and task period are set to 50 Hz to match the SOS filter coefficients in `imu_preprocess.c`. Confirm the actual sensor ODR and timing on hardware.
2. Replace `CHANNEL_MEAN` and `CHANNEL_STD` with the exact training-set values and verify channel order and units.
3. The 36-feature definition/order (mean, std, min, max, RMS, range per channel) must exactly match training.
4. INMP441 data is shifted right by 16 to obtain signed PCM16 from the left-aligned 24-bit I2S slot. Confirm this with captured samples on the actual I2S configuration.
5. Audio normalization and quantization must use the model's actual training/export parameters. The main task currently produces float MFCC values; it does not invoke an AI model because the model input contract is not present in the supplied source dump.
6. Check I2S channel selection and GPIO mapping against the physical board.
