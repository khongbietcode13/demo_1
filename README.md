# Demo 1 — Thu thập & Tiền xử lý dữ liệu Cảm biến (ESP32-S3)

Dự án ESP-IDF trên **ESP32-S3** thực hiện thu thập đồng thời dữ liệu chuyển động từ cảm biến **BMI160 (IMU)** và âm thanh từ **Microphone I2S**, đưa qua bộ đệm dùng chung (`Queue` / `RingBuffer`) và tiền xử lý đặc trưng (IMU features, MFCC) trong task FreeRTOS riêng biệt. Cấu trúc mã nguồn được module hóa sẵn sàng để tích hợp tầng suy luận AI (`ai_inference`) ở giai đoạn tiếp theo.

## Kiến trúc hệ thống
![Sơ đồ kiến trúc firmware](architecture.png)
Luồng dữ liệu chính đi qua các lớp độc lập:

1. **Hardware Drivers (`bmi160`, `mic`):** Giao tiếp phần cứng I2C/SPI với BMI160 và I2S với microphone.
2. **`data_sensor` (`sensor_hub`):** Khởi chạy các task đọc cảm biến và đẩy dữ liệu thô vào bộ đệm.
3. **`data_buffer`:** Quản lý bộ nhớ dùng chung an toàn luồng gồm `imu_queue` (`bmi160_sample_t`) và `audio_ring_buffer` (`mic_audio_block_t`).
4. **`app_tasks`:** Chạy task `app_infer_task` (ghim trên Core 1), nhận dữ liệu từ bộ đệm, gọi module tiền xử lý `imu_preprocess` / `audio_preprocess` và ghi log trạng thái (`ESP_LOGI`).
5. **`ai_inference` (Dự kiến / Tùy chọn):** Tách riêng để gắn model TFLite Micro / ESP-NN khi sẵn sàng. Hiện tại chưa liên kết vào quá trình build.
6. **`main` (`app_main`):** Khởi tạo theo thứ tự các module tiền xử lý → bộ đệm → `sensor_hub` → `app_tasks`.

## Cấu trúc thư mục

```text
demo_1/
├── main/
│   ├── main.c                  # Điểm vào chương trình, khởi tạo toàn hệ thống
│   └── CMakeLists.txt
│
├── components/
│   ├── bmi160/                 # Driver cảm biến IMU BMI160
│   │   ├── bmi160.c
│   │   └── bmi160.h
│   │
│   ├── mic/                    # Driver thu âm Microphone I2S
│   │   ├── mic.c
│   │   └── mic.h
│   │
│   ├── data_sensor/            # Quản lý khởi chạy các task đọc cảm biến
│   │   ├── sensor_hub.c
│   │   ├── sensor_hub.h
│   │   └── CMakeLists.txt
│   │
│   ├── data_buffer/            # Quản lý IMU Queue & Audio RingBuffer dùng chung
│   │   ├── data_buffer.c
│   │   ├── data_buffer.h
│   │   └── CMakeLists.txt
│   │
│   ├── app_tasks/              # Task FreeRTOS xử lý dữ liệu & trích xuất đặc trưng
│   │   ├── app_tasks.c
│   │   ├── app_tasks.h
│   │   └── CMakeLists.txt
│   │
│   ├── imu/                    # Tiền xử lý & trích xuất đặc trưng IMU
│   │   └── imu_preprocess.c
│   │
│   ├── audio/                  # Tiền xử lý âm thanh & trích xuất MFCC (esp-dsp)
│   │   └── audio_preprocess.c
│   │
│   └── ai_inference/           # (Tùy chọn / Chưa kích hoạt) Module suy luận AI
│
└── sdkconfig