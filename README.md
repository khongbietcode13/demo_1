# Hệ Thống Thu Thập Đa Cảm Biến & Tiền Xử Lý Edge AI trên ESP32 (ESP-IDF)

Dự án xây dựng firmware nhúng thời gian thực trên nền tảng **ESP-IDF** phục vụ thu thập đồng bộ dữ liệu đa cảm biến (**Âm thanh I2S** + **Quán tính 6 trục IMU BMI160**), tiền xử lý tín hiệu số tối ưu hóa SIMD (`esp-dsp`) và lượng tử hóa `int8` để đưa vào suy luận mạng nơ-ron (`esp-nn`) trực tiếp trên vi điều khiển ESP32 / ESP32-S3.

---

## 1. Tính Năng Chính

* **Thu thập dữ liệu đa luồng (FreeRTOS):**
  * **Âm thanh (I2S Micro - INMP441 / ICS-43434):** Lấy mẫu ở tần số **16 kHz** (16-bit PCM), xuất dữ liệu theo từng khối 256 mẫu (16 ms).
  * **Chuyển động (Bosch BMI160):** Giao tiếp I2C tốc độ cao (400 kHz), tự động nhận diện địa chỉ (`0x68` / `0x69`) và kiểm tra `CHIP_ID` (`0xD1`), đọc dữ liệu gia tốc ($\pm 2g$) và con quay hồi chuyển ($\pm 2000\text{ dps}$) ở tần số **100 Hz** trên Core 0.
* **Pipeline Trích Xuất Đặc Trưng Âm Thanh (MFCC - `esp-dsp`):**
  * Khử trôi DC bằng bộ lọc thông cao IIR và lọc nhấn mạnh tần số cao Pre-emphasis ($\alpha = 0.97$).
  * Giám sát năng lượng khung tín hiệu để cảnh báo lỗi mất kết nối / đứt dây micro theo thời gian thực.
  * Phân khung 512 mẫu (32 ms) với độ chồng lấp 50% (bước nhảy 256 mẫu / 16 ms), nhân cửa sổ Hamming/Hann, biến đổi FFT 512 điểm, lọc qua 26 kênh Mel Filterbank, nén logarit và biến đổi DCT-II để trích xuất **13 hệ số MFCC**.
  * Tích lũy cửa sổ trượt **62 khung** (~1 giây, trượt mỗi 31 khung ~0.5 giây), chuẩn hóa Z-score và lượng tử hóa sang mảng `int8_t` kích thước `[62 × 13]` (**806 bytes**).
* **Sẵn sàng suy luận mạng nơ-ron (`esp-nn`):**
  * Tích hợp thư viện nhân tính toán mạng nơ-ron lượng tử hóa `int8` (Conv2D, DepthwiseConv2D, FullyConnected, Pooling, Softmax, ReLU6, HardSwish) hỗ trợ tập lệnh vector SIMD trên ESP32-S3 / ESP32-P4.

---

## 2. Cấu Trúc Thư Mục Dự Án

```text
demo_1/
├── CMakeLists.txt                  # Cấu hình build cấp dự án ESP-IDF
├── README.md                       # Tài liệu hướng dẫn dự án
├── main/
│   ├── CMakeLists.txt              # Khai báo phụ thuộc các component cho main
│   └── main.c                      # Vòng lặp điều phối chính (DSP & chuẩn bị tensor đầu vào)
└── components/
    ├── audio/                      # Tiền xử lý âm thanh & trích xuất MFCC (esp-dsp)
    │   ├── CMakeLists.txt
    │   ├── audio_preprocess.h
    │   └── audio_preprocess.c
    ├── bmi160/                     # Driver I2C cho cảm biến IMU 6 trục BMI160
    │   ├── CMakeLists.txt
    │   ├── bmi160.h
    │   └── bmi160.c
    ├── data_sensor/                # Trung tâm quản lý & đồng bộ dữ liệu cảm biến
    │   ├── CMakeLists.txt
    │   ├── sensor_hub.h
    │   └── sensor_hub.c
    ├── mic/                        # Driver I2S thu âm từ micro
    ├── imu_preprocess/             # Tiền xử lý chuỗi dữ liệu gia tốc & con quay hồi chuyển
    └── espnn/                      # Thư viện nhân mạng nơ-ron lượng tử hóa int8 (ESP-NN)