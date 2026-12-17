# DEMO 1: Thu thập & Tiền xử lý đa cảm biến (BMI160 + INMP441)

Firmware ESP-IDF v5.x (mục tiêu **ESP32-S3**) thu thập dữ liệu từ cảm biến quán tính **BMI160** (I2C) và micro **INMP441** (I2S), trích xuất đặc trưng thống kê IMU và MFCC âm thanh (khớp pipeline `FINAL3`).

---

## 1. Sơ đồ kiến trúc

![Kiến trúc hệ thống Demo 1](architecture.png)

## 2. Cây kiến trúc các file

```text
demo_1/
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml
│   └── main.c                      # Điểm vào, khởi tạo theo thứ tự & rollback nếu lỗi
└── components/
    ├── app_tasks/
    │   ├── CMakeLists.txt
    │   ├── app_tasks.h
    │   └── app_tasks.c             # preprocess_task (Core 1): gom mẫu IMU & Audio, gọi DSP
    ├── audio/
    │   ├── CMakeLists.txt
    │   ├── audio_preprocess.h
    │   └── audio_preprocess.c      # Trích xuất MFCC 62x13 dùng esp-dsp (khớp FINAL3)
    ├── bmi160/
    │   ├── CMakeLists.txt
    │   ├── bmi160.h
    │   └── bmi160.c                # Driver I2C (i2c_master) & bmi160_task (Core 0)
    ├── data_buffer/
    │   ├── CMakeLists.txt
    │   ├── data_buffer.h
    │   └── data_buffer.c           # Khởi tạo imu_queue & audio_ring_buffer
    ├── data_sensor/
    │   ├── CMakeLists.txt
    │   ├── sensor_hub.h
    │   └── sensor_hub.c            # Điều phối start/stop cho mic và bmi160
    ├── imu/
    │   ├── CMakeLists.txt
    │   ├── imu_preprocess.h
    │   └── imu_preprocess.c        # Lọc Butterworth 3 bậc, Z-score & 36 đặc trưng thống kê
    └── mic/
        ├── CMakeLists.txt
        ├── mic.h
        └── mic.c                   # Driver I2S đọc INMP441 24-bit & mic_task (Core 1)
```

---

## 3. Bảng gán chân phần cứng (ESP32-S3)

| Thiết bị | Giao tiếp | Chân tín hiệu | GPIO trong code | Ghi chú |
| --- | --- | --- | --- | --- |
| **BMI160** | I2C (`I2C_NUM_0`, 400 kHz) | `SDA` | `GPIO_NUM_8` | Nên có trở kéo lên ngoài 2.2–4.7 kΩ |
| **BMI160** | I2C (`I2C_NUM_0`, 400 kHz) | `SCL` | `GPIO_NUM_9` | Tự dò địa chỉ `0x68` / `0x69` (`CHIP_ID = 0xD1`) |
| **INMP441** | I2S (`I2S_NUM_0`, 16 kHz) | `BCK` (SCK) | `GPIO_NUM_4` | Chân `L/R` nối `GND` (kênh trái) |
| **INMP441** | I2S (`I2S_NUM_0`, 16 kHz) | `WS` (LRCL) | `GPIO_NUM_5` | Định dạng `I2S_BITS_PER_SAMPLE_32BIT` |
| **INMP441** | I2S (`I2S_NUM_0`, 16 kHz) | `DATA` (SD) | `GPIO_NUM_18` | Bản Arduino `FINAL3` dùng `SCK=2, WS=15, SD=13` |

---

## 4. Cách build & nạp

Yêu cầu môi trường **ESP-IDF v5.x** (đã xác nhận build thành công trên ESP-IDF v5.4.4):

```bash
# 1. Thiết lập chip đích (chỉ cần chạy lần đầu)
idf.py set-target esp32s3

# 2. (Tùy chọn) Mở cấu hình nếu muốn chỉnh FREERTOS_HZ hoặc tắt warning legacy I2S
idf.py menuconfig

# 3. Biên dịch
idf.py build

# 4. Nạp firmware và mở serial monitor (thay COMx bằng cổng thật)
idf.py -p COMx flash monitor
```

Nhấn `Ctrl + ]` để thoát serial monitor.