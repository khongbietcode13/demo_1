# demo_1 — Hệ thống thu thập & tiền xử lý dữ liệu cảm biến (ESP32-S3)

Project ESP-IDF thu thập đồng thời dữ liệu **IMU (BMI160)** và **âm thanh (Microphone)** qua các buffer dùng chung của FreeRTOS, thực hiện tiền xử lý/trích xuất đặc trưng thời gian thực và chuẩn bị sẵn điểm nối để tích hợp suy luận AI (`esp-nn`).

---

## 1. Cấu trúc hệ thống

### Luồng xử lý dữ liệu

```text
[BMI160 (I2C)] ──> bmi160_task (Core 0, prio 8) ──> imu_queue (32 mẫu) ───────┐
                                                                               ├──> preprocess_task (Core 1, prio 5)
[Microphone]   ──> mic_task ─────────────────────> audio_ring_buffer (NOSPLIT)┘        ├── Nhánh IMU  ──> 36 đặc trưng float
                                                                                        └── Nhánh Audio ──> 62×13 = 806 giá trị MFCC
                                                                                                                  │
                                                                                         (TODO: Feature Queue ──> AI Inference / espnn)
```

> **Trạng thái hiện tại:** Hệ thống đã hoàn thiện luồng thu thập → buffer dữ liệu thô → tiền xử lý. Tầng buffer đặc trưng và task `ai_inference` (gọi `espnn`) đang ở trạng thái chờ tại các vị trí `TODO` trong `app_tasks.c`.

### Cấu trúc thư mục

```text
demo_1/
├── main/
│   ├── CMakeLists.txt
│   └── main.c                  # Điểm vào app_main(), khởi tạo và bật các module
└── components/
    ├── app_tasks/              # Task tiền xử lý (preprocess_task)
    ├── audio/                  # Tiền xử lý âm thanh & trích xuất MFCC (esp-dsp)
    ├── bmi160/                 # Driver I2C master & task đọc cảm biến BMI160
    ├── data_buffer/            # Quản lý imu_queue và audio_ring_buffer
    ├── data_sensor/            # sensor_hub: điều phối start/stop mic và BMI160
    ├── espnn/                  # Git submodule thư viện esp-nn (tối ưu cho ESP32-S3)
    ├── imu/                    # Tiền xử lý & trích xuất đặc trưng cửa sổ IMU
    └── mic/                    # Driver & task thu âm từ microphone
```

---

## 2. Vai trò của từng nhánh & module

| Module / Nhánh | Core / Priority | Vai trò chính |
| :--- | :--- | :--- |
| `main` | Task `main` | Khởi tạo tiền xử lý Audio/IMU, tạo buffer dùng chung, khởi động `sensor_hub` và `app_tasks`. Tự dừng cảm biến và giải phóng buffer nếu khởi tạo lỗi. |
| `data_sensor` (`sensor_hub`) | — | Lớp điều phối khởi động/dừng cả microphone và BMI160; nếu BMI160 lỗi thì tự dừng mic để tránh treo tài nguyên. |
| `data_buffer` | — | Tạo và giải phóng `imu_queue` (32 phần tử `bmi160_sample_t`) và `audio_ring_buffer` (`RINGBUF_TYPE_NOSPLIT`, có bù phần căn chỉnh và header cho từng block). |
| **Nhánh IMU** (`bmi160`) | Core 0, prio 8, stack 3072 | Giao tiếp `I2C_NUM_0` (400 kHz), tự dò địa chỉ `0x68`/`0x69`, đọc 6 trục (ax, ay, az đơn vị *g*; gx, gy, gz đơn vị *dps*) ở **50 Hz** và đẩy vào `imu_queue`. Cấu hình: accel ±2g, gyro ±2000 dps. |
| **Nhánh IMU** (`imu`) | Chạy trong `preprocess_task` | Gom các mẫu `bmi160_sample_t` vào cửa sổ trượt và trích xuất vector **36 đặc trưng** (`s_imu_features`). |
| **Nhánh Audio** (`mic`) | Theo `mic.c` | Đọc dữ liệu âm thanh theo block `MIC_BLOCK_SAMPLES` (khớp `256` mẫu = 16 ms ở 16 kHz) và đẩy vào `audio_ring_buffer`. |
| **Nhánh Audio** (`audio`) | Chạy trong `preprocess_task` | Dùng `esp-dsp`: chuẩn hóa `int16`, lọc khử DC (IIR 0.995), pre-emphasis (0.97), cửa sổ Hann, FFT 512 điểm (hop 256), 26 Mel filterbank, log energy và DCT-II → **62×13 = 806 giá trị MFCC** (~992 ms), trượt 31 khung (~0.5 s). Có hàm xuất `float` hoặc lượng tử hóa Z-score sang `int8` *(chỉ gọi 1 trong 2 cho mỗi cửa sổ)*. |
| `app_tasks` | Core 1, prio 5, stack 6144 | Rút hết mẫu trong `imu_queue`, sau đó block tối đa 10 ms chờ block mới từ `audio_ring_buffer` (tránh `IDLE1` bị đói CPU gây `task_wdt` ở tick rate 100 Hz). |
| `espnn` | — | Thư viện kernel mạng nơ-ron (`esp-nn`), tự chọn bản tối ưu cho ESP32-S3 khi bật `CONFIG_NN_OPTIMIZED` để dùng khi tích hợp `ai_inference`. |

---

## 3. Bảng gán chân (ESP32-S3)

| Thiết bị | Giao tiếp | Tín hiệu | Chân ESP32-S3 | Ghi chú |
| :--- | :--- | :--- | :--- | :--- |
| **BMI160** | `I2C_NUM_0` | `SDA` | `GPIO8` | 400 kHz, bật pull-up nội, địa chỉ `0x68` / `0x69` |
| **BMI160** | `I2C_NUM_0` | `SCL` | `GPIO9` | 400 kHz, bật pull-up nội |
| **Microphone** | *(cập nhật theo `mic.h`)* | `SCK / WS / SD` | `<điền GPIO>` | Chưa có file `mic.h` trong bản đối chiếu |
| **Nguồn chung** | — | `VCC` / `GND` | `3V3` / `GND` | Đảm bảo đúng mức logic 3.3V |

---

## 4. Hướng dẫn build & nạp (ESP32-S3 + Git Submodule)

**Yêu cầu:** ESP-IDF v5.x (dùng driver `i2c_master`), component `esp-dsp`, và Git.

1. **Clone project kèm submodule (tự kéo `components/espnn` về):**
   ```bash
   git clone --recurse-submodules <URL_REPOSITORY>
   cd demo_1
   ```
   Nếu đã clone trước đó mà thư mục `components/espnn` đang trống:
   ```bash
   git submodule update --init --recursive
   ```
   *(Trường hợp repo chưa khai báo `.gitmodules` cho `espnn`, thêm một lần bằng `git submodule add <URL_ESP_NN> components/espnn`.)*

2. **Chọn target ESP32-S3, build và nạp:**
   ```bash
   idf.py set-target esp32s3
   idf.py menuconfig   # Tùy chọn: bật CONFIG_NN_OPTIMIZED để dùng tối ưu ESP32-S3 cho espnn
   idf.py build
   idf.py -p <PORT> flash monitor
   ```
   *(Thay `<PORT>` bằng cổng thực tế, ví dụ `COM3` trên Windows hoặc `/dev/ttyACM0` trên Linux. Nhấn `Ctrl+]` để thoát monitor.)*