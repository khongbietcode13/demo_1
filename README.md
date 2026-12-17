# Demo 1 — Thu thập & Tiền xử lý đa cảm biến (IMU + Audio)

Firmware **ESP-IDF / FreeRTOS** (đa nhân) thu thập đồng thời dữ liệu cảm biến quán tính **BMI160** và **Microphone**, tiền xử lý và trích xuất đặc trưng phục vụ suy luận AI tại biên (Edge AI).

> **Trạng thái:** Đã hoàn thiện luồng thu thập, bộ đệm dùng chung và trích xuất đặc trưng IMU / Audio (MFCC). Module suy luận `ai_inference` chưa tích hợp (đang để `TODO` trong `app_tasks.c`).

---

## 1. Kiến trúc hệ thống

![Kiến trúc hệ thống Demo 1](architecture.png)

**Trình tự khởi tạo (`main/main.c`):**
1. `audio_preprocess_init()` → `imu_preprocess_init()` → `data_buffer_init(&s_data_buffer)`
2. `sensor_hub_start(&s_data_buffer)` — Khởi chạy Mic trước, BMI160 sau.
3. `app_tasks_start(&s_data_buffer)` — Khởi chạy `preprocess_task` trên Core 1 (nếu lỗi sẽ gọi `sensor_hub_stop()` trước `data_buffer_deinit()`).

*Ràng buộc biên dịch:* `app_tasks.c` dùng `_Static_assert` đảm bảo `MIC_BLOCK_SAMPLES == AUDIO_HOP_SIZE` (`256` mẫu).

---

## 2. Cấu trúc thư mục

```text
demo_1/
├── architecture.png        # Sơ đồ kiến trúc hệ thống
├── main/                   # app_main(), CMakeLists.txt
└── components/
    ├── app_tasks/          # preprocess_task hợp nhất IMU & Audio (Core 1)
    ├── audio/              # DSP trích xuất đặc trưng MFCC (esp-dsp)
    ├── bmi160/             # Driver I2C master cho BMI160 (Core 0)
    ├── data_buffer/        # Quản lý imu_queue & audio_ring_buffer
    ├── data_sensor/        # Sensor Hub điều phối start/stop
    ├── espnn/              # Thư viện esp-nn (chưa liên kết trong main/CMakeLists.txt)
    ├── imu/                # [Cần bổ sung] Tiền xử lý & đặc trưng IMU
    └── mic/                # [Cần bổ sung] Driver Microphone
```

---

## 3. Cấu hình phần cứng & Pipeline DSP

### IMU BMI160 (`components/bmi160/`)
- **Giao tiếp:** `I2C_NUM_0`, `400 kHz`, timeout `100 ms`, SDA `GPIO_NUM_8`, SCL `GPIO_NUM_9` (internal pull-up, `glitch_ignore_cnt = 7`).
- **Địa chỉ & xác thực:** tự dò `0x68` / `0x69`, kiểm tra `CHIP_ID` (`0x00 == 0xD1`).
- **Cấu hình (`50 Hz`, chu kỳ `20 ms`):**
  - Accel: `0x40 = 0x27`, `0x41 = 0x03` (±2g, chia `16384.0f` → `g`).
  - Gyro: `0x42 = 0x27`, `0x43 = 0x00` (±2000 dps, chia `16.4f` → `dps`).
  - Khởi tạo: Soft Reset (`0xB6`, 15 ms) → Accel Normal (`0x11`, 10 ms) → Gyro Normal (`0x15`, 85 ms).
- **Dữ liệu đầu ra (`bmi160_sample_t`):** burst 12 byte từ `0x0C` → `timestamp_us` và `{ax, ay, az, gx, gy, gz}`.

### Microphone (`components/mic/`)
- `[Cần bổ sung: loại module, giao tiếp I2S/PDM, GPIO, cấu hình task, MIC_RING_BUFFER_BLOCKS]`.
- Mỗi block `mic_audio_block_t` chứa `256` mẫu `int16_t` (`16 ms` ở `16 kHz`) kèm `timestamp_us`.

### Audio MFCC (`components/audio/` — dùng `esp-dsp`)

| Tham số | Giá trị |
| :--- | :--- |
| Tần số lấy mẫu / Dải Mel | `16000 Hz` / `0 – 8000 Hz` |
| Khung (`FRAME_SIZE`) / Bước (`AUDIO_HOP_SIZE`) | `512` (`32 ms`) / `256` (`16 ms`, chồng lấp 50%) |
| Lọc DC / Pre-emphasis | IIR `0.995f` / `0.97f` |
| Bộ lọc Mel / Số hệ số MFCC | `26` bộ lọc (sàn `1e-10f`) / `13` (DCT-II) |
| Cửa sổ / Bước trượt cửa sổ | `62` khung (`992 ms`) / `31` khung (`496 ms`) |
| Đầu ra (`AUDIO_FEATURE_SIZE`) | `806` giá trị (`62 × 13`) |

- **Luồng xử lý:** chuẩn hóa `[-1, 1]` → khử DC → pre-emphasis → cửa sổ Hann & FFT 512 → phổ công suất 257 bin → 26 Mel + `logf` → DCT-II (`13` MFCC). Các mảng DSP căn chỉnh 16-byte.
- **Lưu ý API:** chỉ gọi **1 trong 2** hàm `audio_preprocess_get_features()` (`float`) hoặc `audio_preprocess_quantize()` (Z-score `std >= 1e-6f`, `int8_t [-128, 127]`) cho mỗi cửa sổ vì cả hai đều trượt đi `31` khung.

---

## 4. Bộ đệm & Task FreeRTOS

- **`imu_queue`:** `32` mẫu `bmi160_sample_t` (đẩy non-blocking `timeout = 0`, đầy sẽ bỏ qua mẫu mới và log cảnh báo).
- **`audio_ring_buffer`:** `RINGBUF_TYPE_NOSPLIT`, kích thước `MIC_RING_BUFFER_BLOCKS * (((sizeof(mic_audio_block_t) + 3U) & ~((size_t)3U)) + 16U)`.

| Task | Core | Prio | Stack | Cơ chế chạy |
| :--- | :---: | :---: | :---: | :--- |
| `bmi160_task` | `0` | `8` | `3072 B` | Chu kỳ `20 ms` (`vTaskDelayUntil`) |
| `mic` task | `[Cần bổ sung]` | `[Cần bổ sung]` | `[Cần bổ sung]` | Block `256` mẫu / `16 ms` |
| `preprocess_task` | `1` | `5` | `6144 B` | Rút IMU (`timeout = 0`), chờ Audio (`10 ms`, ≥1 tick); `vTaskDelay(1)` sau `100 ms` nếu không block |

*Lưu ý:* Với `CONFIG_FREERTOS_HZ = 100`, các khoảng trễ ngắn (`5 ms`, `10 ms`) được ép tối thiểu `1 tick`.

---

## 5. Build & Flash

**Yêu cầu:** ESP-IDF `[Cần bổ sung phiên bản]` (hỗ trợ `driver/i2c_master.h`), component `esp-dsp`, board ESP32 đa nhân `[Cần bổ sung target]`.

```bash
cd demo_1
idf.py set-target <target>
idf.py build
idf.py -p <PORT> flash monitor
```

---

## 6. TODO

- [ ] Tích hợp module suy luận `ai_inference` nhận `s_imu_features` và `s_audio_features`.
- [ ] Chuyển sang `audio_preprocess_quantize()` nếu dùng mô hình lượng tử hóa `int8` với `components/espnn/`.
- [ ] Bổ sung logic phát hiện mất kết nối microphone (`AUDIO_ERR_MIC_DISCONNECTED`).
- [ ] Hoàn thiện thông số cho `components/imu/` và `components/mic/`.