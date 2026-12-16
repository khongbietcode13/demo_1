# demo_1 – Thu thập và tiền xử lý dữ liệu BMI160 + INMP441 trên ESP32-S3

Firmware ESP-IDF thu thập dữ liệu chuyển động từ **BMI160 (I2C)** và âm thanh từ **INMP441 (I2S)**. Dữ liệu của hai cảm biến được chuyển qua các bộ đệm FreeRTOS riêng, sau đó đưa vào hai pipeline tiền xử lý độc lập:

- IMU: lọc → chuẩn hóa → tạo cửa sổ → trích xuất 36 đặc trưng.
- Audio: PCM → DC removal / pre-emphasis → FFT → Mel → MFCC (62 × 13 = 806 giá trị).

> **Trạng thái:** project hiện triển khai thu thập và tiền xử lý, chưa nối mô hình AI vào `main.c`. Các mảng đặc trưng đã được tạo để làm đầu vào cho bước inference sau này.

## 1. Kiến trúc hệ thống

![Sơ đồ kiến trúc firmware](docs/architecture.svg)

Luồng dữ liệu:

1. Task BMI160 đọc đồng thời 3 trục gia tốc và 3 trục vận tốc góc, gắn timestamp microsecond rồi gửi `bmi160_sample_t` vào `IMU Queue`.
2. Task MIC đọc dữ liệu I2S, chuyển mẫu 32-bit trong slot I2S thành PCM signed 16-bit, gom đủ 256 mẫu và gửi `mic_audio_block_t` vào `Audio Ring Buffer`.
3. `main.c` nhận dữ liệu IMU và Audio độc lập, lần lượt gọi `imu_preprocess_push()` và `audio_preprocess_push_samples()`.
4. Khi đủ một cửa sổ, IMU sinh 36 đặc trưng; Audio sinh 806 hệ số MFCC. Hai đầu ra sẵn sàng để ghép theo logic của mô hình ở bước tiếp theo.

`data_sensor` chỉ quản lý khởi tạo cảm biến và bộ đệm truyền dữ liệu; thuật toán xử lý tín hiệu nằm trong `imu` và `audio`.

## 2. Phần cứng và sơ đồ chân

Project đang cấu hình chân cho **ESP32-S3**. Hãy cấp nguồn và nối mass chung giữa ESP32-S3, BMI160 và INMP441.

### 2.1. BMI160 – I2C

| BMI160 | ESP32-S3 | Ghi chú |
|---|---:|---|
| VCC / VDD | 3V3 | Dùng nguồn 3.3 V theo module/cảm biến |
| GND | GND | Mass chung |
| SDA | GPIO 8 | `BMI160_I2C_SDA_PIN` |
| SCL | GPIO 9 | `BMI160_I2C_SCL_PIN` |

Thông số cấu hình trong firmware:

- I2C controller: `I2C_NUM_0`.
- Tốc độ bus: 400 kHz.
- Tự dò địa chỉ `0x68` và `0x69`; địa chỉ phụ thuộc chân SDO/SA0 trên module.
- Chip ID mong đợi: `0xD1`.
- ODR được cấu hình: 50 Hz; gia tốc ±2 g; gyro ±2000 dps.

Nên kiểm tra module có điện trở kéo lên SDA/SCL hay chưa. Nếu chưa có, bổ sung pull-up phù hợp lên 3.3 V. Không cấp tín hiệu I2C mức 5 V vào ESP32-S3.

### 2.2. INMP441 – I2S

| INMP441 | ESP32-S3 | Ghi chú |
|---|---:|---|
| VDD | 3V3 | Nguồn 3.3 V |
| GND | GND | Mass chung |
| SCK / BCLK | GPIO 4 | Clock bit I2S |
| WS / LRCL | GPIO 5 | Word select / left-right clock |
| SD | GPIO 18 | Dữ liệu I2S đi vào ESP32-S3 |
| L/R | GND | Chọn kênh Left, tương ứng `I2S_CHANNEL_FMT_ONLY_LEFT` |

Thông số I2S trong firmware:

- Master, RX; sample rate 16,000 Hz.
- Đọc slot 32-bit, chọn kênh Left.
- Gom block 256 mẫu; mỗi block PCM đầu ra là `int16_t`.
- Mã hiện tại giả định dữ liệu 24-bit của INMP441 nằm ở phần cao của slot 32-bit và dịch phải 16 bit để lấy PCM16. Cần xác minh bằng dữ liệu thu thực tế trên đúng module và cấu hình I2S đang dùng.

> Pin GPIO được lấy trực tiếp từ `bmi160.h` và `mic.h` của project. Nếu bo mạch của bạn đang dùng các GPIO này cho ngoại vi khác, hãy đổi macro trong hai header và cập nhật lại bảng đấu dây.

## 3. Cấu trúc thư mục

```text
demo_1/
├── CMakeLists.txt
├── README.md
├── docs/
│   └── architecture.svg
├── main/
│   ├── CMakeLists.txt
│   └── main.c
└── components/
    ├── bmi160/          # Driver BMI160 qua I2C, task đọc mẫu
    ├── mic/             # Driver INMP441 qua I2S, PCM ring buffer
    ├── data_sensor/     # Khởi tạo và quản lý IMU Queue / Audio Ring Buffer
    ├── imu/              # Lọc, chuẩn hóa, cửa sổ và 36 đặc trưng IMU
    └── audio/            # FFT, Mel filterbank và MFCC
```

Thư mục `components/espnn` là thư viện ESP-NN đi kèm project; `main.c` hiện chưa gọi inference từ thư viện này.

## 4. Yêu cầu phần mềm

- ESP-IDF 5.x (project dùng I2C master API mới `driver/i2c_master.h` và driver I2S legacy `driver/i2s.h`).
- Python và công cụ build được cài theo hướng dẫn ESP-IDF.
- Board mục tiêu: ESP32-S3.
- Cáp USB có đường dữ liệu, không phải cáp chỉ sạc.

Mở **ESP-IDF 5.x PowerShell / ESP-IDF Terminal** đã cấu hình môi trường trước khi chạy các lệnh dưới đây.

## 5. Build, nạp firmware và xem log

Mở terminal tại thư mục gốc `demo_1` (nơi chứa `CMakeLists.txt`).

### Windows PowerShell / CMD

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash
idf.py -p COMx monitor
```

Thay `COMx` bằng cổng COM thực tế của board, ví dụ `COM7`. Có thể gộp nạp và mở monitor:

```bash
idf.py -p COMx flash monitor
```

### Linux

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Nếu máy nhận cổng là `/dev/ttyACM0`, thay đường dẫn tương ứng. Thoát monitor bằng `Ctrl+]`.

Nếu đổi chip target hoặc cấu hình build cũ gây lỗi, chạy `idf.py fullclean` rồi build lại. Không xóa hoặc sửa các file trong `components/espnn` nếu chưa rõ quan hệ phụ thuộc của thư viện.

## 6. Tham số lấy mẫu và kích thước đầu ra

| Thành phần | Tham số hiện tại | Ý nghĩa |
|---|---:|---|
| BMI160 | 50 Hz | Một mẫu 6 trục mỗi khoảng 20 ms |
| IMU Queue | 32 mẫu | Queue FreeRTOS chứa `bmi160_sample_t` |
| IMU window | 128 mẫu | Cửa sổ 2.56 giây ở 50 Hz |
| IMU stride | 64 mẫu | Cửa sổ mới cách cửa sổ trước 1.28 giây |
| IMU output | 36 float | 6 thống kê × 6 kênh |
| INMP441 | 16 kHz | Tần số lấy mẫu âm thanh |
| Audio block | 256 mẫu | 16 ms dữ liệu PCM mỗi block |
| Audio ring buffer | 8 block | Dung lượng danh nghĩa 8 block PCM |
| Audio FFT frame | 512 mẫu | 32 ms mỗi frame |
| Audio hop | 256 mẫu | Bước trượt 16 ms, overlap 50% |
| MFCC window | 62 × 13 | 806 hệ số MFCC |

### 6.1. Thứ tự kênh IMU

`bmi160_sample_t.channels` được sắp xếp như sau:

1. `ax` – gia tốc X (g)
2. `ay` – gia tốc Y (g)
3. `az` – gia tốc Z (g)
4. `gx` – gyro X (dps)
5. `gy` – gyro Y (dps)
6. `gz` – gyro Z (dps)

Hàm `imu_extract_features()` xuất 6 giá trị cho mỗi kênh theo thứ tự: **mean, standard deviation, min, max, RMS, range**. Tổng cộng 6 × 6 = 36 giá trị.

### 6.2. Audio / MFCC

`mic.c` gửi mỗi block 256 mẫu PCM16. `audio_preprocess_push_samples()` nhận đúng một hop 256 mẫu; bên trong bộ tiền xử lý sẽ ghép các hop thành frame FFT 512 mẫu và tạo cửa sổ MFCC. Khi `window_ready` là `true`, gọi `audio_preprocess_get_features()` để lấy 806 giá trị float.

## 7. Các file cần biết khi phát triển

| File | Vai trò |
|---|---|
| `components/bmi160/bmi160.h` | Chân I2C, địa chỉ, ODR và kiểu dữ liệu mẫu IMU |
| `components/bmi160/bmi160.c` | Khởi tạo BMI160, đọc 6 trục, timestamp và gửi Queue |
| `components/mic/mic.h` | Chân I2S, sample rate và kích thước block |
| `components/mic/mic.c` | Đọc I2S, chuyển PCM16 và gửi Ring Buffer |
| `components/data_sensor/sensor_hub.c` | Tạo queue/ring buffer và khởi động hai cảm biến |
| `components/imu/imu_preprocess.c` | Bộ lọc, chuẩn hóa, tạo cửa sổ và trích xuất đặc trưng IMU |
| `components/audio/audio_preprocess.c` | Tiền xử lý âm thanh và tính MFCC |
| `main/main.c` | Nhận dữ liệu và chạy hai pipeline |

## 8. Kiểm tra hoạt động

Sau khi nạp, mở monitor và quan sát log. Khi đủ dữ liệu, chương trình hiện các log tương tự:

```text
IMU window ready: 36 features, timestamp=... us
Audio window ready: 806 MFCC, timestamp=... us
```

Các dòng trên cho biết pipeline đã tạo được cửa sổ đặc trưng, không đồng nghĩa mô hình AI đã phân loại được hành động/âm thanh.

Nếu chỉ thấy log khởi tạo cảm biến mà không thấy log window, kiểm tra:

1. BMI160 có được nhận dạng với chip ID `0xD1` không; kiểm tra SDA/SCL, nguồn và địa chỉ.
2. INMP441 có nối đúng BCLK, WS, SD, L/R và GND không.
3. Ring buffer/queue có bị đầy liên tục không; kiểm tra tốc độ tiêu thụ ở `main.c`.
4. Audio có đang trả trạng thái lỗi do mức tín hiệu thấp không; im lặng không nhất thiết có nghĩa mic bị ngắt.
5. Tần số lấy mẫu thực tế có đúng với cấu hình bộ lọc và tập dữ liệu huấn luyện không.

## 9. Các việc bắt buộc xác minh trước khi dùng cho mô hình AI

- **IMU normalization:** `CHANNEL_MEAN` và `CHANNEL_STD` trong `imu_preprocess.c` hiện là các hằng số cần đối chiếu với tập Train. Thay bằng đúng giá trị đã dùng khi huấn luyện.
- **IMU feature contract:** thứ tự 36 đặc trưng phải trùng hoàn toàn với pipeline huấn luyện (bao gồm thứ tự kênh và thứ tự thống kê).
- **IMU filter:** hệ số lọc trong code được thiết kế cho `fs = 50 Hz`, `fc = 15 Hz`. Nếu thay ODR, phải thiết kế lại hệ số.
- **INMP441 PCM alignment:** kiểm tra dữ liệu thô để xác nhận dịch phải 16 bit là phù hợp với module và driver I2S thực tế.
- **Audio normalization / quantization:** scale, zero-point và cách chuẩn hóa MFCC phải khớp với model đã export. Không tự dùng tham số lượng tử hóa mặc định.
- **Đồng bộ hai cảm biến:** timestamp hiện được gắn cho từng mẫu/block. Khi ghép IMU và Audio thành một input chung, cần xác định quy tắc căn chỉnh cửa sổ theo thời gian.
- **AI inference:** cần bổ sung model, kích thước tensor, thứ tự tensor và tham số quantization tương ứng trước khi gọi ESP-NN/TFLite Micro hoặc runtime đã chọn.

## 10. Lỗi thường gặp

| Hiện tượng | Hướng kiểm tra |
|---|---|
| Không thấy COM | Dùng cáp USB data, kiểm tra driver USB-UART và Device Manager |
| BMI160 initialization failed | Kiểm tra 3V3/GND, GPIO 8/9, pull-up, địa chỉ 0x68/0x69 và chip ID |
| Microphone initialization failed | Kiểm tra GPIO 4/5/18, I2S port có bị component khác chiếm, và wiring INMP441 |
| Build báo thiếu `driver/i2c_master.h` | Kiểm tra phiên bản ESP-IDF; cần ESP-IDF 5.x có I2C master driver mới |
| Không xuất hiện `Audio window ready` | Kiểm tra mic, PCM input, trạng thái hàm audio preprocess và đủ số hop đầu vào |
| Đặc trưng khác xa dữ liệu Train | Kiểm tra đơn vị, thứ tự kênh, sample rate, normalization, MFCC và quantization |

## 11. Ghi chú

README mô tả cấu hình đang có trong source của project. Chân GPIO có thể thay đổi theo board thực tế. Trước khi chạy liên tục hoặc đưa vào mô hình AI, cần kiểm thử trên phần cứng, đo timestamp/tần số lấy mẫu và xác nhận toàn bộ preprocessing trùng với pipeline huấn luyện.
