
# Hướng dẫn kết nối và sử dụng Cảm biến (BMI160 + INMP441)

Dự án sử dụng kiến trúc RTOS Task chạy ngầm trên ESP32 (ESP-IDF) để tự động thu thập dữ liệu từ cảm biến quán tính **BMI160** (I2C) và micro **INMP441** (I2S DMA) vào chung một biến `data`, sẵn sàng cho bước tiền xử lý (DSP/FFT).

---

## 1. Sơ đồ nối dây phần cứng (Pinout)

Không cần cấu hình chân thủ công trong `main.c`. Các chân mặc định được định nghĩa sẵn trong `bmi160.h` và `mic.h` (có thể thay đổi trực tiếp trong 2 file này nếu dùng mạch khác).

### Cảm biến IMU BMI160 (Giao tiếp I2C)
| Chân BMI160 | Chân ESP32 | Ghi chú |
| :--- | :--- | :--- |
| **VCC** | `3.3V` | Nguồn 3.3V |
| **GND** | `GND` | Mass |
| **SDA** | `GPIO 21` | Cấu hình tại `BMI160_I2C_SDA_PIN` |
| **SCL** | `GPIO 22` | Cấu hình tại `BMI160_I2C_SCL_PIN` |
| **CS** | `3.3V` | **Bắt buộc** kéo lên 3.3V để khóa chế độ I2C |
| **SAO / SDO** | `GND` hoặc `3.3V` | `GND` = `0x68`, `3.3V` = `0x69` (Thư viện tự dò cả 2) |

### Micro INMP441 (Giao tiếp I2S)
| Chân INMP441 | Chân ESP32 | Ghi chú |
| :--- | :--- | :--- |
| **VDD** | `3.3V` | Nguồn 3.3V |
| **GND** | `GND` | Mass |
| **SCK / BCK** | `GPIO 4` | Cấu hình tại `MIC_I2S_BCK_PIN` |
| **WS / LRCK** | `GPIO 5` | Cấu hình tại `MIC_I2S_WS_PIN` |
| **SD / DATA** | `GPIO 18` | Cấu hình tại `MIC_I2S_DATA_PIN` |
| **L/R** | `GND` | **Bắt buộc** nối GND để chọn kênh trái (Left Channel) |

---

## 2. Cấu hình Build (`main/CMakeLists.txt`)

Đảm bảo khai báo đầy đủ các file nguồn trong `CMakeLists.txt`:

```cmake
idf_component_register(
    SRCS "main.c" "bmi160.c" "mic.c" "sensor_hub.c"
    INCLUDE_DIRS "."
)
```

---

## 3. Cách sử dụng trong `main.c`

Chỉ cần `#include "sensor_hub.h"` và gọi macro `SENSOR_INIT(data);` một lần duy nhất để khởi chạy cả 2 cảm biến:

```c
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sensor_hub.h"

void app_main(void)
{
    // Khai báo biến `data` và khởi chạy task đọc ngầm BMI160 + Mic
    SENSOR_INIT(data);

    while (1) {
        // 1. Lấy dữ liệu âm thanh (512 mẫu PCM 24-bit/gói) khi sẵn sàng
        if (data.mic_ready) {
            data.mic_ready = false;
            // Đưa mảng data.mic_buf[0..MIC_BUFFER_SIZE-1] vào tiền xử lý / FFT
        }

        // 2. Lấy dữ liệu gia tốc & con quay hồi chuyển (100Hz) khi sẵn sàng
        if (data.bmi_ready) {
            data.bmi_ready = false;
            // Dữ liệu vật lý: data.accel_g (x, y, z) và data.gyro_dps (x, y, z)
            // Dữ liệu thô:    data.accel_raw (x, y, z) và data.gyro_raw (x, y, z)
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
```