# Fuzzy-PID Line-Following Robot (STM32F103 + ESP32-S3 MQTT)

Xe dò line tự hành dùng **thanh cảm biến 8 mắt analog** và bộ điều khiển **Fuzzy-PID 5×5** chạy ở tần số **200 Hz (chu kỳ 5 ms)** trên **STM32F103C8T6**, kết hợp cầu nối **ESP32-S3 UART → MQTT (HiveMQ)**, ứng dụng **C# WinForms** vẽ đồ thị thời gian thực, mạch **PCB Altium** và vỏ in 3D.

![Fuzzy-PID Control Architecture](So_do_khoi_dieu_khien_Fuzzy_PID.png)

## Thông số & tính năng nổi bật

| Khối chức năng | Công nghệ / Thông số |
| :--- | :--- |
| **Vi điều khiển chính** | STM32F103C8T6, chu kỳ điều khiển **5 ms (200 Hz)**, đọc **ADC + DMA** 8 kênh analog |
| **Thuật toán điều khiển** | **Fuzzy-PID 5×5** (chuẩn hóa vị trí `[-3.5 .. +3.5]`) + bù vùng chết L298N + giới hạn bước tăng/giảm PWM |
| **Máy trạng thái (7 trạng thái)** | Phát hiện lỗi cảm biến, bám line mượt, **cua góc vuông 90°**, **cua chữ U**, khôi phục mất line 3 mức & dừng an toàn (`≥ 1.6 s`) |
| **Cầu nối IoT / Telemetry** | **ESP32-S3 SuperMini** (ESP-IDF v5.5.x): `UART1` `115200 bps` ↔ **MQTT HiveMQ**, LED RGB **WS2812** báo trạng thái |
| **PC Dashboard** | **C# WinForms** (`LiveChartsCore` + `MQTTnet`): theo dõi trực tiếp `Err`, `dErr`, `U`, `Vbase` & điều khiển từ xa |
| **Phần cứng & Cơ khí** | Mạch **Altium Designer** (`Stm32_mach_do_line/`) + mô hình vỏ bảo vệ in 3D (`3D_Shell/`) |

## Cấu trúc thư mục

```text
Xe_do_line/
├── BTL_L01_N1/                    # Firmware STM32F103 (Fuzzy-PID 5x5, ADC-DMA, FSM, UART)
├── esp32_mqtt_bridge/             # Firmware ESP32-S3 SuperMini (ESP-IDF: UART1 <-> MQTT + WS2812)
├── WinFormsMQTT_HiveMQ/           # Dashboard giám sát C# WinForms (MQTT + LiveCharts)
├── mqttwin/                       # Phiên bản WinForms MQTT dashboard mở rộng
├── Stm32_mach_do_line/            # Thiết kế mạch Altium Designer & vỏ in 3D (3D_Shell/)
├── So_do_khoi_dieu_khien_Fuzzy_PID.png
├── So_do_khoi_dieu_khien_Fuzzy_PID.drawio
└── *.pdf / *.docx / *.pptx        # Báo cáo, cẩm nang giải thích code và slide thuyết trình
```

## Cấu hình & chạy thử

1. **STM32F103:** mở project trong `BTL_L01_N1/` bằng **Keil MDK-ARM**, build và nạp qua ST-Link.
2. **ESP32-S3 MQTT Bridge:** mở `esp32_mqtt_bridge/main/app_main.c`, điền `WIFI_SSID` và `WIFI_PASS` của bạn (không commit mật khẩu thật lên Git), rồi build/flash bằng **ESP-IDF**.
   - Nối dây `ESP32-S3 GPIO44 (RX)` ← `STM32 PA9 (TX1)`, `GPIO43 (TX)` → `STM32 PA10 (RX1)`, bắt buộc **nối chung `GND`**.
3. **WinForms Dashboard:** chạy ứng dụng trong `WinFormsMQTT_HiveMQ/` để nhận telemetry thời gian thực từ `broker.hivemq.com`.
