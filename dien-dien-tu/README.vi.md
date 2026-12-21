<p align="right"><a href="README.md">English</a> · <b>Tiếng Việt</b></p>

# Điện – điện tử: mạch điều khiển robot và băng tải

![ESP32-S3](https://img.shields.io/badge/Robot-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![ESP32](https://img.shields.io/badge/Băng%20tải-ESP32%20DevKit%20V1-E7352C?logo=espressif&logoColor=white)
![TMC2209](https://img.shields.io/badge/Driver-6×%20TMC2209-6A5ACD)
![BTS7960](https://img.shields.io/badge/Motor%20DC-BTS7960-8B5CF6)
![Ethernet](https://img.shields.io/badge/LAN-W5500%20UDP-0EA5E9)

> **Thuộc** dự án [Trạm phân loại kiện hàng tự động](../README.vi.md). Mới học điện tử? Xem sơ đồ trước rồi đọc bảng chân: mọi chân ghi ở đây là chân firmware đang dùng thật.

Trạm có **2 bộ điều khiển độc lập**, cùng nói chuyện với một máy tính:

```mermaid
flowchart LR
    PC[Máy tính<br/>GUI trạm] -- USB 115200 --> R[ESP32-S3<br/>bộ điều khiển robot]
    PC -- Ethernet UDP 8120/8121 --> C[ESP32 + W5500<br/>bộ điều khiển băng tải]
    R --> D[6 × TMC2209] --> M[6 động cơ bước]
    R --> L[L298N] --> P[Bơm hút + van]
    C --> B[BTS7960] --> DC[Động cơ DC băng tải]
    S[Cảm biến quang E18-D80NK] --> C
    PSU1[Nguồn 24 V] --> D & B
    PSU2[Nguồn 12 V] --> L
```

## 1. Bộ điều khiển robot (ESP32-S3)

<p align="center"><img src="media/robot_controller_wiring.png" width="900" alt="Sơ đồ đấu dây bộ điều khiển robot: ESP32-S3, 6 driver TMC2209, L298N"></p>

**Mỗi khối làm gì (một dòng mỗi khối):**
- **ESP32-S3**: vi điều khiển của robot. Nhận 6 góc đích từ máy tính và đổi thành xung bước.
- **TMC2209**: mỗi khớp một driver động cơ bước. `STEP` = "đi một vi bước", `DIR` = chiều quay. Dây **UART** thêm vào cho firmware đặt dòng từng động cơ và đọc lỗi driver; 3 driver dùng chung một đường UART, phân biệt bằng địa chỉ (0, 1, 2) đặt bằng chân MS1/MS2.
- **L298N**: mạch cầu H nhỏ, ở đây dùng như 2 công tắc: một cho bơm hút, một cho van xả.

Sơ đồ được vẽ từ bảng chân trong firmware bằng [`make_wiring_figure.py`](make_wiring_figure.py) (nhãn trong hình bằng tiếng Anh).

| Khối | Chân ESP32-S3 | Ghi chú |
|---|---|---|
| STEP / DIR J1 | GPIO1 / GPIO2 | |
| STEP / DIR J2 | GPIO4 / GPIO5 | |
| STEP / DIR J3 | GPIO6 / GPIO7 | |
| STEP / DIR J4 | GPIO15 / GPIO16 | |
| STEP / DIR J5 | GPIO40 / GPIO41 | |
| STEP / DIR J6 | GPIO38 / GPIO39 | |
| EN chung 6 driver | GPIO14 | Mức LOW là bật |
| UART1 (driver J1–J3, địa chỉ 0/1/2) | RX 17, TX 18 | TX qua điện trở 1 kΩ tới PDN_UART |
| UART2 (driver J4–J6, địa chỉ 0/1/2) | RX 8, TX 9 | |
| Bơm hút (L298N IN1) | GPIO10 | Mức HIGH là bật |
| Van điện từ (L298N IN3) | GPIO11 | Mức HIGH là mở xả |

**Dòng động cơ** (đặt bằng firmware qua UART, Rsense 0.11 Ω): J1 1500 mA, J2 500 mA (trần 700 mA để bảo vệ đai), J3 1770 mA, J4 400 mA, J5 1400 mA, J6 900 mA.

> ⚠️ Driver TMC2209 của J1–J3 **bắt buộc có tản nhiệt và quạt**. Bật nguồn 24 V **trước** khi cấp USB cho ESP32, để driver trả lời UART lúc khởi động.

## 2. Bộ điều khiển băng tải (ESP32 + W5500)

<p align="center"><img src="media/so_do_bang_tai_esp32.png" width="720" alt="Sơ đồ mạch băng tải ESP32"></p>

| Khối | Chân ESP32 |
|---|---|
| W5500 (SPI) | MOSI 23, MISO 19, SCK 18, CS 5, RST 4 |
| BTS7960 | RPWM 25, LPWM 26, R_EN 27, L_EN 14, R_IS 34, L_IS 35 |
| Cảm biến quang E18-D80NK | GPIO13, kích mức LOW, lọc nhiễu 15 ms |
| Nguồn | 24 V cho BTS7960 và motor; LM2596 hạ 5 V cho logic; GND chung |

**Giao thức UDP** (IP 192.168.2.100, cổng lệnh 8120, cổng sự kiện 8121):

| Lệnh | Ý nghĩa |
|---|---|
| `FWD:<pwm>` / `REV:<pwm>` / `STOP:0` | Chạy thuận / nghịch / dừng |
| `AUTO:1:<ms>` | Tự dừng `<ms>` sau khi cảm biến thấy kiện (mặc định 2200 ms) |
| `STATUS` | Trạng thái motor, cảm biến, bộ đếm, dòng điện |

Watchdog: motor tự dừng nếu 3 giây không nhận lệnh. Chi tiết trong [`esp32_contract.md`](../Webcamandconveyor/too/MachineVision/docs/esp32_contract.md) và [hướng dẫn nạp firmware băng tải](../Webcamandconveyor/too/MachineVision/firmware/conveyor_sensor/NAP_FIRMWARE.md).

## 3. Danh sách linh kiện chính

| Linh kiện | Số lượng | Dùng cho |
|---|---|---|
| ESP32-S3 DevKit | 1 | Điều khiển robot |
| ESP32 DevKit V1 + module W5500 | 1 + 1 | Điều khiển băng tải qua LAN |
| Driver TMC2209 (UART) | 6 | Động cơ bước J1–J6 |
| Động cơ 42STH38 + hộp số 1:27 | 3 | J1, J2, J3 |
| 17HS13-0404S-PG5, 17PM-K4xx, 17HS3401 | 1 + 1 + 1 | J4, J5, J6 |
| BTS7960 | 1 | Động cơ DC băng tải |
| L298N | 1 | Bơm hút chân không + van |
| Cảm biến quang E18-D80NK | 1 | Phát hiện kiện ở điểm gắp |
| Nguồn 24 V, nguồn 12 V, LM2596 | 1 + 1 + 1 | Động lực, bơm, logic |


## 4. Kiểm tra nhanh khi lắp mạch
1. Đo thông mạch GND chung giữa nguồn 24 V, 12 V và cả 2 ESP32.
2. Robot: cấp 24 V, cắm USB, mở Serial Monitor 115200. Đủ 6 dòng `[DIAG] J… TMC2209 … OK` là UART đúng.
3. Băng tải: `ping 192.168.2.100`, rồi chạy `scripts/conveyor_sensor_monitor.py` để xem cảm biến đổi trạng thái khi đưa tay qua.
