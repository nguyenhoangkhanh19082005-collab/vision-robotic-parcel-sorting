<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# Electronics — Robot and Conveyor Control Boards

<p align="center">
  <img src="https://img.shields.io/badge/Robot-ESP32--S3-E7352C?logo=espressif&logoColor=white" alt="ESP32-S3">
  <img src="https://img.shields.io/badge/Conveyor-ESP32%20DevKit%20V1-E7352C?logo=espressif&logoColor=white" alt="ESP32">
  <img src="https://img.shields.io/badge/Drivers-6×%20TMC2209-6A5ACD" alt="TMC2209">
  <img src="https://img.shields.io/badge/DC%20motor-BTS7960-8B5CF6" alt="BTS7960">
  <img src="https://img.shields.io/badge/LAN-W5500%20UDP-0EA5E9" alt="W5500">
</p>

> **Owner:** Member 3 (electronics & server). See the [main README](../README.md).

The station has **two independent controllers**, both talking to one PC:

```mermaid
flowchart LR
    PC[PC<br/>station GUI] -- USB 115200 --> R[ESP32-S3<br/>robot controller]
    PC -- Ethernet UDP 8120/8121 --> C[ESP32 + W5500<br/>conveyor controller]
    R --> D[6 × TMC2209] --> M[6 stepper motors]
    R --> L[L298N] --> P[Vacuum pump + valve]
    C --> B[BTS7960] --> DC[Conveyor DC motor]
    S[E18-D80NK optical sensor] --> C
    PSU1[24 V supply] --> D & B
    PSU2[12 V supply] --> L
```

## 1. Robot controller (ESP32-S3)

<!-- MEDIA: Member 3 – add the robot board schematic (EasyEDA: File → Export → PNG/PDF), e.g. media/robot_schematic.png -->
<!-- MEDIA: photo of the real board / control box, e.g. media/robot_board.jpg -->

| Block | ESP32-S3 pins | Notes |
|---|---|---|
| STEP / DIR J1 | GPIO1 / GPIO2 | |
| STEP / DIR J2 | GPIO4 / GPIO5 | |
| STEP / DIR J3 | GPIO6 / GPIO7 | |
| STEP / DIR J4 | GPIO15 / GPIO16 | |
| STEP / DIR J5 | GPIO40 / GPIO41 | |
| STEP / DIR J6 | GPIO38 / GPIO39 | |
| Shared EN for all 6 drivers | GPIO14 | LOW = enabled |
| UART1 (drivers J1–J3, addresses 0/1/2) | RX 17, TX 18 | TX through a 1 kΩ resistor to PDN_UART |
| UART2 (drivers J4–J6, addresses 0/1/2) | RX 8, TX 9 | |
| Vacuum pump (L298N IN1) | GPIO10 | HIGH = on |
| Solenoid valve (L298N IN3) | GPIO11 | HIGH = vent |

**Motor currents** (set by firmware over UART, Rsense 0.11 Ω): J1 1500 mA, J2 500 mA (700 mA cap to protect the belt), J3 1770 mA, J4 400 mA, J5 1400 mA, J6 900 mA.

> [!WARNING]
> The J1–J3 TMC2209 drivers **must have heatsinks and a fan**. Power the 24 V rail **before** plugging USB into the ESP32 so the drivers answer on UART at boot.

## 2. Conveyor controller (ESP32 + W5500)

<p align="center"><img src="media/so_do_bang_tai_esp32.png" width="720" alt="Conveyor ESP32 schematic"></p>

| Block | ESP32 pins |
|---|---|
| W5500 (SPI) | MOSI 23, MISO 19, SCK 18, CS 5, RST 4 |
| BTS7960 | RPWM 25, LPWM 26, R_EN 27, L_EN 14, R_IS 34, L_IS 35 |
| E18-D80NK optical sensor | GPIO13, active LOW, 15 ms debounce |
| Power | 24 V for BTS7960 and motor; LM2596 steps down to 5 V logic; common GND |

The conveyor firmware and its UDP protocol are maintained by Member 4: see [`esp32_contract.md`](../Webcamandconveyor/too/MachineVision/docs/esp32_contract.md) and the [conveyor flashing notes](../Webcamandconveyor/too/MachineVision/firmware/conveyor_sensor/NAP_FIRMWARE.md).

## 3. Bill of materials

| Part | Qty | Used for |
|---|---|---|
| ESP32-S3 DevKit | 1 | Robot controller |
| ESP32 DevKit V1 + W5500 module | 1 + 1 | Conveyor controller over LAN |
| TMC2209 driver (UART) | 6 | Stepper motors J1–J6 |
| 42STH38 motor + 1:27 gearbox | 3 | J1, J2, J3 |
| 17HS13-0404S-PG5, 17PM-K4xx, 17HS3401 | 1 + 1 + 1 | J4, J5, J6 |
| BTS7960 | 1 | Conveyor DC motor |
| L298N | 1 | Vacuum pump + valve |
| E18-D80NK optical sensor | 1 | Parcel detection at the pick point |
| 24 V supply, 12 V supply, LM2596 | 1 + 1 + 1 | Motor power, pump, logic |

<!-- Member 3: add prices, suppliers and wiring photos -->

## 4. Bring-up checklist
1. Check continuity of the common GND between the 24 V and 12 V supplies and both ESP32 boards.
2. Robot: apply 24 V, plug USB, open Serial Monitor at 115200. Six `[DIAG] J… TMC2209 … OK` lines mean the UART wiring is correct.
3. Conveyor: `ping 192.168.2.100`, then run `scripts/conveyor_sensor_monitor.py` and wave a hand over the sensor.
