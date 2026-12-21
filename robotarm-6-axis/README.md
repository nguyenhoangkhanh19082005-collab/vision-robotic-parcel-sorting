<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# 6-Axis Robot Arm — Kinematics & Firmware

<p align="center">
  <img src="docs/media/robot_chu_trinh_gap_tha.gif" width="760" alt="Robot running a pick-and-place cycle computed by inverse kinematics">
  <br><sub>One pick-and-place cycle computed by inverse kinematics. The blue line is the gripper path; joint angles are shown top-left.</sub>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white" alt="ESP32-S3">
  <img src="https://img.shields.io/badge/RTOS-FreeRTOS-2E8B57" alt="FreeRTOS">
  <img src="https://img.shields.io/badge/Driver-TMC2209-6A5ACD" alt="TMC2209">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/Kinematics-PoE%20%2B%20DLS-F59E0B" alt="Kinematics">
</p>

This folder holds the **motion brain** of the 3D-printed robot arm:
- **Kinematics** (Python, runs on the PC) – converts between "six joint angles" and "where the gripper is".
- **Firmware** (C++, runs on an ESP32-S3) – turns joint angles into step pulses for six stepper motors with smooth, synchronised motion.

> **Part of** the [Automated Parcel Sorting Station](../README.md). The printed parts of the arm are documented in the [mechanical CAD README](assets/README.md); the robot control GUI lives next to this code (`main.py`).

## Table of contents
1. [The robot in 30 seconds](#1-the-robot-in-30-seconds)
2. [Kinematics](#2-kinematics)
3. [Firmware and motion](#3-firmware-and-motion)
4. [Flashing and first run](#4-flashing-and-first-run)
5. [Folder map](#5-folder-map)
6. [Detailed guides](#6-detailed-guides)
7. [Known limitations](#7-known-limitations)

## 1. The robot in 30 seconds

| Joint | Function | Motor & transmission | Steps / degree |
|---|---|---|---|
| J1 | Base rotation | NEMA17 + 1:27 gearbox + ×3 belt | 360 |
| J2 | Shoulder | NEMA17 + 1:27 + ×4 belt (**hard-locked at 0°**) | 480 |
| J3 | Elbow | NEMA17 + 1:27 + ×3 belt | 360 |
| J4 | Forearm roll | 17HS13 + 5.18 gearbox | 46 |
| J5 | Wrist pitch | 17PM + ×2.5 belt | 22 |
| J6 | Gripper roll | 17HS3401, direct drive | 8.9 |

The end effector is a **vacuum cup**; pump and valve are switched through an L298N module.

## 2. Kinematics

> **For beginners:** *forward kinematics (FK)* computes the gripper position from the six joint angles; *inverse kinematics (IK)* finds the joint angles that put the gripper at a target point.

```mermaid
flowchart LR
    STEP[CAD STEP assembly] -->|src/cad/tinh_dong_hoc_tu_step.py| G[dong_hoc_step.py<br/>6 joint points + axes]
    G --> FK[FK: Product of Exponentials]
    G --> J[6×6 Jacobian]
    J --> IK[IK: Damped Least Squares<br/>2-level priority with J2 locked]
    FK --> TW[3D digital twin]
    IK --> CMD[6 joint angles → firmware]
```

**Geometry straight from CAD.** A script reads the STEP assembly and finds the rotation axis of every joint (bearings, pulleys, motor shafts). Each joint is described by one point and one axis direction – no hand measurement.

| The arm seen from the side (joint points from CAD) | Where the gripper can reach with J2 locked |
|:---:|:---:|
| <img src="docs/huong_dan_dong_hoc/hinh_tu_the.png" width="400" alt="Joint points at the zero pose and at HOME"> | <img src="docs/huong_dan_dong_hoc/hinh_vung_voi.png" width="430" alt="Reachable points and gripper tilt"> |
| Grey: all angles zero. Blue: HOME pose `[0, 0, −10, 0, −10, 0]`, gripper tip (TCP) at (267, 0, 118) mm. | Every dot is a point the IK solved; colour = how far the cup tilts from vertical. Stars: pick point and the three bins. |

<sub>Figure labels are in Vietnamese: *Gắp* = pick, *Đồng bằng* = Red River Delta bin, *Trung du* = Midlands bin, *Lỗi* = Reject bin, *độ nghiêng* = tilt.</sub>

**Forward kinematics (PoE).**

$$T(q) = e^{[S_1]q_1}\,e^{[S_2]q_2}\cdots e^{[S_6]q_6}\,M$$

Each factor is a rotation about a joint axis (Rodrigues' formula); *M* is the gripper pose with all angles at zero. The same matrices place the meshes of the digital twin, so **the 3D model and the maths always agree**.

**Inverse kinematics (DLS).** Iterate `Δq = Jᵀ(JJᵀ + λ²I)⁻¹·e` with λ = 0.02 until the error is below 0.5 mm.
- Because **J2 is locked** (its belt broke), only J1, J3, J4 and J5 can place the gripper.
- The solver therefore enforces **position exactly** and keeps the cup as vertical as possible within a 15° tilt, by projecting the orientation task into the null space of the position Jacobian.

| Station target | Goal (mm) | Solution J1, J3, J5 (°) | Tilt | FK(IK) error |
|---|---|---|---|---|
| Pick parcel | (250, 0, 87) | 0, −2.4, −4.6 | 5.2° | 0.000 mm |
| Red River Delta bin | (100, 255, 140) | 68.6, −15.1, −14.5 | 2.3° | 0.000 mm |
| Reject bin | (220, 170, 150) | 37.7, −17.5, −15.9 | 1.5° | 0.000 mm |

**Why not DH + Pieper?** We built that model too (see `donghoc.py`). But the printed arm has 7–12 mm axis offsets, the ideal DH zero pose puts the gripper below the base, and with J2 locked Pieper's closed-form solution no longer applies. Details in the [kinematics guide](docs/Huong_dan_dong_hoc_robot_6_truc.pdf) *(Vietnamese)*.

## 3. Firmware and motion

<p align="center"><img src="docs/huong_dan_firmware/hinh_profile_hinh_thang.png" width="760" alt="Trapezoidal velocity profile generated by the firmware"></p>

The path of one command from the PC to the motor shaft:

```mermaid
flowchart LR
    PC[PC sends 6 angles<br/>30-byte packet + CRC16] --> L[loop: CRC check]
    L --> M["MotorTask 5 ms<br/>moveSynchronized()"]
    M --> P[ProfileTask 1 kHz<br/>trapezoidal velocity]
    P --> I[Timer ISR 40 kHz<br/>STEP pulses]
    I --> D[TMC2209 → motor]
```

| Layer | Job |
|---|---|
| `moveSynchronized()` | Locks J2, clamps J3 to [−220°, 20°], converts angles to **absolute steps**, sets each joint's speed so all six arrive together |
| `ProfileTask` | `v = min(v_max, √(2·a·d))`: accelerate, cruise, brake exactly at the target – no lost steps |
| `onStepTimer` | Phase-accumulator (DDA) pulse generation for all six joints in one interrupt |
| TMC2209 (UART) | Per-joint run/hold current, microstepping, over-temperature and open-coil monitoring |

**How one timer makes six different speeds (DDA).** Every 25 µs the interrupt adds each joint's speed to a counter; when the counter overflows, that joint gets one STEP pulse. A joint at 5000 steps/s therefore pulses every 8 ticks (200 µs), a slower joint less often – all from a single 40 kHz timer.

<p align="center"><img src="docs/huong_dan_firmware/hinh_dda_xung.png" width="760" alt="STEP pin at 5000 steps per second"></p>

<p align="center"><img src="docs/huong_dan_firmware/hinh_dong_bo_khop.png" width="700" alt="Joints moving in sync"></p>

## 4. Flashing and first run

1. Arduino IDE, board **ESP32S3 Dev Module**, install the **TMCStepper** library.
2. Open `robotarmver2/robotarmver2.ino` → Upload. Pre-built binaries live in `robotarmver2/firmware_xuat/`.
3. Serial Monitor at 115200: all six drivers must report `OK` and microsteps `8/8/8/16/16/16`.
4. Put the robot in its **zero pose**, open the GUI (`python main.py`), connect over USB, press **Save Zero**.
5. Jog each joint ±5°. Wrong direction → `$D <joint> -1`, then `$S` to save.

> [!WARNING]
> Keep a hand on the 24 V switch. Do not change `J2_HARD_LOCK`, `J2_CURRENT_MAX_MA` or `J3_MIN/MAX_DEG` without reading the [firmware guide](docs/Huong_dan_firmware_robot_6_truc.pdf).

Serial calibration commands: `$P` (print), `$K j ratio`, `$D j ±1`, `$I j mA`, `$S` (save), `$R` (reset to defaults), `?` (driver status).

## 5. Folder map

| Path | Content | Area |
|---|---|---|
| `kinematics_poe.py` | PoE FK, Jacobian, DLS IK, IK with locked joints | Kinematics |
| `dong_hoc_step.py` | Joint points + axes (generated from CAD) | Kinematics |
| `donghoc.py` | DH table, Pieper IK (reference), joint limits, HOME | Kinematics |
| `robotarmver2/` | ESP32-S3 firmware and compiled `.bin` files | Firmware |
| `tests/` | Per-motor test sketches, `hieu_chinh_khop.py` calibration | Firmware |
| `docs/` | Kinematics and firmware guides (PDF + HTML source) | Docs |
| `assets/`, `src/cad/`, `Roboter.STEP` | All 3D-printed CAD | Mechanical |
| `main.py`, `uis/`, `robot_simulation.py`, `communication.py` | Control GUI, digital twin, USB communication | GUI |

## 6. Detailed guides
- 📘 [Kinematics for beginners (PDF, 13 pages)](docs/Huong_dan_dong_hoc_robot_6_truc.pdf) *(Vietnamese)*
- 📗 [Firmware & motion control (PDF, 14 pages)](docs/Huong_dan_firmware_robot_6_truc.pdf) *(Vietnamese)*
- 📝 [Changelog](logs/CHANGELOG.md)

## 7. Known limitations
- **Open loop:** no encoders, so a missed step goes unnoticed. Next step: AS5600/MT6701 encoders or closed-loop stepper servos.
- **J2 locked:** the workspace shrinks to a band; the cup tilts up to 15° at its edges.
- J1–J3 belt ratios are estimated from CAD; count the teeth or run `tests/hieu_chinh_khop.py` to calibrate.
