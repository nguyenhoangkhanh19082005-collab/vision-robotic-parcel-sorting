<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# Parcel Vision System

![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-4.10-5C3EE8?logo=opencv&logoColor=white)
![QR](https://img.shields.io/badge/QR-ZXing--C%2B%2B-555)
![GUI](https://img.shields.io/badge/GUI-PyQt6-41CD52?logo=qt&logoColor=white)
![Firmware](https://img.shields.io/badge/Firmware-ESP32%20%2B%20W5500-E7352C?logo=espressif&logoColor=white)
![Tests](https://img.shields.io/badge/tests-183%20passing-4FB985)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> **Owner:** Nguyễn Hoàng Khánh (vision, GUI & conveyor control). See the [main README](../../../README.md) for the whole team. The full Vietnamese manual is in [README.vi.md](README.vi.md).

Machine-vision inspection of parcels on a conveyor: QR decoding, courier-logo check, torn-label and damage detection, a PyQt6 operator GUI and a 3D digital twin. An ESP32 + W5500 board drives the conveyor over Ethernet UDP. In automatic mode the camera stops each parcel for inspection, good parcels travel to the robot's pick point, defective ones drop into the reject chute, and every result is sent to the web database (Supabase).

<p align="center">
  <img src="docs/media/demo_cycle.gif" width="760" alt="Recorded run: station camera next to the 3D twin">
  <br><sub>A recorded run on the real belt (25 Nov 2026): what the station camera saw, replayed at its real timestamps, next to the 3D twin driven by the same events. Label text is blurred. ▶️ <a href="docs/media/demo.mp4">Full video (mp4)</a></sub>
</p>

| | |
|---|---|
| Version | `0.4.0` |
| Status | Prototype, run on the real belt on 25 Nov 2026 (52 recorded cases, replayed with 0 errors) |
| Platform | Windows, Python 3.11/3.12, USB webcam |
| Default mode | Automatic run on the belt, results uploaded to Supabase (needs `.env`; falls back to local test mode) |

## Demo

| Parcel arrival: camera + background difference | Inspection steps on one label |
|:---:|:---:|
| <img src="docs/media/arrival_detection.gif" width="420"> | <img src="docs/media/inspection_steps.gif" width="420"> |
| **Parcel slips past the camera → belt reverses → PASS** | **3D twin of the vision station (1:1 CAD)** |
| <img src="docs/media/reverse_recovery.gif" width="420"> | <img src="docs/media/station_twin.png" width="420"> |

Every image above is generated from real recordings by scripts in this folder (`scripts/make_readme_media.py`, `scripts/make_demo_video.py`), nothing is staged.

> 📘 **New to machine vision?** Read **[How it was built](docs/how-it-was-built.md)** ([Tiếng Việt](docs/vi/QUY_TRINH_XAY_DUNG.md)) – every algorithm step explained with figures from the real belt.

## Features

| Component | What it does | Current scope |
|---|---|---|
| Capture | Webcam connection, live view, burst capture for inspection | Real resolution/FPS depend on camera and driver |
| Image quality | Focus, motion and glare scoring; picks the best frame | Thresholds are calibrated per setup |
| QR | ZXing-C++ with OpenCV fallback; payload and waybill number | QR must be visible and sharp enough |
| Parcel localisation | QR as anchor; parcel = region differing from the empty-belt background | Geometric method, no learned detector |
| Logo | SIFT features, matching and RANSAC; template captured from the GUI | Compared with the calibrated logo template |
| Damage | Torn label edges, dented/missing box edges, holes in the carton, measured relative to the QR size | 2D top view only |
| HMI | One *Operation* page: camera, automatic run, parcel result, shift counters, history, journey strip 1–5 | Manual or automatic inspection |
| Digital twin | Orbit/pan/zoom, layers, simulated 6-axis robot | Software-built scene |
| Conveyor | Manual UDP control; automatic cycle stops the parcel in frame → inspect → good parcels to the pick point, bad ones to the reject chute; parcels that slip past are reversed | Firmware v2.1 (2200 ms delayed stop at the pick point), fixed PWM 40 |
| Data | Local cache of `orders` (refreshed every 60 s); `sorting_logs` written by a background thread with an offline outbox; trigger sets the order to `SORTED` | Trigger verified on the live database |

## Pipeline

```text
Webcam → frame burst → image-quality gate → selected frame
                                             │
                          ┌──────────────────┼──────────────────┐
                          ▼                  ▼                  ▼
                       QR decode      A6 label rectify     Parcel localisation
                          │                  │                  │
                     Waybill number     Logo matching      Damage checks
                          └──────────────────┼──────────────────┘
                                             ▼
                                 PASS / REJECT / MANUAL_REVIEW
                                             ▼
                              GUI + evidence images + logs

Automatic cycle: belt at PWM 40 → parcel fully in frame → STOP → burst → inspect
                 → PASS: run to the pick point, ESP32 stops 2200 ms after the sensor → robot picks
                 → REJECT: run past the sensor, drop into the reject chute
                 → result to outbox → background upload to Supabase → trigger sets order SORTED
```

## Quick start

Pinned versions the station ran with are in [`requirements.txt`](requirements.txt). From this folder (or use the shared `.venv` at the repository root, see the [main README](../../../README.md#-getting-started)):

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e .
.\.venv\Scripts\python.exe -m machine_vision.app --config .\config\default.yaml
```

The GUI opens without a webcam or conveyor; "camera not connected" and "controller not configured" are normal at start-up.

## Conveyor control (ESP32 + W5500)

| Item | Value |
|---|---|
| ESP32 / W5500 IP | `192.168.2.100` (laptop e.g. `192.168.2.10`, mask `255.255.255.0`) |
| Command / event ports | UDP `8120` / `8121` |
| Commands | `PING`, `FWD:<pwm>`, `REV:<pwm>`, `STOP:0`, `AUTO:1:<ms>`, `STATUS` |
| Safety | Motor stops after 3 s without commands; UDP STOP does **not** replace a hardware e-stop |

Firmware: [`firmware/conveyor_sensor/conveyor_sensor.ino`](firmware/conveyor_sensor/conveyor_sensor.ino) · flashing notes: [`NAP_FIRMWARE.md`](firmware/conveyor_sensor/NAP_FIRMWARE.md) · protocol and pinout: [`docs/esp32_contract.md`](docs/esp32_contract.md).

## Tests

```powershell
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\.venv\Scripts\python.exe -m pytest -q -p no:cacheprovider --basetemp=build\pytest-temp
```

183 tests as of 25 Nov 2026: image algorithms, classification rules, `sorting_logs` upload (background, offline, restart), UDP protocol, automatic cycle against a simulated ESP32, and **52 replays of real belt recordings**. The real recordings (`dataset/station_runs/`) are not published because labels show names and phone numbers; those tests are skipped when the data is missing.

## Structure

```text
MachineVision/
├── src/machine_vision/   vision pipeline, camera, GUI, twin, UDP controller
├── config/               configuration and calibration
├── assets/               logo templates, twin manifest, station meshes
├── firmware/             conveyor ESP32 firmware
├── hardware/             conveyor schematic
├── tests/                automated tests
├── scripts/              capture, calibration, evaluation, build
└── docs/                 design and integration notes (mostly Vietnamese)
```

## Technical documents

| Document | Content |
|---|---|
| [How it was built](docs/how-it-was-built.md) · [Tiếng Việt](docs/vi/QUY_TRINH_XAY_DUNG.md) | Beginner-friendly walkthrough of every algorithm, with figures |
| [Vision principles (PDF)](docs/vi/Giai_thich_nguyen_ly_Vision.pdf) *(Vietnamese)* | Theory behind QR, logo matching and damage detection |
| [RESOURCES.md](RESOURCES.md) | Methods, algorithms, references, work status |
| [Architecture](docs/architecture.md) | Components and data flow |
| [ESP32 protocol](docs/esp32_contract.md) | UDP, ACK, pinout, hardware limits |
| [Automatic cycle](docs/station_auto_cycle.md) | State machine, safety, rehearsal results |
| [Vision redesign](docs/vision_redesign.md) | Torn labels, parcel segmentation, QR/logo after station assembly |
| [Pretrained models](docs/ml_pretrained_eval.md) | SAM2, Grounding DINO, DINOv2 evaluation |
| [HMI & digital twin](docs/hmi_digital_twin.md) | UI design and state model |

## Limitations

Reliability still depends on a visible QR, box shape, background and lighting. Dark prints or shadows can look like holes; damage on hidden faces is not detected. There is not yet enough labelled data to publish accuracy/precision/recall for the whole system.

## License

The vision software in this folder is released under the [MIT License](LICENSE).
