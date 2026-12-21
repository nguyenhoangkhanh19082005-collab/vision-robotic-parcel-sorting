<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

<h1 align="center">Automated Parcel Sorting Station</h1>

<p align="center">
  <b>2K machine vision · ESP32 conveyor · 3D-printed 6-axis robot arm · Web order tracking</b><br>
  A complete, small-scale parcel sorting cell built from scratch by a team of four students —<br>
  mechanics, electronics, firmware, kinematics, computer vision and software in one repository.
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/GUI-PyQt6%20%2B%20PyVista-41CD52?logo=qt&logoColor=white" alt="PyQt6">
  <img src="https://img.shields.io/badge/Vision-OpenCV%20%2B%20ZXing-5C3EE8?logo=opencv&logoColor=white" alt="OpenCV">
  <img src="https://img.shields.io/badge/Firmware-ESP32%20%2F%20ESP32--S3-E7352C?logo=espressif&logoColor=white" alt="ESP32">
  <img src="https://img.shields.io/badge/Kinematics-PoE%20%2B%20DLS-F59E0B" alt="Kinematics">
  <img src="https://img.shields.io/badge/Database-Supabase-3FCF8E?logo=supabase&logoColor=white" alt="Supabase">
  <img src="https://img.shields.io/badge/CAD-STEP%20%2B%203D%20print-F97316" alt="CAD">
  <img src="https://img.shields.io/badge/tests-200%2B%20passing-4FB985" alt="Tests">
</p>

<p align="center">
  <a href="#-demo">Demo</a> •
  <a href="#-features">Features</a> •
  <a href="#%EF%B8%8F-how-it-works">How it works</a> •
  <a href="#-getting-started">Getting started</a> •
  <a href="#-team">Team</a> •
  <a href="#-documentation">Docs</a>
</p>

<p align="center">
  <img src="docs/media/tram_digital_twin_chu_trinh.gif" width="900" alt="Digital twin of the whole station running one sorting cycle">
  <br><sub>The station software running one cycle: camera inspection → conveyor brings the parcel to the pick point → the robot drops it into the bin of its delivery region → the result is stored online.</sub>
</p>

> [!NOTE]
> **Almost complete (Dec 2026):** vision, station software, robot kinematics & firmware, electronics and the database are all in the repository. The mechanical CAD (3D models and print files) is being uploaded; the CAD animation and the [CAD README](robotarm-6-axis/assets/README.md) appear once it is in.

---

## 📖 Table of contents
- [About](#-about)
- [Demo](#-demo)
- [Features](#-features)
- [How it works](#%EF%B8%8F-how-it-works)
- [Results](#-results)
- [Getting started](#-getting-started)
- [Repository structure](#-repository-structure)
- [Team](#-team)
- [Documentation](#-documentation)
- [Known limitations](#%EF%B8%8F-known-limitations)
- [Acknowledgements](#-acknowledgements)

## 🧭 About

E-commerce sorting centres route thousands of parcels to the right delivery line every day. This project rebuilds that process as a **desk-sized, fully working station**:

1. **See** – a 2K webcam reads the QR code on the shipping label and checks the label, the courier logo and the box for damage.
2. **Move** – an ESP32-controlled conveyor stops the parcel under the camera, then carries good parcels to the pick point.
3. **Pick & place** – a **self-designed, 3D-printed 6-axis robot arm** picks the parcel with a vacuum cup and drops it into one of three bins: *Red River Delta*, *Midlands & Mountains*, or *Reject*.
4. **Record** – every result is written to a cloud database; the web app marks the order as `SORTED`.

<details>
<summary><b>New to robotics or machine vision? Start with this glossary</b></summary>

| Term | Meaning in this project |
|---|---|
| **Digital twin** | A 3D model on the PC that moves exactly like the real robot and conveyor |
| **Forward / inverse kinematics** | Joint angles → gripper position / gripper position → joint angles |
| **Firmware** | The program flashed into an ESP32 microcontroller that drives the motors |
| **UDP / USB serial** | How the PC talks to the boards: over Ethernet / over a USB cable |
| **Supabase** | A hosted PostgreSQL database shared by the station and the website |
| **QR / SIFT / RANSAC** | Barcode reading / feature matching / robust geometry fitting used for logo checks |

</details>

## 🎬 Demo

<!-- DEMO VIDEO: on github.com, edit this file and drag-and-drop an .mp4 (< 10 MB) of the real station onto the line below. GitHub uploads it and inserts a playable link. -->
> 📹 **Recorded run on the real belt** (camera footage + 3D twin replay): [watch the video](Webcamandconveyor/too/MachineVision/docs/media/demo.mp4) · 🤖 **Robot video:** _coming soon_

<p align="center"><img src="Webcamandconveyor/too/MachineVision/docs/media/demo_cycle.gif" width="820" alt="Recorded run: station camera next to the 3D twin"></p>

| Vision inspecting parcels on the real belt | Inspection steps on one label |
|:---:|:---:|
| <img src="docs/media/arrival_detection.gif" width="420"> | <img src="docs/media/inspection_steps.gif" width="420"> |
| **Parcel slips past → belt reverses → PASS** | **Vision station twin (1:1 CAD)** |
| <img src="Webcamandconveyor/too/MachineVision/docs/media/reverse_recovery.gif" width="420"> | <img src="Webcamandconveyor/too/MachineVision/docs/media/station_twin.png" width="420"> |
| **Robot pick & place (inverse kinematics)** | **Full-station CAD model** |
| <img src="robotarm-6-axis/docs/media/robot_chu_trinh_gap_tha.gif" width="420"> | <img src="robotarm-6-axis/assets/media/cad_tram_xoay_360.gif" width="420"> |

<details>
<summary><b>Screenshots of the station software (5 tabs)</b></summary>

| Operation | 3D model |
|:---:|:---:|
| <img src="docs/media/gui_1_van_hanh.png"> | <img src="docs/media/gui_2_mo_hinh_3d.png"> |
| **Conveyor & camera** | **Robot** |
| <img src="docs/media/gui_3_bang_tai_camera.png"> | <img src="docs/media/gui_4_robot.png"> |
| **Sorting & poses** | **A rejected parcel goes to the Reject bin** |
| <img src="docs/media/gui_5_phan_loai_tu_the.png"> | <img src="docs/media/tram_van_hanh_kien_loi.gif"> |

</details>

## ✨ Features

- **Machine vision** – QR decoding (ZXing-C++ with OpenCV fallback), courier-logo check (SIFT + RANSAC), torn-label and damaged-box detection, image-quality gate (focus, motion, glare).
- **Automatic station cycle** – the camera stops each parcel itself, inspects it, sends good parcels to the pick point and rejects the rest; parcels that slip past the camera are reversed back for inspection.
- **6-axis robot arm** – 3D-printed arm with 1:27 planetary gearboxes, TMC2209 drivers and a vacuum gripper; kinematics derived directly from the CAD assembly.
- **Real-time firmware** – ESP32-S3 + FreeRTOS: synchronised joints, trapezoidal velocity profiles, 40 kHz step generation, binary protocol with CRC16.
- **Digital twin** – PyVista 3D scene of the whole cell (real CAD meshes) that mirrors robot telemetry and conveyor state.
- **Teach & replay** – jog the robot by hand, record points per bin, replay them for demos.
- **Cloud logging** – results queued offline and uploaded in the background; a SQL trigger updates the order status.

## ⚙️ How it works

```mermaid
flowchart LR
    A[Parcel placed on belt] --> B[2K webcam<br/>detects the parcel]
    B -->|STOP over UDP| C[Inspection: QR, logo,<br/>torn label, damage]
    C -->|look up waybill| W[(Supabase)]
    C -->|PASS| D[Belt runs to sensor<br/>stops at pick point]
    C -->|REJECT| E[Reject bin]
    D --> F[6-axis robot picks<br/>drops into region bin]
    F -->|insert sorting_logs| W
    W -->|trigger| G[Web app: order SORTED]
```

| Layer | Main technologies | Folder |
|---|---|---|
| Mechanical | 3D-printed arm, 1:27 gearboxes, GT2 belts, camera gantry | `robotarm-6-axis/assets/` |
| Electronics | ESP32-S3 + 6× TMC2209, ESP32 + W5500 + BTS7960, optical sensor | `dien-dien-tu/` |
| Firmware | FreeRTOS, trapezoidal profiles, binary protocol + CRC16 | `robotarm-6-axis/robotarmver2/`, `…/MachineVision/firmware/` |
| Kinematics | Product of Exponentials from CAD, Damped-Least-Squares IK, joint locking | `robotarm-6-axis/kinematics_poe.py` |
| Vision | OpenCV, ZXing, SIFT + RANSAC, damage detection | `Webcamandconveyor/too/MachineVision/` |
| Station software | PyQt6, PyVista digital twin, pick-and-place sequencer | `SortingStation/`, `robotarm-6-axis/main.py` |
| Web | Supabase (PostgreSQL), SQL triggers, order-management website | `web-server/` |

## 📊 Results

| Test | Result |
|---|---|
| QR read rate on good parcels (real belt) | 100 % |
| Defective parcels (torn label, blurred / smeared QR) | All rejected into the Reject bin |
| Two parcels touching each other | Belt reverses the second one for re-inspection: 3/3 PASS |
| Inverse kinematics | 200/200 test points converged, 0.000 mm error on the model |
| Cloud logging | Trigger switches orders to `SORTED`, verified on the live database |
| Automated tests | 200+ (vision, communication, robot model, sequencer) |

## 🚀 Getting started

**Requirements:** Windows 10/11, Python 3.12, Git. No hardware needed – without a camera, robot or conveyor the software runs in simulation mode.

```powershell
git clone https://github.com/nguyenhoangkhanh19082005-collab/vision-robotic-parcel-sorting.git
cd vision-robotic-parcel-sorting
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r robotarm-6-axis\requirements.txt
.\.venv\Scripts\python.exe -m pip install -e "Webcamandconveyor\too\MachineVision[dev,database]"
```

| Task | Command (from the repository root) |
|---|---|
| Run the integrated station (recommended) | `SortingStation\run_station.bat` |
| Robot GUI only | `cd robotarm-6-axis` then `..\.venv\Scripts\python.exe main.py` |
| Vision GUI only | `Webcamandconveyor\too\MachineVision\run_vision_gui.bat` |
| Run tests | `cd SortingStation` then `..\.venv\Scripts\python.exe -m pytest -q` |
| Re-record the README GIFs | `.\.venv\Scripts\python.exe SortingStation\scripts\quay_gif_demo.py` |

To log results to the cloud, create `Webcamandconveyor\too\MachineVision\.env` from `.env.example` (Supabase URL and key). Without it the software runs in local test mode.

## 📁 Repository structure

```text
.
├── robotarm-6-axis/                     6-axis robot arm
│   ├── assets/  src/cad/  research/       ← Mechanical: CAD, part generators, analysis
│   ├── kinematics_poe.py  donghoc.py      ← Kinematics
│   ├── robotarmver2/                      ← Robot firmware (ESP32-S3)
│   ├── docs/                              ← Kinematics & firmware guides (PDF)
│   └── main.py  uis/  robot_simulation.py ← Robot control GUI + digital twin
├── Webcamandconveyor/too/MachineVision/
│   ├── src/machine_vision/                ← Vision pipeline + GUI
│   ├── firmware/                          ← Conveyor firmware (ESP32)
│   └── hardware/                          ← Conveyor schematic
├── SortingStation/                        ← Integrated station software
├── dien-dien-tu/                          ← Electronics: schematics, pinout, parts list
├── web-server/                            ← Website + database
└── docs/media/                            ← GIFs and screenshots for this README
```

> Keep this layout: `SortingStation` locates the other two projects through relative paths in `SortingStation/config/station.yaml`.

## 👥 Team

| | Member | Role | Main contributions |
|---|---|---|---|
| 🛠️ | **&lt;Member 1&gt;** ([@github-1](https://github.com/)) | Mechanical design – CAD | Arm redesign for geared motors, belt tensioners, gripper mount, full-station assembly, print files → [CAD README](robotarm-6-axis/assets/README.md) |
| 👁️ | **Nguyễn Hoàng Khánh** ([@nguyenhoangkhanh19082005-collab](https://github.com/nguyenhoangkhanh19082005-collab)) | Vision, GUI & conveyor control | Vision pipeline, integrated station GUI and robot GUI, digital twin, conveyor firmware & UDP protocol, pick-and-place sequencer → [Vision](Webcamandconveyor/too/MachineVision/README.md) · [Station](SortingStation/README.md) |
| 🧮 | | Robot kinematics & firmware | PoE model from CAD, inverse kinematics with a locked joint, ESP32-S3 motion firmware, flashing & joint calibration → [Robot README](robotarm-6-axis/README.md) |
| ⚡ | | Electronics & server | Robot and conveyor control wiring, parts list, Supabase database, trigger and views → [Electronics](dien-dien-tu/README.md) · [Web & database](web-server/README.md) |

The repository owner also took over the kinematics, firmware, electronics and server parts. Uploading the CAD part: [docs/MEMBER_UPLOAD_GUIDE.md](docs/MEMBER_UPLOAD_GUIDE.md).

## 📚 Documentation

| Document | For |
|---|---|
| [How the vision system was built](Webcamandconveyor/too/MachineVision/docs/how-it-was-built.md) | Every vision algorithm explained step by step, with figures from the real belt |
| [Beginner's guide](HUONG_DAN_NGUOI_MOI.md) *(Vietnamese)* | Setup, code map, how to modify the code |
| [Station operation guide](SortingStation/docs/HUONG_DAN_VAN_HANH.md) *(Vietnamese)* | Running the real station step by step |
| [Robot kinematics (PDF)](robotarm-6-axis/docs/Huong_dan_dong_hoc_robot_6_truc.pdf) *(Vietnamese)* | FK, IK, Jacobian, DH vs PoE |
| [Robot firmware (PDF)](robotarm-6-axis/docs/Huong_dan_firmware_robot_6_truc.pdf) *(Vietnamese)* | Motion control, drivers, protocol |
| [Mechanical design](robotarm-6-axis/assets/README.md) | Design history, print files |
| [Electronics](dien-dien-tu/README.md) · [Web server](web-server/README.md) | Pinout, parts, database |

## ⚠️ Known limitations
- The robot is **open-loop** (no encoders): after a missed step, the zero pose must be saved again.
- The shoulder joint **J2 is locked** after its belt broke; the arm works with 5 joints and the gripper may tilt up to 15°.
- Real label photos contain names and phone numbers, so they are **not** in the repository; replay tests are skipped when the data is missing.

## 🙏 Acknowledgements
The original arm design `Roboter.STEP` and the open-source tools we used are credited in the [CAD README](robotarm-6-axis/assets/README.md#7-references-and-credits). Course project — *Introduction to Mechatronics*, 2026.
