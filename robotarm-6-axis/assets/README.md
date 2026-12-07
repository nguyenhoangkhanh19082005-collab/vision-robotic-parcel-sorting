<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# Mechanical Design — 3D-printed Robot Arm and Station CAD

<p align="center">
  <img src="media/cad_tram_xoay_360.gif" width="720" alt="Full-station CAD model rotating 360 degrees">
  <br><sub>The whole station built from CAD: the 6-axis arm in its display pose (turned 50° towards the bins, arm raised), conveyor, camera gantry, ring light, sensor, vacuum pump unit and three sorting bins.</sub>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/CAD-STEP%20%7C%20STL-0A66C2" alt="STEP">
  <img src="https://img.shields.io/badge/Kernel-OpenCascade%20(OCP)-6B7280" alt="OpenCascade">
  <img src="https://img.shields.io/badge/3D%20print-PLA%20%2F%20PETG-F97316" alt="3D print">
  <img src="https://img.shields.io/badge/Station%20assembly-267%20bodies-10B981" alt="Parts">
</p>

> **Owner:** Member 1 (mechanical design – CAD). See the [main README](../../README.md) for the whole team.

This folder contains **all mechanical design work**: the printed parts of the arm, the modifications needed to fit geared motors, the gripper mount, the full-station model and the files sent for printing.

## Table of contents
1. [What beginners should know](#1-what-beginners-should-know)
2. [Design history](#2-design-history)
3. [Gallery](#3-gallery)
4. [Folder map](#4-folder-map)
5. [Opening and printing the files](#5-opening-and-printing-the-files)
6. [Regenerating parts with scripts](#6-regenerating-parts-with-scripts)
7. [References and credits](#7-references-and-credits)

## 1. What beginners should know
| Format | Used for | Open with |
|---|---|---|
| `.step` | Exact solid model, editable | Fusion 360, SolidWorks, FreeCAD |
| `.stl` | Triangle mesh for slicing and printing | Cura, PrusaSlicer, Bambu Studio |
| `.step.zip` | Large STEP (> 100 MB) compressed to fit GitHub's limit | Unzip, then open as `.step` |
| `*_description/` (URDF) | Robot description for ROS / simulators | RViz, PyBullet |

## 2. Design history

```mermaid
flowchart LR
    A[Original design<br/>Roboter.STEP] --> B[J1–J3 switched to<br/>1:27 geared motors]
    B --> C[Pulley flanges<br/>J2, J3 belts]
    C --> D[Belt tensioners,<br/>slide rails, shoes]
    D --> E[Shorter forearm,<br/>new J4 motor]
    E --> F[Long gripper mount]
    F --> G[Assembly v3]
    G --> H[Full-station assembly]
```

| Step | Folder | Problem → solution |
|---|---|---|
| Geared motors | `CAD_dong_co_1_27/` | NEMA17 alone lacked torque for shoulder and elbow → 1:27 planetary gearboxes, new motor seats, 43 mm J1 riser |
| Flanges | `CAD_mat_bich/`, `CAD_v2_dai_that_mat_bich/` | Pulleys slipped on the shaft → flanges bolted to the links |
| Belt tension | `CAD_cang_dai_J2_J3*/`, `Ranh_truot_cang_dai/`, `Guoc_truot_dai/`, `CAD_vo_J2_cang_dai_giua_nhanh/` | Slack belts caused lost steps → adjustable tensioners |
| Shortening | `CAD_rut_ngan/`, `CAD_dong_co_J4_17PM/` | Reduce gravity torque on the shoulder by shortening forearm and wrist housing |
| Gripper | `CAD_giac_hut/`, `CAD_giac_hut_dai/` | Long vacuum-cup mount for tall parcels, checked for collisions |
| Gravity compensation | `Mo_phong_bu_trong_luc_J2/` | Spring compensation study for the shoulder |
| Sorting bins | `goc_quay_sot/` | Four L-shaped corners glued on a board to form a bin |
| Full station | `CAD_tram_tong/` | Robot + conveyor + camera gantry + sensor + pump, with collision checks |

## 3. Gallery

| Robot assembly v3 | Full station |
|:---:|:---:|
| <img src="CAD_lap_rap_v3/anh_lap_rap_v3.png" width="380"> | <img src="CAD_tram_tong/tram_phan_loai_tong.png" width="380"> |
| **Long gripper mount** | **J2 gravity-compensation study** |
| <img src="CAD_giac_hut_dai/so_sanh_ga_cu_va_ga_dai.png" width="380"> | <img src="Mo_phong_bu_trong_luc_J2/mo_phong_bu_trong_luc_J2.gif" width="380"> |

<!-- MEDIA: Member 1 – add photos of the real printed and assembled robot (e.g. media/real_robot.jpg) -->

## 4. Folder map

| Path | Content |
|---|---|
| `../Roboter.STEP` | Original arm assembly |
| `CAD_lap_rap_v3/` | **Final robot assembly** (`.step.zip`) |
| `CAD_tram_tong/` | **Full-station assembly** (`.step.zip`, 267 bodies) |
| `Gui_xuong_in/` | Print-ready STLs, already oriented, grouped in batches A–F |
| `CAD/`, `ROBOTARM2_description/` | Per-link meshes used by the digital twin |
| `URDF/`, `Vinhne_description/` | Older URDF descriptions (reference) |
| `../src/cad/` | Python (OpenCascade) scripts that generate and modify the parts above |
| `../research/` | CAD analysis scripts: part listing, joint sweeps, torque checks |
| `../reports/` | Collision and torque check results and images |

## 5. Opening and printing the files
1. Download the `.step` or `.stl` you need (**Download raw file** on GitHub).
2. For the big assemblies download the `.step.zip`, unzip and open in Fusion 360 or FreeCAD.
3. To print, take the STLs in `Gui_xuong_in/` (already oriented). Suggested: PLA or PETG, 0.2 mm layers, 30–40 % infill, 4 walls for load-bearing parts (motor seats, flanges).

## 6. Regenerating parts with scripts
Every modified part is generated by code, so the work is reproducible:

```powershell
.\.venv\Scripts\python.exe robotarm-6-axis\src\cad\tao_ga_giac_hut_J6_dai.py
.\.venv\Scripts\python.exe robotarm-6-axis\src\cad\tao_goc_quay_sot.py 50 50
.\.venv\Scripts\python.exe robotarm-6-axis\src\cad\tao_gif_robot_va_tram.py    # README animations
```

Full-station assembly: run `tram_step_1_doc_robot.py` → `tram_step_2_gan_khau.py` → `tram_step_3_xuat_tram.py` → `tram_step_4_render.py` in order.

## 7. References and credits
- `Roboter.STEP`: original open-source arm design. <!-- Member 1: add the original author's name and link -->
- URDF packages exported with fusion2urdf, © 2018 Toshinori Kitamura, MIT License (see `ROBOTARM2_description/LICENSE`).
- Webcam, ring light, E18-D80NK sensor and AirTAC valve models come from public CAD libraries; the team only placed them in the station.
