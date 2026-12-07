<p align="right"><b>English</b> · <a href="README.vi.md">Tiếng Việt</a></p>

# SortingStation — integrated parcel sorting cell

![PyQt6](https://img.shields.io/badge/GUI-PyQt6-41CD52?logo=qt&logoColor=white)
![PyVista](https://img.shields.io/badge/3D-PyVista%20%2F%20VTK-F59E0B)
![Tests](https://img.shields.io/badge/tests-22%20passing-4FB985)

> **Owner:** Nguyễn Hoàng Khánh (vision, GUI & conveyor control). See the [main README](../README.md) for the whole team.

SortingStation merges the existing applications into **one PyQt6 program** and adds the whole-cell digital twin and the pick-and-place sequencer.

<p align="center"><img src="../docs/media/gui_2_mo_hinh_3d.png" width="860" alt="3D model tab"></p>

| Source | Location (kept in place) | Role in the integrated app |
|---|---|---|
| MachineVision: camera, QR, logo, label checks, ESP32 conveyor over UDP, automatic cycle, Supabase upload | `../Webcamandconveyor/too/MachineVision` | *Operation* page, *Conveyor & camera* tab |
| 6-axis robot GUI: jog, MoveL, USB connection, zero calibration, teach & replay | `../robotarm-6-axis` | *Robot* tab |
| Whole-cell digital twin + sorting sequencer | `sorting_station/` | *3D model* and *Sorting & poses* tabs, compact twin and robot card on the *Operation* page |

**Step-by-step operation guide (including how to film a demo): [docs/HUONG_DAN_VAN_HANH.md](docs/HUONG_DAN_VAN_HANH.md)** *(Vietnamese)*.

## Run

```bat
SortingStation\run_station.bat
```

or `..\.venv\Scripts\python.exe -m sorting_station.app` from the `SortingStation` folder. Shared Python environment: `.venv` at the repository root (Python 3.12, PyQt6, PyVista/VTK, OpenCV-contrib 4.10, zxing-cpp, pyserial).

No camera, robot or conveyor? It still opens: the robot runs in **SIMULATION** (twin only) and the conveyor shows `UNKNOWN`.

## User interface

- **Header** – status of camera, vision, conveyor, robot, data and web; clock; **Stop whole station** button (a software command, not a replacement for the hardware e-stop).
- **Parcel journey strip 1–5** – Camera inspection → To pick point → Waiting for pick → Robot drops into bin → Saved to web.
- **Operation** – live camera | automatic run (Start, *Parcel taken* / Space, compact twin, robot card) | last parcel, shift counters, history.
- **3D model** – large twin with the real CAD meshes of the robot, conveyor, camera gantry and bins. The robot shows the **measured** angles (ESP32-S3 telemetry) while they are fresh (< 0.5 s), otherwise the **commanded** angles.
- **Conveyor & camera** – manual belt control with ACK, focus metrics, logo sampling.
- **Robot** – the original robot GUI, restyled; kinematics replaced by the model that matches the twin.
- **Sorting & poses** – cycle log, pose table, pose teaching, reach check, speed.
- The mouse wheel never changes sliders or spin boxes, so a robot joint cannot be jogged by accident.

## Sorting flow

1. Automatic run: the camera stops the parcel and inspects it → `PASS` / `REJECT` / `MANUAL_REVIEW` + `destination_bin` (the order's chute in Supabase). A `PASS` parcel travels to the pick sensor and the robot starts when the ESP32 stops the belt there; other parcels fall into the reject chute at the end of the belt.
2. Mapping to three bins (`sorting.destination_map` and `decision_map` in `config/station.yaml`):
   - `DONG_BANG` (Red River Delta): `PASS` parcels of hub 1 (Hanoi), 3 (Hai Phong – Quang Ninh), 5 (Nam Dinh – Thanh Hoa).
   - `TRUNG_DU` (Midlands & Mountains): `PASS` parcels of hub 2 (Bac Ninh – Bac Giang – Lang Son), 4 (Thai Nguyen – Phu Tho).
   - `LOI` (Reject): `REJECT`, `MANUAL_REVIEW`, hub 0 or an unknown hub. The database still distinguishes damaged / needs-review in `sorting_logs.decision`.
3. With **Auto after INSPECT** (or the **SORT** button): conveyor forward for `conveyor_transfer_s` → STOP (waits for ACK) → robot: above pick → down → SUCK → lift → above bin → down → RELEASE → OFF → HOME.

Before running the real robot: the zero pose has been **saved**, telemetry is alive, measured angles match the commanded angles, and the conveyor is ONLINE (if used). Every pose is solved by IK and checked against joint limits before the robot moves; if the robot does not follow telemetry within `settle_timeout_s`, the cycle stops.

## Calibration before real runs (required)

1. Measure `robot.tool_length_mm` (vacuum gripper) and the real layout (`layout`) – current values are estimates.
2. *Robot* tab: jog the robot to the real pick point → *Sorting* tab, select `pick` → **RECORD CURRENT ROBOT POSE**. Repeat for `bin:DONG_BANG`, `bin:TRUNG_DU`, `bin:LOI`. Taught poses are stored in `config/taught_poses.json`.
3. Time how long the belt takes to carry a parcel from the camera to the pick point at the PWM in use → `conveyor_transfer_s`.
4. Try each cycle at low speed (10–15 °/s) with a hand on the motor power switch.

## Tests

```bat
cd SortingStation
..\.venv\Scripts\python.exe -m pytest -q tests
..\.venv\Scripts\python.exe scripts\smoke_screenshot.py
```

- `tests/test_robot_model.py` – model matches the twin (1e-16 difference), Jacobian, IK round trip, unreachable points rejected.
- `tests/test_sorting.py` – simulated and real cycles with fake robot and conveyor, missing ACK, robot not following, zero pose not saved, pose teaching.
- `scripts/smoke_screenshot.py` – opens the real GUI, runs one simulated cycle and screenshots every tab.
- `scripts/quay_gif_demo.py` – records the README GIFs from the GUI in simulation mode.

## Structure

```text
SortingStation/
  config/station.yaml        paths, robot connection, cell layout, sorting parameters
  sorting_station/
    app.py                   entry point
    main_window.py           integrated window (extends the MachineVision MainWindow)
    robot_model.py           PoE FK/IK from the CAD joint axes
    robot_bridge.py          embeds the robot GUI + control API + non-blocking telemetry
    cell_state.py            shared state of the cell
    cell_twin.py             PyVista digital twin of the whole cell
    sorting.py               pose planning + pick-and-place sequencer
    sorting_panel.py         sorting UI
  tests/  scripts/  reports/  logs/
```
