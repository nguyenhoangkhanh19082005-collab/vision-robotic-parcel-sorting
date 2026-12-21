"""Draw the robot controller wiring diagram used in dien-dien-tu/README.md.

Every pin number below is copied from robotarm-6-axis/robotarmver2/robotarmver2.ino
(STEP_PINS, DIR_PINS, ENABLE_PIN, RX1/TX1, RX2/TX2, PUMP_PIN, VALVE_PIN, MOTOR_CURRENTS).
If you rewire the board, change the firmware first, then this table, then re-run:

    python dien-dien-tu/make_wiring_figure.py
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

OUT = Path(__file__).resolve().parent / "media" / "robot_controller_wiring.png"

# joint, STEP, DIR, UART bus, driver address, run current (mA), motor
JOINTS = [
    ("J1", 1, 2, "UART1", 0, 1500, "NEMA17 + 1:27 gearbox"),
    ("J2", 4, 5, "UART1", 1, 500, "NEMA17 + 1:27 gearbox"),
    ("J3", 6, 7, "UART1", 2, 1770, "NEMA17 + 1:27 gearbox"),
    ("J4", 15, 16, "UART2", 0, 400, "17HS13 + 5.18 gearbox"),
    ("J5", 40, 41, "UART2", 1, 1400, "17PM stepper"),
    ("J6", 38, 39, "UART2", 2, 900, "17HS3401"),
]

C_MCU, C_DRV, C_MOT = "#fde2e1", "#e6e1fb", "#e3f1fb"
C_PWR, C_IO = "#fff1cc", "#dcf5e7"
C_STEP, C_UART1, C_UART2, C_EN = "#c0392b", "#2563eb", "#7c3aed", "#6b7280"


def box(ax, x, y, w, h, color, title, lines=(), fs=9):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12",
                                fc=color, ec="#374151", lw=1.2))
    ax.text(x + w / 2, y + h - 0.22, title, ha="center", va="top", fontsize=fs + 1.5, weight="bold")
    for i, line in enumerate(lines):
        ax.text(x + w / 2, y + h - 0.62 - i * 0.32, line, ha="center", va="top", fontsize=fs, color="#1f2937")


def wire(ax, x0, y0, x1, y1, color, label=None, lw=1.6, ls="-", label_at=0.5, dy=0.08):
    ax.plot([x0, x1], [y0, y1], color=color, lw=lw, ls=ls, solid_capstyle="round")
    if label:
        lx = x0 + (x1 - x0) * label_at
        ly = y0 + (y1 - y0) * label_at
        ax.text(lx, ly + dy, label, ha="center", va="bottom", fontsize=7.6, color=color, weight="bold")


def main():
    fig, ax = plt.subplots(figsize=(15, 9.6), dpi=130)
    ax.set_xlim(0, 20)
    ax.set_ylim(0, 13)
    ax.axis("off")

    ax.text(10, 12.75, "Robot controller wiring: ESP32-S3 + 6 x TMC2209", ha="center",
            fontsize=16, weight="bold")
    ax.text(10, 12.3, "Pin numbers taken from the firmware (robotarmver2.ino). "
                      "Each TMC2209 gets STEP/DIR pulses plus a UART line for current and microstep settings.",
            ha="center", fontsize=9.5, color="#4b5563")

    # MCU
    mx, my, mw, mh = 1.0, 3.0, 4.2, 8.3
    box(ax, mx, my, mw, mh, C_MCU, "ESP32-S3 DevKit",
        ["USB 115200 baud to the PC", "FreeRTOS motion firmware", "",
         "GPIO14  EN (all drivers, LOW = on)", "GPIO17/18  UART1 RX/TX",
         "GPIO8/9    UART2 RX/TX", "GPIO10  pump (L298N IN1)",
         "GPIO11  valve (L298N IN3)"])
    ax.text(mx + mw / 2, my + 0.35, "TX goes through a 1 kOhm resistor\nto each driver's PDN_UART pin",
            ha="center", fontsize=8, color="#6b7280", style="italic")

    # PC
    box(ax, 1.0, 11.75, 4.2, 0.45, "#f3f4f6", "PC  (station GUI)", fs=8.0)
    wire(ax, 3.1, 11.75, 3.1, my + mh, "#111827")
    ax.text(3.25, 11.5, "USB", fontsize=7.6, weight="bold", va="center")

    # drivers + motors
    dx, dw, dh = 9.0, 3.6, 1.32
    mox, mow = 14.6, 4.6
    ys = [10.2 - i * 1.55 for i in range(6)]
    bus_x = {"UART1": 7.6, "UART2": 8.1}
    for (j, st, di, bus, addr, ma, motor), y in zip(JOINTS, ys):
        box(ax, dx, y, dw, dh, C_DRV, f"TMC2209  {j}",
            [f"UART addr {addr}  |  run {ma} mA" + ("*" if j == "J2" else "")], fs=8.3)
        # STEP/DIR pair from the MCU edge
        yy = y + dh * 0.62
        wire(ax, mx + mw, yy, dx, yy, C_STEP, f"STEP {st} / DIR {di}", label_at=0.42)
        # UART bus drop
        ub = y + dh * 0.25
        wire(ax, bus_x[bus], ub, dx, ub, C_UART1 if bus == "UART1" else C_UART2, lw=1.2)
        # motor
        box(ax, mox, y + 0.12, mow, dh - 0.24, C_MOT, f"{j} motor", [motor], fs=8.3)
        wire(ax, dx + dw, y + dh / 2, mox, y + dh / 2, "#374151", "A1 A2 B1 B2", label_at=0.5)

    # UART buses (vertical) and their feed from the MCU
    for bus, color, yrange, ymcu in (("UART1", C_UART1, (ys[2], ys[0]), 7.3),
                                     ("UART2", C_UART2, (ys[5], ys[3]), 6.9)):
        x = bus_x[bus]
        y_lo, y_hi = yrange[0] + dh * 0.25, yrange[1] + dh * 0.25
        wire(ax, x, y_lo, x, y_hi, color, lw=2.2)
        y_feed = min(max(ymcu, y_lo), y_hi)
        wire(ax, mx + mw, ymcu, x, ymcu, color, lw=1.2, ls="--")
        wire(ax, x, ymcu, x, y_feed, color, lw=1.2, ls="--")
        ax.text(x, y_lo - 0.32, bus, color=color, fontsize=8.5, weight="bold", ha="center")

    # vacuum tool
    box(ax, 1.0, 0.5, 4.2, 2.1, C_IO, "L298N  (vacuum tool)",
        ["OUT1  vacuum pump", "OUT3  solenoid valve", "IN1 = GPIO10, IN3 = GPIO11"], fs=8.3)
    wire(ax, 3.1, 2.6, 3.1, my, "#059669")
    ax.text(3.25, 2.8, "GPIO10 / 11", fontsize=7.6, color="#059669", weight="bold", va="center")

    # power
    box(ax, 5.9, 0.5, 7.2, 1.35, C_PWR, "Power",
        ["24 V  ->  TMC2209 VM (motors)    12 V  ->  L298N (pump, valve)",
         "Common GND for both supplies and the ESP32"], fs=8.3)
    ax.text(15.0, 0.95, "* J2 current is capped at 700 mA in firmware\n  to protect its 240-2GT-6 belt (J2 is locked).",
            fontsize=8.3, color="#6b7280")
    ax.text(15.0, 1.85, "Power-up order: 24 V first, then USB,\nso the drivers answer on UART at boot.",
            fontsize=8.3, color="#b45309", weight="bold")

    OUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT, bbox_inches="tight", facecolor="white")
    print("saved", OUT)


if __name__ == "__main__":
    main()
