"""
Render the robot's wiring to a labelled PNG -- same house style as
isaac_lab/scripts/render_course_map.py in the LeKiwi repo (matplotlib only, no
Isaac / hardware deps, checked in and regenerable).

Two stacked panels:
  A  Power architecture  -- the two isolated supplies + the common ground bus
  B  Signal wiring       -- the Pi as hub, every peripheral, BCM pins on each
                            wire bundle, the slip-ring boundary, the ECHO divider

Pins mirror src/robot/motors.py + sensors.py and docs/build-guide.md sec.2-6.
Nothing is built yet -- this is the reference to wire against.

Usage:
    python hardware/wiring_diagram.py --out docs/wiring_diagram.png
"""

from __future__ import annotations

import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# --- palette (LeKiwi render_course_map.py) ----------------------------------
C_VPLUS = "#c9455b"   # V+ / motor-pack power
C_GND   = "#2b2b2b"   # ground
C_I2C   = "#2f6f9f"   # I2C bus
C_SHIFT = "#e2622a"   # level-shifted signal (the ECHO divider path)
C_CTRL  = "#7a7a7a"   # plain 3.3 V GPIO control / PWM
C_USB   = "#3fa34d"   # USB / UART
C_FC    = "#f4f2ec"
C_EC    = "#2b2b2b"
MONO = {"family": "monospace"}
_WBBOX = dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.92)


def block(ax, x, y, w, h, title, sub="", *, ec=C_EC):
    ax.add_patch(mpatches.FancyBboxPatch(
        (x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.7",
        facecolor=C_FC, edgecolor=ec, linewidth=2.0, zorder=3))
    ax.text(x + w / 2, y + h / 2 + (h * 0.16 if sub else 0), title,
            ha="center", va="center", fontsize=9.5, fontweight="bold",
            color=ec, zorder=4, **MONO)
    if sub:
        ax.text(x + w / 2, y + h / 2 - h * 0.16, sub, ha="center", va="center",
                fontsize=7.4, color="#5a5a5a", zorder=4, linespacing=1.5, **MONO)


def wire(ax, p0, p1, color=C_CTRL, style="-", lw=2.2, arrow=True):
    ax.annotate("", xy=p1, xytext=p0, zorder=2, annotation_clip=False,
                arrowprops=dict(arrowstyle="-|>" if arrow else "-", color=color,
                                linewidth=lw, linestyle=style, shrinkA=0, shrinkB=1,
                                mutation_scale=18))


def tag(ax, x, y, text, color="#333333", ha="center", box=True):
    ax.text(x, y, text, ha=ha, va="center", fontsize=7.1, color=color, zorder=6,
            linespacing=1.6, bbox=(_WBBOX if box else None), **MONO)


# --------------------------------------------------------------------------
def panel_power(ax):
    ax.set_title("A   Power architecture -- two isolated supplies, one shared ground",
                 fontsize=10.5, fontweight="bold", loc="left", pad=8)
    ax.set_xlim(0, 128)
    ax.set_ylim(0, 42)
    ax.set_aspect("equal")
    ax.axis("off")

    block(ax, 6, 26, 26, 12, "18650 x2 pack", "~7.4 V   motors only")
    block(ax, 6, 5, 26, 12, "USB power bank", "5 V / 2.4 A   Pi only")
    block(ax, 64, 24, 26, 15, "L298N", "+12V / VMS  &  GND")
    block(ax, 64, 4, 26, 13, "Raspberry Pi Zero 2 W", "micro-USB power in")

    # V+ lead with an inline kill switch (broken wire + lever)
    wire(ax, (32, 32), (45, 32), color=C_VPLUS, arrow=False)
    ax.plot([45, 50], [32, 36.5], color=C_VPLUS, lw=2.2, zorder=4)
    ax.scatter([45, 51], [32, 32], s=18, color=C_VPLUS, zorder=5)
    wire(ax, (51, 32), (64, 32), color=C_VPLUS)
    tag(ax, 48, 40, "KILL SWITCH", color=C_VPLUS)
    tag(ax, 34, 28.5, "+ lead (red)", color=C_VPLUS, ha="left")

    # USB power
    wire(ax, (32, 11), (64, 11), color=C_USB)
    tag(ax, 48, 14.5, "USB cable", color=C_USB)

    # common ground bus
    by = 1.6
    ax.plot([13, 99], [by, by], color=C_GND, lw=3.4, zorder=3)
    for gx, gy in [(16, 26), (24, 5), (73, 24), (81, 4)]:
        ax.plot([gx, gx], [by, gy], color=C_GND, lw=1.8, ls=(0, (4, 3)), zorder=2)
    ax.text(56, -1.6, "COMMON GROUND BUS  --  the only wire the two supplies share",
            ha="center", va="center", fontsize=7.3, color=C_GND, **MONO)

    ax.text(112, 34, "the Pi is NOT powered from\n"
                     "the L298N 5 V rail -- it\n"
                     "brown-outs under motor load",
            ha="center", va="center", fontsize=7, color=C_SHIFT, style="italic",
            linespacing=1.7, **MONO)


# --------------------------------------------------------------------------
def panel_signal(ax):
    ax.set_title("B   Signal wiring -- the Pi as hub   (pin numbers are Broadcom / BCM)",
                 fontsize=10.5, fontweight="bold", loc="left", pad=8)
    ax.set_xlim(0, 150)
    ax.set_ylim(0, 104)
    ax.set_aspect("equal")
    ax.axis("off")

    block(ax, 8, 40, 28, 30, "Raspberry Pi Zero 2 W", "40-pin header\n(no USB-A)")

    # --- L298N + motors ------------------------------------------------
    block(ax, 58, 83, 26, 15, "L298N driver", "under the chassis")
    block(ax, 114, 87, 32, 10, "Left drive motor")
    block(ax, 114, 72, 32, 10, "Right drive motor")
    wire(ax, (36, 66), (58, 88), color=C_CTRL)
    tag(ax, 47, 80, "ENA 12 . IN1 5 . IN2 6\nIN3 13 . IN4 19 . ENB 18   (+GND)")
    wire(ax, (84, 93), (114, 92), color=C_CTRL); tag(ax, 99, 95, "OUT1/2  L")
    wire(ax, (84, 88), (114, 77), color=C_CTRL); tag(ax, 99, 80, "OUT3/4  R")

    # --- AS5600 -----------------------------------------------------
    block(ax, 58, 61, 26, 13, "AS5600 encoder", "fixed post\nno slip ring", ec=C_I2C)
    wire(ax, (36, 60), (58, 67), color=C_I2C)
    tag(ax, 47, 64, "I2C . SDA 2 . SCL 3 . 3V3 . GND   (0x36)", color=C_I2C)

    # --- FS90R ----------------------------------------------------
    block(ax, 58, 42, 26, 13, "FS90R servo", "continuous\nstator side")
    wire(ax, (36, 53), (58, 49), color=C_CTRL)
    tag(ax, 47, 50, "SIG 25 . 5V . GND")

    # --- MPU-6050 IMU (Change 35) -- shares the I2C bus with the AS5600 --
    block(ax, 58, 25, 26, 13, "MPU-6050 IMU", "gyro Z\nimu_bracket", ec=C_I2C)
    wire(ax, (36, 57), (58, 31), color=C_I2C)
    tag(ax, 47, 30, "I2C . SDA 2 . SCL 3 . 3V3 . GND   (0x68)", color=C_I2C)

    # --- wheel encoders (Change 35) -- in the drive motors, back to the Pi
    wire(ax, (36, 44), (114, 84), color=C_CTRL)
    tag(ax, 92, 66, "encoders: L C1/C2 = 16/20 . R C1/C2 = 21/26   (+5V, GND)")

    # --- slip-ring boundary --------------------------------------
    ax.plot([103, 103], [5, 40], color="#8a8a8a", lw=1.7, ls=(0, (5, 4)), zorder=2)
    ax.text(103, 41.5, "SLIP RING", ha="center", va="bottom", fontsize=7.6,
            fontweight="bold", color="#666666", **MONO)
    ax.text(99, 7, "stator", ha="right", fontsize=6.8, color="#777777", **MONO)
    ax.text(107, 7, "rotor (turns)", ha="left", fontsize=6.8, color="#777777", **MONO)

    # --- HC-SR04 on the rotor ------------------------------------
    block(ax, 110, 18, 34, 15, "HC-SR04", "on the spinning head")

    # --- ECHO divider inset (stator side, before GPIO24) --------
    dx, dy, dw, dh = 60, 5, 26, 27
    ax.add_patch(mpatches.FancyBboxPatch((dx, dy), dw, dh,
                 boxstyle="round,pad=0.02,rounding_size=0.6",
                 facecolor="#fdf1ea", edgecolor=C_SHIFT, linewidth=1.7, zorder=3))
    ax.text(dx + dw / 2, dy + dh - 2.6, "ECHO divider  (stator side)",
            ha="center", fontsize=7, color=C_SHIFT, fontweight="bold", **MONO)
    ny = dy + dh - 10
    ax.plot([dx + 3, dx + 9.5], [ny, ny], color=C_SHIFT, lw=2.2, zorder=4)
    ax.add_patch(mpatches.Rectangle((dx + 9.5, ny - 1.7), 7, 3.4, facecolor="white",
                 edgecolor=C_SHIFT, lw=1.5, zorder=4))
    ax.text(dx + 13, ny + 3.6, "1k", ha="center", fontsize=6.6, color=C_SHIFT, **MONO)
    ax.plot([dx + 16.5, dx + 24], [ny, ny], color=C_SHIFT, lw=2.2, zorder=4)
    ax.text(dx + 2, ny + 3.6, "ECHO", ha="left", fontsize=6.6, color=C_SHIFT, **MONO)
    ax.text(dx + 24, ny + 3.6, "GPIO24", ha="right", fontsize=6.6, color=C_SHIFT, **MONO)
    ax.plot([dx + 20, dx + 20], [ny, ny - 7], color=C_SHIFT, lw=2.2, zorder=4)
    ax.add_patch(mpatches.Rectangle((dx + 18.3, ny - 14), 3.4, 7, facecolor="white",
                 edgecolor=C_SHIFT, lw=1.5, zorder=4))
    ax.text(dx + 23.5, ny - 10.5, "2k", ha="left", fontsize=6.6, color=C_SHIFT, **MONO)
    ax.plot([dx + 20, dx + 20], [ny - 14, ny - 17.5], color=C_GND, lw=2.2, zorder=4)
    ax.text(dx + 20, ny - 19.5, "GND", ha="center", fontsize=6.6, color=C_GND, **MONO)

    wire(ax, (36, 48), (dx, dy + dh - 6), color=C_SHIFT)
    tag(ax, 46, 40, "4 wires through the slip ring:\n"
                    "VCC 5V . TRIG 23 . ECHO* . GND", color=C_SHIFT)
    wire(ax, (dx + dw, dy + dh - 9), (110, 25), color=C_SHIFT)
    tag(ax, 95, 30, "* level-shifted", color=C_SHIFT)

    # --- LD19 direct to the GPIO UART (no USB-A on this board) --
    block(ax, 8, 12, 28, 13, "LD19 LiDAR", "360 deg DTOF")
    wire(ax, (22, 25), (22, 40), color=C_USB)
    tag(ax, 25, 33, "ribbon -> GPIO UART\nTX 14 . RX 15 . 5V . GND\n230400 8N1",
        color=C_USB, ha="left")

    handles = [
        Line2D([0], [0], color=C_VPLUS, lw=3, label="V+  (motor-pack power)"),
        Line2D([0], [0], color=C_GND, lw=3, label="GND  (common)"),
        Line2D([0], [0], color=C_CTRL, lw=3, label="3.3 V GPIO  (direction / PWM)"),
        Line2D([0], [0], color=C_I2C, lw=3, label="I2C bus"),
        Line2D([0], [0], color=C_SHIFT, lw=3, label="5 V -> 3.3 V via 1k/2k divider"),
        Line2D([0], [0], color=C_USB, lw=3, label="USB / UART"),
    ]
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(0.0, 1.0),
              fontsize=7.2, framealpha=0.96, borderaxespad=0.4,
              prop={"family": "monospace", "size": 7.2})


# --------------------------------------------------------------------------
def render(out_path: str) -> None:
    fig, (ax_p, ax_s) = plt.subplots(
        2, 1, figsize=(13, 14), gridspec_kw=dict(height_ratios=[0.9, 2.1]))
    fig.suptitle("LiDAR / Sonar Robot  --  Wiring reference",
                 fontsize=13.5, fontweight="bold", x=0.03, ha="left", y=0.992)
    fig.text(0.03, 0.955,
             "Shared chassis: 360 deg LiDAR on one build, spinning HC-SR04 turret on the "
             "other.  Nothing built yet -- wire in docs/build-guide.md order, bench-test "
             "each block first.",
             fontsize=8, color="#5a5a5a", ha="left", **MONO)
    panel_power(ax_p)
    panel_signal(ax_s)
    fig.tight_layout(rect=(0, 0, 1, 0.925))
    fig.savefig(out_path, dpi=200, bbox_inches="tight", facecolor="white")
    print(f"Saved {out_path}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/wiring_diagram.png")
    render(ap.parse_args().out)


if __name__ == "__main__":
    main()
