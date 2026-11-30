"""
Draws the robot's wiring as a picture (a PNG), wire by wire. Each numbered wire gets one row
that shows the pin it leaves, the pin it lands on, and the wire in its real colour. The rows sit on
a grid, so nothing can overlap.

The pins match src/robot/motors.py, sensors.py, odometry.py and sections 2 to 6 of
docs/build-guide.md. The Pi's pins are given by their position on the 40-pin header and by their
GPIO number.

The wire colours:
  * "own lead"  -- the colour the part comes with (the FS90R servo and the 18650 holder).
  * Every other wire is a jumper wire (a "Dupont" wire) from the ELEGOO set in the parts list
    (black, brown, red, orange, yellow, green, blue, purple, grey, white). Some parts come with
    cables whose colours differ between sellers (the motors with wheel sensors, the slip ring and
    the LD19). Match those by the pin name printed on the part, never by colour.

How to use it:
    python docs/figures/scripts/wiring_diagram.py --out docs/figures/wiring_diagram.png
"""

from __future__ import annotations

import argparse
import textwrap

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt

MONO = {"family": "monospace"}
INK = "#222222"
MUTED = "#666666"
BOX_FC = "#f4f2ec"
EDGE = "#555555"

COLOURS = {
    "red": "#d62839", "black": "#151515", "orange": "#f28c28", "yellow": "#f2d024",
    "green": "#2f9e44", "blue": "#2a6fdb", "purple": "#8e44ad", "grey": "#9a9a9a",
    "white": "#ffffff", "brown": "#7b4a2b", "usb": "#151515", "as supplied": "#b8b8b8",
}

# --- the layout (in drawing units: x runs from 0 to 100 across 13 in, and each y unit is 0.5 in) ---
FIG_W = 13.0
UNIT_IN = 0.5
X_ID, X_SRC, W_SRC = 0.6, 6.0, 25.0
X_MID, W_MID = 42.0, 17.0
X_DST, W_DST = 69.0, 29.0
ROW_H, BOX_H = 1.55, 1.05

Pi = "Raspberry Pi 4"


def pin(n, gpio=None):
    return f"header pin {n}" + (f"  (GPIO {gpio})" if gpio is not None else "")


# Each section is (title, note, [rows]). A row is (id, from, middle, to, colour, own_lead).
# "from", "middle" and "to" are (part, pin) pairs. The middle is None for a wire that goes straight through.
SECTIONS = [
    ("1  POWER  --  two supplies, one shared ground",
     "The Pi runs from its own power bank. Never feed it from the L298N's +5V terminal: motor current "
     "makes that rail sag and resets the Pi. Leave the L298N 5V-EN jumper on, and the +5V terminal empty.",
     [
         ("W1", ("2 x 18650 holder (7.4 V)", "red lead  (+)"), ("Kill switch", "in the + lead"),
          ("L298N", "+12V (VMS) screw terminal"), "red", True),
         ("W2", ("2 x 18650 holder", "black lead  (-)"), None,
          ("L298N", "GND screw terminal"), "black", True),
         ("W3", ("L298N", "GND screw terminal"), None,
          ("Breadboard", "GND rail"), "black", False),
         ("W4", ("USB power bank", "USB-C port"), None,
          (Pi, "USB-C power in"), "usb", True),
     ]),
    ("2  RAILS  --  three breadboard rails, each fed by one Pi pin",
     "Every 3.3 V, 5 V and ground connection below lands on a rail. The Pi's header has only two 3V3 pins, "
     "so the rails are what let six devices share them.",
     [
         ("W5", (Pi, pin(1) + "  3V3"), None, ("Breadboard", "+3V3 rail"), "orange", False),
         ("W6", (Pi, pin(2) + "  5V"), None, ("Breadboard", "+5V rail"), "red", False),
         ("W7", (Pi, pin(6) + "  GND"), None, ("Breadboard", "GND rail"), "black", False),
     ]),
    ("3  L298N MOTOR DRIVER  --  control wires from the Pi",
     "Pull the ENA and ENB jumper caps off the L298N so the Pi's PWM controls speed. Ground is W3.",
     [
         ("W8", (Pi, pin(32, 12)), None, ("L298N", "ENA   left speed (PWM)"), "grey", False),
         ("W9", (Pi, pin(29, 5)), None, ("L298N", "IN1   left direction"), "purple", False),
         ("W10", (Pi, pin(31, 6)), None, ("L298N", "IN2   left direction"), "blue", False),
         ("W11", (Pi, pin(33, 13)), None, ("L298N", "IN3   right direction"), "green", False),
         ("W12", (Pi, pin(35, 19)), None, ("L298N", "IN4   right direction"), "yellow", False),
         ("W13", (Pi, pin(12, 18)), None, ("L298N", "ENB   right speed (PWM)"), "white", False),
     ]),
    ("4  DRIVE MOTORS  --  L298N outputs to the two motors",
     "Use the two thick motor leads of each 6-pin cable (M+ and M-). Their colours vary by listing, so go by "
     "the labels on the motor. If a wheel turns backward, swap that motor's two leads.",
     [
         ("W14", ("L298N", "OUT1"), None, ("Left motor", "M+"), "as supplied", True),
         ("W15", ("L298N", "OUT2"), None, ("Left motor", "M-"), "as supplied", True),
         ("W16", ("L298N", "OUT3"), None, ("Right motor", "M+"), "as supplied", True),
         ("W17", ("L298N", "OUT4"), None, ("Right motor", "M-"), "as supplied", True),
     ]),
    ("5  WHEEL ENCODERS  --  the other four pins of each motor's 6-pin cable",
     "Power the encoders from 3.3 V, never 5 V: their outputs swing to their supply voltage and the Pi's "
     "pins tolerate only 3.3 V.",
     [
         ("W18", ("Left encoder", "A"), None, (Pi, pin(36, 16)), "green", False),
         ("W19", ("Left encoder", "B"), None, (Pi, pin(38, 20)), "white", False),
         ("W20", ("Right encoder", "A"), None, (Pi, pin(40, 21)), "purple", False),
         ("W21", ("Right encoder", "B"), None, (Pi, pin(37, 26)), "grey", False),
         ("W22", ("Breadboard", "+3V3 rail"), None, ("Left encoder", "VCC"), "orange", False),
         ("W23", ("Breadboard", "GND rail"), None, ("Left encoder", "GND"), "black", False),
         ("W24", ("Breadboard", "+3V3 rail"), None, ("Right encoder", "VCC"), "orange", False),
         ("W25", ("Breadboard", "GND rail"), None, ("Right encoder", "GND"), "black", False),
     ]),
    ("6  I2C BUS  --  MPU-6050 (address 0x68) and AS5600 (0x36) share one pair of wires",
     "Both boards hang off the same two Pi pins through a breadboard row each. "
     "i2cdetect -y 1 should list 0x36 and 0x68.",
     [
         ("W26", (Pi, pin(3, 2) + "  SDA"), None, ("Breadboard", "SDA row"), "blue", False),
         ("W27", (Pi, pin(5, 3) + "  SCL"), None, ("Breadboard", "SCL row"), "yellow", False),
         ("W28", ("Breadboard", "SDA row"), None, ("MPU-6050 (GY-521)", "SDA"), "blue", False),
         ("W29", ("Breadboard", "SCL row"), None, ("MPU-6050 (GY-521)", "SCL"), "yellow", False),
         ("W30", ("Breadboard", "+3V3 rail"), None, ("MPU-6050 (GY-521)", "VCC"), "orange", False),
         ("W31", ("Breadboard", "GND rail"), None, ("MPU-6050 (GY-521)", "GND"), "black", False),
         ("W32", ("Breadboard", "SDA row"), None, ("AS5600 board", "SDA"), "blue", False),
         ("W33", ("Breadboard", "SCL row"), None, ("AS5600 board", "SCL"), "yellow", False),
         ("W34", ("Breadboard", "+3V3 rail"), None, ("AS5600 board", "VCC"), "orange", False),
         ("W35", ("Breadboard", "GND rail"), None, ("AS5600 board", "GND"), "black", False),
     ]),
    ("7  FS90R TURRET SERVO  --  fixed side, no slip ring",
     "The servo's own lead is brown (-), red (+), orange (signal). Push a female Dupont onto each pin of "
     "its 3-pin plug.",
     [
         ("W36", ("FS90R servo", "orange lead  (signal)"), None, (Pi, pin(22, 25)), "orange", True),
         ("W37", ("FS90R servo", "red lead  (+)"), None, ("Breadboard", "+5V rail"), "red", True),
         ("W38", ("FS90R servo", "brown lead  (-)"), None, ("Breadboard", "GND rail"), "brown", True),
     ]),
    ("8  HC-SR04  --  four wires through the slip ring, ECHO divider on the fixed side",
     "ECHO is a 5 V signal: it never goes straight to the Pi. 1 kOhm from ECHO to GPIO 24, and 2 kOhm from "
     "GPIO 24 to ground (W43, W44). Slip-ring lead colours vary by listing: tag each rotor and stator "
     "pair, and check continuity with a meter before connecting. Two of the six ways stay spare.",
     [
         ("W36a", ("HC-SR04", "VCC"), ("Slip ring", "way 1"), ("Breadboard", "+5V rail"), "red", False),
         ("W37a", ("HC-SR04", "TRIG"), ("Slip ring", "way 2"), (Pi, pin(16, 23)), "green", False),
         ("W38a", ("HC-SR04", "ECHO  (5 V level)"), ("Slip ring", "way 3"),
          ("Divider", "1 kOhm resistor, input end"), "white", False),
         ("W39a", ("HC-SR04", "GND"), ("Slip ring", "way 4"), ("Breadboard", "GND rail"), "black", False),
         ("W40a", ("Divider", "1 kOhm output + 2 kOhm top"), None, (Pi, pin(18, 24)), "purple", False),
         ("W41a", ("Divider", "2 kOhm bottom"), None, ("Breadboard", "GND rail"), "black", False),
     ]),
    ("9  LD19 LIDAR  --  straight to the Pi's UART, not the bundled USB adapter",
     "230400 baud, 8N1, on /dev/serial0. The LD19's TX is 3.3 V logic, so it connects directly. The LD19 has "
     "no RX wire: its four wires are TX, PWM, GND and 5 V. PWM goes to GND, which keeps the LD19's own speed "
     "control (about 10 turns a second). Cable colours differ between kits: match the pin names printed on the LD19 plug.",
     [
         ("W42a", ("LD19", "VCC"), None, ("Breadboard", "+5V rail"), "red", False),
         ("W43a", ("LD19", "GND"), None, ("Breadboard", "GND rail"), "black", False),
         ("W44a", ("LD19", "TX"), None, (Pi, pin(10, 15) + "  RX"), "yellow", False),
         ("W45a", ("LD19", "PWM"), None, ("Breadboard", "GND rail"), "black", False),
     ]),
]


def renumber(sections):
    """Gives every wire a number in order, W1, W2 and so on. (The table above uses placeholder numbers.)"""
    n = 0
    out = []
    for title, note, rows in sections:
        new = []
        for r in rows:
            n += 1
            new.append((f"W{n}",) + tuple(r[1:]))
        out.append((title, note, new))
    return out, n


def _box(ax, x, y, w, title, sub, *, emphasis=False):
    ax.add_patch(mpatches.FancyBboxPatch(
        (x, y), w, BOX_H, boxstyle="round,pad=0.0,rounding_size=0.18",
        facecolor="#fff7e6" if emphasis else BOX_FC, edgecolor=EDGE, linewidth=1.3, zorder=3))
    ax.text(x + 0.7, y + BOX_H * 0.70, title, ha="left", va="center", fontsize=8.2,
            fontweight="bold", color=INK, zorder=4, **MONO)
    ax.text(x + 0.7, y + BOX_H * 0.28, sub, ha="left", va="center", fontsize=7.6,
            color=MUTED, zorder=4, **MONO)


def _wire(ax, x0, x1, y, colour_name):
    hexv = COLOURS[colour_name]
    ls = (0, (5, 3)) if colour_name == "as supplied" else "-"
    ax.plot([x0, x1], [y, y], color=EDGE, lw=6.0, solid_capstyle="butt", zorder=2, linestyle="-")
    ax.plot([x0, x1], [y, y], color=hexv, lw=4.0, solid_capstyle="butt", zorder=2.5, linestyle=ls)


def render(out_path: str) -> None:
    sections, total_wires = renumber(SECTIONS)

    # ---- first pass: work out the total height ------------------------------------
    legend_h = 6.2
    height = 4.4 + legend_h
    wrapped = []
    for title, note, rows in sections:
        lines = textwrap.wrap(note, 150)
        wrapped.append(lines)
        height += 1.5 + 0.75 * len(lines) + 0.5 + ROW_H * len(rows) + 1.1
    height += 1.0

    fig = plt.figure(figsize=(FIG_W, height * UNIT_IN))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 100)
    ax.set_ylim(0, height)
    ax.axis("off")

    y = height - 1.0
    ax.text(0.8, y, "LiDAR / Sonar Robot  --  wire-by-wire wiring", fontsize=15, fontweight="bold",
            ha="left", va="center", color=INK, **MONO)
    y -= 1.2
    ax.text(0.8, y, f"{total_wires} wires.  Each row: where the wire starts, its colour, where it ends.  "
            "Pi pins are header positions, with the BCM (GPIO) number in brackets.",
            fontsize=8.2, ha="left", va="center", color=MUTED, **MONO)
    y -= 0.9
    for ln in textwrap.wrap("Build in numbered order and bench-test each block first (docs/build-guide.md). "
                            "Both sensor builds share the chassis wiring; the LD19 and the HC-SR04 turret "
                            "are swapped, never fitted together.", 150):
        ax.text(0.8, y, ln, fontsize=8.2, ha="left", va="center", color=MUTED, **MONO)
        y -= 0.9
    y -= 0.6

    # ---- the colour key ---------------------------------------------------
    ax.text(0.8, y, "COLOUR KEY", fontsize=8.6, fontweight="bold", ha="left", va="center",
            color=INK, **MONO)
    key = [("red", "+5 V / battery +"), ("black", "ground"), ("orange", "+3.3 V"),
           ("blue", "I2C SDA"), ("yellow", "I2C SCL"),
           ("green", "signal"), ("purple", "signal"), ("grey", "signal"),
           ("white", "signal"), ("brown", "signal")]
    kx, ky = 0.8, y - 1.1
    for i, (c, label) in enumerate(key):
        cx = kx + (i % 5) * 19.6
        cy = ky - (i // 5) * 1.2
        ax.add_patch(mpatches.FancyBboxPatch((cx, cy - 0.3), 3.0, 0.6, boxstyle="round,pad=0,rounding_size=0.2",
                     facecolor=COLOURS[c], edgecolor=EDGE, linewidth=1.0, zorder=3))
        ax.text(cx + 3.6, cy, f"{c}: {label}", fontsize=7.8, ha="left", va="center", color=INK, **MONO)
    ky -= 2.4
    ax.text(0.8, ky, "Signal wires repeat colours, as a real jumper set does. A wire is identified by its "
            "number and its pin.   Dashed grey = the lead the part ships with.   Orange box = a "
            "5 V line.", fontsize=7.8, ha="left", va="center", color=MUTED, **MONO)
    y = ky - 1.4

    # ---- sections -----------------------------------------------------
    for (title, note, rows), lines in zip(sections, wrapped):
        ax.add_patch(mpatches.Rectangle((0.4, y - 1.2), 99.2, 1.2, facecolor="#2b2b2b", edgecolor="none", zorder=1))
        ax.text(1.2, y - 0.6, title, fontsize=9.6, fontweight="bold", ha="left", va="center",
                color="white", zorder=2, **MONO)
        y -= 1.5
        for ln in lines:
            ax.text(0.8, y - 0.35, ln, fontsize=7.7, ha="left", va="center", color=MUTED,
                    style="italic", **MONO)
            y -= 0.75
        y -= 0.5
        for wid, src, mid, dst, colour, own in rows:
            yc = y - ROW_H / 2
            yb = yc - BOX_H / 2
            ax.text(X_ID, yc, wid, fontsize=9.2, fontweight="bold", ha="left", va="center", color=INK, **MONO)
            five_v = "5 V level" in src[1]
            _box(ax, X_SRC, yb, W_SRC, *src, emphasis=five_v)
            if mid is None:
                _wire(ax, X_SRC + W_SRC, X_DST, yc, colour)
                xm = (X_SRC + W_SRC + X_DST) / 2
            else:
                _wire(ax, X_SRC + W_SRC, X_MID, yc, colour)
                _box(ax, X_MID, yb, W_MID, *mid)
                _wire(ax, X_MID + W_MID, X_DST, yc, colour)
                xm = (X_SRC + W_SRC + X_MID) / 2
            label = colour + ("  (own lead)" if own and colour not in ("as supplied", "usb") else "")
            if colour == "usb":
                label = "USB-C cable (supplied)"
            ax.text(xm, yc + 0.5, label, fontsize=7.4, ha="center", va="bottom", color=INK, **MONO)
            _box(ax, X_DST, yb, W_DST, *dst, emphasis=five_v)
            y -= ROW_H
        y -= 1.1

    fig.savefig(out_path, dpi=120, facecolor="white")
    print(f"Saved {out_path}  ({total_wires} wires)")


def render_schematic(out_path: str) -> None:
    """Draw a readable system wiring schematic before the pin-by-pin sheet."""
    fig, ax = plt.subplots(figsize=(16, 10), facecolor="white")
    ax.set_xlim(0, 16)
    ax.set_ylim(0, 10)
    ax.axis("off")

    boxes = {
        "motor_battery": (0.5, 8.3, 2.4, 0.75, "2 x 18650 pack\n7.4 V motor supply"),
        "usb": (0.5, 6.45, 2.4, 0.75, "USB power bank\nPi supply only"),
        "kill": (3.35, 8.3, 1.5, 0.75, "kill\nswitch"),
        "pi": (6.0, 5.9, 3.0, 2.1, "Raspberry Pi 4\nGPIO / I2C / UART"),
        "breadboard": (6.0, 2.5, 3.0, 1.25, "breadboard rails\n+5 V  |  +3.3 V  |  GND"),
        "driver": (6.0, 8.25, 3.0, 0.8, "L298N motor driver"),
        "left_motor": (11.4, 8.9, 2.65, 0.55, "left drive motor"),
        "right_motor": (11.4, 8.05, 2.65, 0.55, "right drive motor"),
        "encoders": (11.4, 6.55, 2.65, 0.85, "wheel encoders\n3.3 V logic"),
        "i2c": (11.4, 5.0, 2.65, 0.95, "MPU-6050 + AS5600\nshared I2C bus"),
        "servo": (11.4, 3.75, 2.65, 0.55, "FS90R turret servo"),
        "sonar": (11.4, 1.45, 2.65, 1.35, "HC-SR04 + slip ring\nTRIG: GPIO 23\nECHO divider: GPIO 24"),
        "lidar": (11.4, 0.35, 2.65, 0.55, "LD19 LiDAR\nUART RX: GPIO 15"),
    }

    def box(key: str, *, hot: bool = False) -> None:
        x, y, width, height, label = boxes[key]
        patch = mpatches.FancyBboxPatch(
            (x, y), width, height, boxstyle="round,pad=0.08,rounding_size=0.12",
            facecolor="#fff1dc" if hot else "#f5f4ee", edgecolor="#30302d", linewidth=1.5,
        )
        ax.add_patch(patch)
        ax.text(x + width / 2, y + height / 2, label, ha="center", va="center", fontsize=9,
                color=INK, fontweight="bold" if key in ("pi", "driver") else "normal", **MONO)

    def wire(points, colour: str, label: str, *, style: str = "-") -> None:
        xs, ys = zip(*points)
        ax.plot(xs, ys, color=COLOURS[colour], linewidth=3.2, solid_capstyle="round", linestyle=style, zorder=0)
        mx, my = points[len(points) // 2]
        ax.text(mx, my + 0.13, label, ha="center", va="bottom", fontsize=7.2, color=COLOURS[colour], **MONO)

    for key in boxes:
        box(key, hot=key in ("motor_battery", "driver"))

    wire([(2.9, 8.68), (3.35, 8.68)], "red", "+ motor")
    wire([(4.85, 8.68), (6.0, 8.68)], "red", "VMS")
    wire([(2.9, 8.42), (5.35, 8.42), (5.35, 3.1), (6.0, 3.1)], "black", "shared ground")
    wire([(2.9, 6.83), (5.15, 6.83), (5.15, 6.95), (6.0, 6.95)], "usb", "USB-C")
    wire([(7.5, 5.9), (7.5, 3.75)], "red", "+5 V / +3.3 V / GND")
    wire([(7.5, 8.0), (7.5, 8.25)], "grey", "PWM + direction")
    wire([(9.0, 8.75), (11.4, 9.17)], "as supplied", "OUT1 / OUT2", style=(0, (5, 3)))
    wire([(9.0, 8.55), (11.4, 8.32)], "as supplied", "OUT3 / OUT4", style=(0, (5, 3)))
    wire([(9.0, 6.9), (11.4, 6.98)], "green", "GPIO 16, 20, 21, 26")
    wire([(9.0, 6.4), (11.4, 5.48)], "blue", "SDA GPIO 2")
    wire([(9.0, 6.2), (11.4, 5.23)], "yellow", "SCL GPIO 3")
    wire([(9.0, 3.15), (10.3, 3.15), (10.3, 4.02), (11.4, 4.02)], "orange", "5 V / GND")
    wire([(9.0, 6.1), (10.7, 6.1), (10.7, 4.02), (11.4, 4.02)], "orange", "GPIO 25")
    wire([(9.0, 3.0), (10.3, 3.0), (10.3, 2.15), (11.4, 2.15)], "red", "5 V / GND")
    wire([(9.0, 6.55), (10.65, 6.55), (10.65, 2.38), (11.4, 2.38)], "green", "TRIG GPIO 23")
    wire([(9.0, 6.35), (10.92, 6.35), (10.92, 1.75), (11.4, 1.75)], "purple", "ECHO GPIO 24 via divider")
    wire([(9.0, 2.75), (10.3, 2.75), (10.3, 0.62), (11.4, 0.62)], "red", "5 V / GND")
    wire([(9.0, 6.75), (10.95, 6.75), (10.95, 0.78), (11.4, 0.78)], "yellow", "UART RX GPIO 15")

    ax.text(0.5, 9.75, "COASTER WIRING SCHEMATIC", fontsize=18, fontweight="bold", color=INK, **MONO)
    ax.text(0.5, 9.38, "Power paths, buses and GPIO connections. Follow the numbered sheet below for each physical jumper.",
            fontsize=9.5, color=MUTED, **MONO)
    ax.text(0.5, 0.02, "Red: +5 V / battery +     Orange: +3.3 V or servo signal     Black: ground     Blue/yellow: I2C     Dashed: supplied lead",
            fontsize=8, color=MUTED, **MONO)
    fig.savefig(out_path, dpi=180, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"Saved {out_path}  (system schematic)")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/figures/wiring_diagram.png")
    ap.add_argument("--schematic-out", default="docs/figures/wiring_schematic.png")
    args = ap.parse_args()
    render(args.out)
    render_schematic(args.schematic_out)


if __name__ == "__main__":
    main()
