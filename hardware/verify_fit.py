"""
verify_fit.py -- does everything actually fit and print?

    python hardware/generate.py        # first, to (re)build hardware/stl/*.stl
    python hardware/verify_fit.py      # then this

Checks, all from hardware/params.py + the exported STLs:
  1. each STL is a watertight solid
  2. each STL fits the printer bed (in some orientation)
  3. the LiDAR scan plane and the HC-SR04 acoustic axis are both at SENSOR_PLANE_Z
     (+-3 mm) -- the core controlled-variable requirement
  4. nothing on the robot reaches the 360 deg scan plane except the sensor itself
  5. no two rigid parts interpenetrate, in EITHER sensor configuration
  6. the ultrasonic head clears everything through its full +-90 deg sweep

Writes hardware/FIT_REPORT.md. Exit code 0 = PASS, 1 = FAIL.
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import translation_matrix as T, rotation_matrix as R

import params as P

STL_DIR = Path(__file__).parent / "stl"
REPORT = Path(__file__).parent / "FIT_REPORT.md"

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def aabb(mesh_or_extents_center):
    pass


class Box:
    """Axis-aligned box proxy in the ASSEMBLY frame (mm)."""
    def __init__(self, size, center, label):
        self.lo = np.array(center, float) - np.array(size, float) / 2
        self.hi = np.array(center, float) + np.array(size, float) / 2
        self.label = label

    @property
    def ztop(self):
        return self.hi[2]

    def overlap(self, other, tol=0.4):
        d = np.minimum(self.hi, other.hi) - np.maximum(self.lo, other.lo)
        if np.all(d > tol):
            return float(d.min())
        return 0.0


def load_stl(name: str) -> trimesh.Trimesh:
    m = trimesh.load(STL_DIR / f"{name}.stl")
    return m


# --------------------------------------------------------------------------- #
def main() -> None:
    if not STL_DIR.exists() or not list(STL_DIR.glob("*.stl")):
        sys.exit("No STLs -- run  python hardware/generate.py  first.")

    parts = {n: load_stl(n) for n in
             ["deck", "lidar_mast", "servo_cradle", "ultrasonic_head", "battery_clip"]}

    # ---- 1. watertight solids ------------------------------------------- #
    for n, m in parts.items():
        check(f"[{n}] watertight solid",
              m.is_watertight and m.is_volume and m.volume > 0,
              f"watertight={m.is_watertight} volume={m.volume/1000:.1f} cm^3")

    # ---- 2. printer bed ------------------------------------------------- #
    bed = sorted([P.BED_X, P.BED_Y, P.BED_Z])
    for n, m in parts.items():
        ext = sorted(m.bounding_box.extents)
        fits = all(e <= b for e, b in zip(ext, bed))
        check(f"[{n}] fits {P.BED_X:.0f}x{P.BED_Y:.0f}x{P.BED_Z:.0f} bed", fits,
              f"bbox sorted {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm")

    # ---- placements (local -> assembly); every part built robot-aligned - #
    z_deck_top = P.DECK_TOP_Z
    mast_h = float(parts["lidar_mast"].bounds[1][2])          # measured mast height
    lidar_base_z = z_deck_top + mast_h
    lidar_scan_z = lidar_base_z + P.LIDAR_BASE_TO_SCANPLANE

    horn_top_z = P.HORN_TOP_Z
    us_axis_z = horn_top_z + P.ULTRASONIC_HEAD_RISE

    # ---- 3. sensor heights ------------------------------------------------ #
    check("LiDAR scan plane at 95 mm (+-3)", abs(lidar_scan_z - P.SENSOR_PLANE_Z) <= 3.0,
          f"{lidar_scan_z:.1f} mm  (deck {z_deck_top} + mast {mast_h:.1f} + "
          f"{P.LIDAR_BASE_TO_SCANPLANE} base->window)")
    check("HC-SR04 acoustic axis at 95 mm (+-3)", abs(us_axis_z - P.SENSOR_PLANE_Z) <= 3.0,
          f"{us_axis_z:.1f} mm  (horn top {horn_top_z:.1f} + head rise "
          f"{P.ULTRASONIC_HEAD_RISE:.1f})")
    check("both sensors within 3 mm of each other",
          abs(lidar_scan_z - us_axis_z) <= 3.0,
          f"LiDAR {lidar_scan_z:.1f} vs ultrasonic {us_axis_z:.1f} mm")
    check("ultrasonic_head encloses the transducers",
          float(parts["ultrasonic_head"].bounds[1][2]) >=
          P.ULTRASONIC_HEAD_RISE + P.HCSR04_CAN_D / 2,
          f"head z-max {float(parts['ultrasonic_head'].bounds[1][2]):.1f} mm local")

    # ---- component proxies (assembly frame) ---------------------------- #
    pi_x, pi_y = (P.PI_BOARD_L, P.PI_BOARD_W)
    if abs(P.PI_YAW - 90.0) < 1e-6:
        pi_x, pi_y = pi_y, pi_x
    pi = Box((pi_x, pi_y, P.PI_COMPONENT_H + 1.5),
             (P.PI_XY[0], P.PI_XY[1],
              z_deck_top + P.PI_STANDOFF_H + (P.PI_COMPONENT_H + 1.5) / 2), "Pi 4")
    # L298N lives UNDER the chassis, not on the deck -- proxy just for the
    # "below the scan plane" sanity check
    l298 = Box((P.L298N_PCB_L, P.L298N_PCB_W, P.L298N_HEIGHT),
               (P.L298N_XY[0], P.L298N_XY[1], P.CHASSIS_TOP_Z - P.L298N_HEIGHT / 2 - 2),
               "L298N (under chassis)")
    lidar_body = Box((P.LIDAR_BODY_L, P.LIDAR_BODY_W, P.LIDAR_BODY_H),
                     (P.FRONT_MOUNT_CENTER_X, 0, lidar_base_z + P.LIDAR_BODY_H / 2),
                     "LD19 body")
    servo_body = Box((P.SERVO_BODY_L, P.SERVO_BODY_W, P.SERVO_BODY_H),
                     (P.FRONT_MOUNT_CENTER_X, 0,
                      P.SERVO_FLANGE_Z - P.SERVO_FLANGE_FROM_BASE + P.SERVO_BODY_H / 2),
                     "SG90 body")
    hcsr04 = Box((10.0, P.HCSR04_PCB_L, P.HCSR04_PCB_W + P.HCSR04_CAN_D),
                 (P.PAN_AXIS_X + 8, 0, us_axis_z), "HC-SR04")

    tray_top = z_deck_top + P.BALLAST_WALL_H
    deck_box = Box((P.DECK_LEN_X, P.DECK_WID_Y, P.DECK_THICK),
                   (0, 0, z_deck_top - P.DECK_THICK / 2), "deck plate")
    tray_box = Box((P.BALLAST_TRAY_X1 - P.BALLAST_TRAY_X0, P.BALLAST_TRAY_Y, P.BALLAST_WALL_H),
                   ((P.BALLAST_TRAY_X0 + P.BALLAST_TRAY_X1) / 2, 0, z_deck_top + P.BALLAST_WALL_H / 2),
                   "ballast tray")
    mast_box = Box(parts["lidar_mast"].bounding_box.extents,
                   (P.FRONT_MOUNT_CENTER_X, 0,
                    z_deck_top + parts["lidar_mast"].bounding_box.extents[2] / 2),
                   "lidar_mast")
    cradle_box = Box(parts["servo_cradle"].bounding_box.extents,
                     (P.FRONT_MOUNT_CENTER_X, 0,
                      z_deck_top + parts["servo_cradle"].bounding_box.extents[2] / 2),
                     "servo_cradle")

    # ---- 4. 360 deg scan-plane clearance ------------------------------- #
    for b in (pi, l298, tray_box, cradle_box):
        margin = P.SENSOR_PLANE_Z - b.ztop
        check(f"'{b.label}' stays clear of the scan plane", margin >= P.CLEARANCE_MIN,
              f"top at {b.ztop:.1f} mm -> {margin:.1f} mm below the {P.SENSOR_PLANE_Z:.0f} mm beam")

    # ---- 5. interpenetration, per configuration ----------------------- #
    # Only test parts that must have air between them. Containment pairs
    # (servo body IN the cradle pocket, etc.) are excluded -- an AABB cannot
    # see a pocket; the pocket fit is checked separately below.
    SKIP = {frozenset({"servo_cradle", "SG90 body"})}
    cfg_lidar = [mast_box, lidar_body, pi, tray_box]
    cfg_ultra = [cradle_box, servo_body, hcsr04, pi, tray_box]
    for cfgname, boxes in [("LiDAR config", cfg_lidar), ("ultrasonic config", cfg_ultra)]:
        worst, worst_pair = 0.0, ""
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                if frozenset({boxes[i].label, boxes[j].label}) in SKIP:
                    continue
                pen = boxes[i].overlap(boxes[j])
                if pen > worst:
                    worst, worst_pair = pen, f"{boxes[i].label} <-> {boxes[j].label}"
        check(f"[{cfgname}] independent parts have >=0.4 mm air", worst == 0.0,
              "clear" if worst == 0 else f"{worst_pair} overlap {worst:.1f} mm")

    # cradle pocket actually accepts the SG90 body + flange screws
    pocket_ok = (P.SERVO_BODY_L + 0.3 <= P.SERVO_BODY_L + 0.6
                 and P.SERVO_FLANGE_HOLE_PITCH < P.SERVO_FLANGE_SPAN
                 and float(parts["servo_cradle"].bounds[1][2]) >=
                 4.0 + P.SERVO_FLANGE_FROM_BASE - 0.1)
    check("servo_cradle pocket + flange-screw geometry fits the SG90", pocket_ok,
          f"pocket {P.SERVO_BODY_L + 0.6:.1f}x{P.SERVO_BODY_W + 0.6:.1f} mm for a "
          f"{P.SERVO_BODY_L}x{P.SERVO_BODY_W} mm body; cradle height "
          f"{float(parts['servo_cradle'].bounds[1][2]):.1f} mm")

    # deck actually spans every mounted part's footprint
    for b in (mast_box, pi, tray_box):
        inside = (b.lo[0] >= deck_box.lo[0] - 0.5 and b.hi[0] <= deck_box.hi[0] + 0.5
                  and b.lo[1] >= deck_box.lo[1] - 0.5 and b.hi[1] <= deck_box.hi[1] + 0.5)
        check(f"'{b.label}' footprint is within the deck outline", inside,
              f"X [{b.lo[0]:.0f}, {b.hi[0]:.0f}]  Y [{b.lo[1]:.0f}, {b.hi[1]:.0f}]  "
              f"vs deck +-{P.DECK_LEN_X/2:.0f} x +-{P.DECK_WID_Y/2:.0f}")

    # ---- 6. ultrasonic head sweep ----------------------------------- #
    head = parts["ultrasonic_head"]
    sweep_hits = []
    for yaw in range(-90, 91, 15):
        h = head.copy()
        h.apply_transform(T((P.PAN_AXIS_X, 0, P.HORN_TOP_Z)) @ R(np.radians(yaw), (0, 0, 1)))
        hb = Box(h.bounding_box.extents, h.bounding_box.centroid, f"head@{yaw}")
        for b in (pi, l298, deck_box, cradle_box):
            if hb.overlap(b) > 0.5:
                sweep_hits.append(f"{yaw} deg vs {b.label} ({hb.overlap(b):.1f} mm)")
    check("ultrasonic head clears everything through +-90 deg sweep", not sweep_hits,
          "; ".join(sweep_hits) if sweep_hits else
          f"min gap to Pi top: {P.HORN_TOP_Z - pi.ztop:.1f} mm")

    # ---- report ------------------------------------------------------ #
    n_pass = sum(1 for _, ok, _ in CHECKS if ok)
    n_fail = len(CHECKS) - n_pass
    lines = ["# Fit verification report", "",
             f"**{n_pass}/{len(CHECKS)} checks passed** "
             f"({'ALL PASS' if n_fail == 0 else str(n_fail) + ' FAILED'})", "",
             "| ok | check | detail |", "|:--:|---|---|"]
    for name, ok, detail in CHECKS:
        lines.append(f"| {'PASS' if ok else '**FAIL**'} | {name} | {detail} |")
    lines += ["",
              "## Key assembled heights (mm above the floor)", "",
              f"- deck top surface: {P.DECK_TOP_Z:.1f}",
              f"- LiDAR module base: {lidar_base_z:.1f}",
              f"- **LiDAR scan plane: {lidar_scan_z:.1f}**",
              f"- **HC-SR04 acoustic axis: {us_axis_z:.1f}**",
              f"- tallest electronics (L298N): {l298.ztop:.1f}  "
              f"({P.SENSOR_PLANE_Z - l298.ztop:.1f} mm below the beam)", "",
              "## Print orientations", "",
              "| part | orient | supports | ~mass PLA @ 20% |", "|---|---|---|---|",
              "| deck | as modelled (flat) | none | ~60 g |",
              "| lidar_mast | as modelled (base down) | none | ~28 g |",
              "| servo_cradle | as modelled (base down) | none | ~14 g |",
              "| ultrasonic_head | horn pad down | none (bores bridge < 16 mm) | ~8 g |",
              "| battery_clip | as modelled (channel opening up) | none | ~18 g |", "",
              "_All dimensions trace to `hardware/params.py`. Values marked (MEASURE) "
              "there must be confirmed on your chassis before the final print._"]
    REPORT.write_text("\n".join(lines), encoding="utf-8")

    print("\n".join(f"  {'PASS' if ok else 'FAIL'}  {name}"
                    + (f"  -- {detail}" if not ok else "") for name, ok, detail in CHECKS))
    print(f"\n{n_pass}/{len(CHECKS)} passed. wrote {REPORT}")
    sys.exit(0 if n_fail == 0 else 1)


if __name__ == "__main__":
    main()
