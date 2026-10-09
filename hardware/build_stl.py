"""
build_stl.py -- makes every printed part from the design file hardware/cad/sensorbot.scad.

    python hardware/build_stl.py                 # with the plate top at 45.0 mm (the usual value)
    python hardware/build_stl.py --plate-top 47.5

It writes:
  hardware/stl/<part>.stl              each printed part, turned the way it prints (its bottom face at z = 0)
  hardware/build/assembled/<part>.stl  each part in its assembled position, in the robot's frame
  hardware/build/cad_values.json       the reference points and kit sizes from the 3D design

hardware/verify_fit.py checks the last two, so run this one first. The plate height
(--plate-top is the height from the floor to the top of the kit's clear plate, from 40 to 52 mm)
changes only the turret shim and the parts stacked on the deck. So measure it before you print.

It needs OpenSCAD 2025 or later (the "manifold" engine). Put it on the PATH, or set OPENSCAD to
its full path.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HW = Path(__file__).resolve().parent
SCAD = HW / "cad" / "sensorbot.scad"
STL = HW / "stl"
BUILD = HW / "build"

PRINT_PARTS = [
    # the chassis, shared by both sensor modules
    "deck", "turret_shim", "turret_rail", "harness_plug", "battery_cage", "ballast_tray", "ballast_lid",
    # ultrasonic module
    "us_base", "us_gantry", "us_rotor", "us_head_carrier", "us_counterweight", "us_pinion",
    # LiDAR module
    "lidar_base", "lidar_ballast_lid",
    # print this first: a fit test for the sliding joint, the nut pocket, the small screw holes and the press fit
    "tol_coupon",
    # props for the course
    "cone", "wall_corner",
]
COMMON = ["deck", "battery_cage", "ballast_tray", "ballast_lid", "harness_plug",
          "turret_shim", "turret_rail"]
US_STATIC = ["us_base", "us_gantry"]
US_ROTOR = ["us_rotor", "us_head_carrier", "us_counterweight"]   # the turning parts, around the spin axis, with rot_a = 0
LIDAR = ["lidar_base", "lidar_ballast_lid"]
ASSEMBLED = COMMON + US_STATIC + US_ROTOR + ["us_pinion"] + LIDAR

VALUES = ["plate_top", "plate_t", "plate_x0", "plate_x1", "plate_hw_front", "plate_hw_mid",
          "track", "wheel_d", "wheel_w", "caster_x", "caster_r", "motor_x0", "motor_x1",
          "motor_in_y", "deck_top", "Z_PLANE", "AXIS_X", "ORBIT_R", "Z_HEAD0", "SV_X",
          "Z_ROTOR", "Z_PINION", "Z_MS", "HC_PF", "us_can_h", "us_can_cc", "us_can_d",
          "ld_optic_h", "BK_X0", "BK_X1", "BK_HY", "BK_RIB_H", "BANK_Z", "BATT_Z", "Z_CAGE", "CG_CX", "CG_IX", "CG_IY", "PB"]


def openscad() -> str:
    exe = os.environ.get("OPENSCAD") or shutil.which("openscad")
    for guess in (r"C:\Program Files\OpenSCAD\openscad.exe",
                  r"C:\Program Files\OpenSCAD (Nightly)\openscad.exe",
                  "/Applications/OpenSCAD.app/Contents/MacOS/OpenSCAD"):
        if not exe and Path(guess).exists():
            exe = guess
    if not exe:
        sys.exit("OpenSCAD not found: install it, or set OPENSCAD to the executable.")
    return exe


def wrapper() -> Path:
    """Makes a small .scad file that includes the design file and adds one target for each assembled
    part. It also adds a target that prints the values that verify_fit reads."""
    lines = [f'include <{SCAD.as_posix()}>']
    for p in COMMON + US_STATIC + LIDAR:
        lines.append(f'if (part=="A_{p}") {p}();')
    for p in US_ROTOR:
        lines.append(f'if (part=="A_{p}") translate([AXIS_X,0,0]) {p}();')
    lines.append('if (part=="A_us_pinion") translate([SV_X,0,0]) rotate([0,0,180/Z_PINION]) '
                 'translate([-SV_X,0,0]) us_pinion();')
    lines.append('if (part=="A_values") { echo(str("VALUES ", '
                 + ', ";", '.join(f'"{v}=", {v}' for v in VALUES) + ')); cube(1); }')
    w = BUILD / "assembled_parts.scad"
    w.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return w


def render(exe: str, src: Path, part: str, out: Path, plate_top: float) -> tuple[str, bool, str]:
    """Returns (the part, whether it worked, and OpenSCAD's log or the lines that explain the failure)."""
    r = subprocess.run([exe, "--backend=manifold", "-D", f'part="{part}"',
                        "-D", f"plate_top={plate_top}", "-o", str(out), str(src)],
                       capture_output=True, text=True)
    log = r.stdout + r.stderr
    bad = [ln for ln in log.splitlines()
           if re.search(r"\b(ERROR|WARNING)\b", ln) or "Assertion" in ln]
    if r.returncode or bad:
        return part, False, "\n    ".join(bad[:4]) or f"exit code {r.returncode}"
    return part, True, log


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plate-top", type=float, default=49.0,
                    help="the height from the floor to the top of the clear plate, in mm (40 to 52; the usual value is 49.0)")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    args = ap.parse_args()

    exe = openscad()
    STL.mkdir(exist_ok=True)
    (BUILD / "assembled").mkdir(parents=True, exist_ok=True)
    w = wrapper()
    jobs = [(SCAD, p, STL / f"{p}.stl") for p in PRINT_PARTS]
    jobs += [(w, f"A_{p}", BUILD / "assembled" / f"{p}.stl") for p in ASSEMBLED]
    jobs.append((w, "A_values", BUILD / "values.stl"))

    failed, values = [], {}
    with ThreadPoolExecutor(args.jobs) as ex:
        for part, ok, log in ex.map(lambda j: render(exe, j[0], j[1], j[2], args.plate_top), jobs):
            if not ok:
                failed.append((part, log))
                print(f"  !! {part}: {log}")
                continue
            if part == "A_values":
                m = re.search(r'VALUES ([^"]*)"', log)
                for kv in m.group(1).split(";"):
                    k, v = kv.split("=")
                    values[k.strip()] = float(v)
            else:
                print(f"  {part}")
    if failed:
        sys.exit(f"{len(failed)} target(s) failed")
    (BUILD / "values.stl").unlink(missing_ok=True)
    (BUILD / "cad_values.json").write_text(json.dumps(values, indent=2) + "\n", encoding="utf-8")
    write_glb()
    print(f"\n{len(PRINT_PARTS)} parts -> {STL}\nassembled parts and CAD values -> {BUILD}\n"
          f"assembly -> {GLB}")


GLB = HW / "robot_assembled.glb"
_COLOURS = {"chassis": (205, 205, 200, 255), "ultrasonic": (232, 140, 40, 255),
            "lidar": (60, 140, 220, 255)}


def write_glb() -> None:
    """Puts every printed part in its assembled position, exactly as OpenSCAD made it (with no
    simplifying), in one GLB file. The names inside it are the part names, grouped as chassis,
    ultrasonic and lidar. It uses the robot's frame, in metres, with +Z pointing up."""
    import trimesh
    scene = trimesh.Scene()
    groups = [("chassis", COMMON), ("ultrasonic", US_STATIC + US_ROTOR + ["us_pinion"]),
              ("lidar", LIDAR)]
    for group, parts in groups:
        for p in parts:
            m = trimesh.load(BUILD / "assembled" / f"{p}.stl")
            m.merge_vertices()
            m.apply_scale(0.001)
            m.visual = trimesh.visual.ColorVisuals(m, face_colors=_COLOURS[group])
            scene.add_geometry(m, node_name=f"{group}/{p}", geom_name=p)
    GLB.write_bytes(scene.export(file_type="glb"))


if __name__ == "__main__":
    main()
