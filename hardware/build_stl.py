"""
build_stl.py -- makes every printed part from the design file hardware/cad/sensorbot.scad.

    python hardware/build_stl.py

It writes:
  hardware/stl/<part>.stl              each printed part, turned the way it prints (its bottom face at z = 0)
  hardware/build/assembled/<part>.stl  each printed part in its assembled position, in the robot's frame
  hardware/build/kit/<part>.stl        the kit's clear plate and the parts fixed to it, and simple blocks for the
                                       parts you buy (the power bank, the Pi, the sensors...), in the robot's frame
  hardware/build/cad_values.json       the reference points and sizes from the 3D design
  hardware/build/fasteners.json        the list of screws (where each goes, and what it passes through)
  hardware/robot_assembled.glb         the whole robot, both sensor modules, for viewing

hardware/verify_fit.py and hardware/verify_assembly.py check these, so run this first.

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
    # print this first: one piece that tests every fit
    "fit_test",
    # the base, shared by both sensor modules
    "body", "roof", "undertray", "driver_tray",
    # the ultrasonic module
    "us_base", "us_gantry", "us_rotor", "us_head", "us_pinion",
    "us_extender",          # optional: clips into us_head and tilts the HC-SR04 up
    # the LiDAR module
    "lidar_base", "lidar_lid",
    # props for the course
    "cone", "wall_corner",
]
BASE = ["body", "roof", "undertray", "driver_tray"]
US_STATIC = ["us_base", "us_gantry"]
US_ROTOR = ["us_rotor", "us_head"]          # the turning parts, around the spin axis, with rot_a = 0
US_OPTIONAL = ["us_extender"]              # turns with the head, but not in the GLB or the fit checks (verify_us_extender.py checks it)
LIDAR = ["lidar_base", "lidar_lid"]
ASSEMBLED = BASE + US_STATIC + US_ROTOR + ["us_pinion"] + LIDAR

# The kit's parts and the parts you buy, as solids in the robot's frame: name -> OpenSCAD code
KIT = {
    "plate": "plate();",
    "motor_left": "motor(); bracket(); motor_screws();",
    "motor_right": "mirror([0,1,0]) { motor(); bracket(); motor_screws(); }",
    "wheel_left": "wheel();",
    "wheel_right": "mirror([0,1,0]) wheel();",
    "caster": "caster(); caster_posts();",
    "bank": "b_bank();",
    "bank_plug": "b_bank_plug();",
    "battery_holder": "b_batt();",
    "battery_switch": "b_switch();",
    "pi": "b_pi();",
    "l298n": "b_l298();",
    "gy521": "b_imu();",
    "ld19": "b_ld19();",
    "servo": "b_servo();",
    "slip_ring": "b_slipring();",
    "as5600": "b_as5600();",
    "hcsr04": "translate([AXIS_X,0,0]) b_hcsr04();",
    "dock_housings": "b_dock_hsg();",
    "socket_housings": "b_sock_hsg();",
}

VALUES = ["plate_top", "plate_t", "x_front", "x_rear", "half_w", "track", "wheel_d", "wheel_w",
          "caster_x", "caster_r", "motor_x0", "motor_x1", "motor_in_y", "motor_z0", "PT", "PB",
          "Z_PLANE", "AXIS_X", "ORBIT_R", "Z_HEAD0", "HC_PF", "us_can_h", "us_can_cc", "us_can_d",
          "SONAR_SWEPT_R", "SV_X", "Z_ROTOR", "Z_PINION", "ld_optic_h", "MOD_Z0", "MOD_Z1",
          "ROOF_Z1", "FLOOR_TOP", "BANK_X0", "BANK_X1", "BANK_HY", "BANK_Z0", "BANK_Z1",
          "CG_Z0", "L298_Z0", "l298_h", "POST_X0", "POST_X1", "NECK_W", "NECK_Z0", "NECK_Z1",
          "CW_X0", "CW_X1", "CW_HW", "BAL_M3", "BAL_M25", "NUT_G", "NUT25_G", "BAL_COLS",
          "BAL_ROWS", "BAL_N", "PIN_TOP", "SK_HSG0", "dp_pin", "BODY_X0", "BODY_IN", "REAR_X1",
          "EXT_TILT", "EXT_ZF", "EXT_XF", "EXT_SWEPT_R", "EXT_BEAM_Z", "NECK_X1"]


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
    part, each kit part and each bought part. It also adds a target that prints the values that verify_fit reads."""
    lines = [f'include <{SCAD.as_posix()}>']
    for p in BASE + US_STATIC + LIDAR:
        lines.append(f'if (part=="A_{p}") {p}();')
    for p in US_ROTOR + US_OPTIONAL:
        lines.append(f'if (part=="A_{p}") translate([AXIS_X,0,0]) {p}();')
    lines.append('if (part=="A_us_pinion") translate([SV_X,0,0]) rotate([0,0,PIN_PHASE]) '
                 'translate([-SV_X,0,0]) us_pinion();')
    for k, code in KIT.items():
        lines.append(f'if (part=="K_{k}") {{ {code} }}')
    lines.append('if (part=="A_fasteners") { echo(str("FASTENERS_JSON", FASTENERS)); cube(1); }')
    lines.append('if (part=="A_values") { echo(str("VALUES ", '
                 + ', ";", '.join(f'"{v}=", {v}' for v in VALUES) + ')); cube(1); }')
    w = BUILD / "assembled_parts.scad"
    w.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return w


def render(exe: str, src: Path, part: str, out: Path) -> tuple[str, bool, str]:
    """Returns (the part, whether it worked, and OpenSCAD's log or the lines that explain the failure)."""
    r = subprocess.run([exe, "--backend=manifold", "-D", f'part="{part}"', "-o", str(out), str(src)],
                       capture_output=True, text=True)
    log = r.stdout + r.stderr
    bad = [ln for ln in log.splitlines()
           if re.search(r"\b(ERROR|WARNING)\b", ln) or "Assertion" in ln]
    if r.returncode or bad:
        return part, False, "\n    ".join(bad[:4]) or f"exit code {r.returncode}"
    return part, True, log


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    args = ap.parse_args()

    exe = openscad()
    STL.mkdir(exist_ok=True)
    for d in ("assembled", "kit"):
        (BUILD / d).mkdir(parents=True, exist_ok=True)
    w = wrapper()
    jobs = [(SCAD, p, STL / f"{p}.stl") for p in PRINT_PARTS]
    jobs += [(w, f"A_{p}", BUILD / "assembled" / f"{p}.stl") for p in ASSEMBLED + US_OPTIONAL]
    jobs += [(w, f"K_{k}", BUILD / "kit" / f"{k}.stl") for k in KIT]
    jobs.append((w, "A_values", BUILD / "values.stl"))
    jobs.append((w, "A_fasteners", BUILD / "fasteners_probe.stl"))

    failed, values = [], {}
    with ThreadPoolExecutor(args.jobs) as ex:
        for part, ok, log in ex.map(lambda j: render(exe, j[0], j[1], j[2]), jobs):
            if not ok:
                failed.append((part, log))
                print(f"  !! {part}: {log}")
                continue
            if part == "A_fasteners":
                m = re.search(r'FASTENERS_JSON(.*)"\s*$', log, re.M)
                (BUILD / "fasteners.json").write_text(m.group(1).replace('\\"', '"') + "\n", encoding="utf-8")
            elif part == "A_values":
                m = re.search(r'VALUES ([^"]*)"', log)
                for kv in m.group(1).split(";"):
                    k, v = kv.split("=")
                    values[k.strip()] = float(v)
            else:
                print(f"  {part}")
    if failed:
        sys.exit(f"{len(failed)} target(s) failed")
    (BUILD / "values.stl").unlink(missing_ok=True)
    (BUILD / "fasteners_probe.stl").unlink(missing_ok=True)
    (BUILD / "cad_values.json").write_text(json.dumps(values, indent=2) + "\n", encoding="utf-8")
    write_glb()
    print(f"\n{len(PRINT_PARTS)} parts -> {STL}\nassembled parts, kit parts and CAD values -> {BUILD}\n"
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
    groups = [("chassis", BASE), ("ultrasonic", US_STATIC + US_ROTOR + ["us_pinion"]),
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
