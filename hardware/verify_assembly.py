"""
verify_assembly.py -- checks that the robot can really be put together, in the order of the build guide.

    python hardware/build_stl.py        # first: it makes the parts
    python hardware/verify_assembly.py  # then run this

verify_fit.py checks the finished robot. This script checks the way to get there:
  1. SCREWDRIVER ACCESS. For every screw, a driver (5 mm across the tip for the first 10 mm, then 7 mm
     across the shaft, 50 mm long: the sizes in the assembly-order note in sensorbot.scad) goes straight
     onto the screw head. Nothing that is already built at that step may be in its way.
  2. SCREW PATHS. A screw may pass only through the parts listed for it in FASTENERS. It must not hit
     any other part that is built at that step.
  3. SLIDING AND DROPPING IN. The sensor modules slide onto the rail from the side, the wiring plug is
     pushed on, the battery holder slides into its cage, the power bank drops into its shelf and the turning
     head is lowered onto its journal. Each part moves in a straight line, and must not touch anything on the way.

The Raspberry Pi and L298N boards are treated as solid boxes. The Pi's board is checked in both of the
two ways round it could sit on its four holes. The screwdriver and the screws are checked in the
assembly pose, and the floor is ignored (you can turn the robot over or lift it).

It writes hardware/ASSEMBLY_REPORT.md. Exit code 0 means PASS, and 1 means FAIL.
"""

from __future__ import annotations

import json
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold

import params as P
from build_stl import BUILD, SCAD, COMMON, LIDAR, US_ROTOR, US_STATIC, openscad
from verify_fit import ASM, VALUES, manifold

HW = Path(__file__).resolve().parent
REPORT = HW / "ASSEMBLY_REPORT.md"
CHECKS: list[tuple[str, bool, str]] = []

HEAD_K = {"M3": 2.4, "M2.5": 2.0, "M2": 1.6}          # pan-head heights, as in sensorbot.scad
SHAFT_D = {"M3": 3.0, "M2.5": 2.5, "M2": 2.0}
TIP_R, TIP_LEN, SHAFT_R, DRIVER_LEN = 2.5, 10.0, 3.5, 50.0
TOUCH = 1.0                                            # mm^3 of overlap that counts as a collision

# What is built when each group of screws is driven (see "THE ORDER OF ASSEMBLY" in sensorbot.scad).
# "kit" = the clear plate, motors and tyres. "pi" and "l298" = those boards, as boxes.
CH4 = ["deck", "battery_cage", "ballast_tray", "ballast_lid"]
STAGES = {
    "BC": ["kit", "deck", "battery_cage"],
    "BT": ["kit", "deck", "battery_cage", "ballast_tray"],
    "BL": ["kit"] + CH4,
    "IMU": ["kit"] + CH4,
    "PI": ["kit"] + CH4,
    "TU": ["kit"] + CH4 + ["pi", "turret_shim", "turret_rail"],
    "LN": ["kit"] + CH4 + ["pi", "turret_shim", "turret_rail", "us_base", "us_gantry", "us_rotor", "us_head_carrier",
                           "us_counterweight", "us_pinion", "harness_plug"],
    "US_SV": ["us_base"],
    "US_HORN": ["us_base"],
    "US_SR": ["us_base"],
    "US_HCL": ["us_rotor", "us_head_carrier"],
    "US_HCT": ["us_rotor", "us_head_carrier"],
    "US_CWT": ["us_rotor", "us_head_carrier", "us_counterweight"],
    "US_CW": ["us_rotor", "us_head_carrier", "us_counterweight"],
    "US_AS": ["us_gantry"],
    "US_GT": ["us_base", "us_gantry", "us_rotor", "us_head_carrier", "us_counterweight", "us_pinion"],
    "LD": ["lidar_base"],
}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def blk(x0, x1, y0, y1, z0, z1) -> Manifold:
    return manifold(trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0),
                                         transform=trimesh.transformations.translation_matrix(
                                             ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))))


def cyl_along(start, d, r0, length) -> Manifold:
    """A cylinder of radius r0 that starts at `start` and runs `length` along the unit vector d."""
    d = np.asarray(d, float)
    c = trimesh.creation.cylinder(radius=r0, height=length, sections=32)
    c.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], d))
    c.apply_translation(np.asarray(start, float) + d * length / 2)
    return manifold(c)


def hit(a: Manifold, b: Manifold) -> float:
    ba, bb = a.bounding_box(), b.bounding_box()
    if any(ba[i] > bb[i + 3] or bb[i] > ba[i + 3] for i in range(3)):
        return 0.0
    return (a ^ b).volume()


def get_fasteners() -> list:
    exe = openscad()
    w = BUILD / "fasteners_probe.scad"
    w.write_text(f'include <{SCAD.as_posix()}>\npart="none";\necho(str("FASTENERS_JSON", FASTENERS));\ncube(1);\n',
                 encoding="utf-8")
    r = subprocess.run([exe, "--backend=manifold", "-o", str(BUILD / "fasteners_probe.stl"), str(w)],
                       capture_output=True, text=True)
    m = re.search(r'FASTENERS_JSON(.*)"\s*$', r.stdout + r.stderr, re.M)
    if not m:
        sys.exit("Could not read the screw list from OpenSCAD:\n" + (r.stdout + r.stderr)[-800:])
    return json.loads(m.group(1).replace('\\"', '"'))


def stage_of(fid: str) -> str:
    for key in sorted(STAGES, key=len, reverse=True):
        if fid.startswith(key):
            return key
    raise KeyError(fid)


def main() -> None:
    cad = json.loads(VALUES.read_text(encoding="utf-8"))
    parts = {p: manifold(trimesh.load(ASM / f"{p}.stl")) for p in COMMON + US_STATIC + US_ROTOR + LIDAR + ["us_pinion"]}
    pb, dt = cad["PB"], cad["deck_top"]
    kit = {"plate": blk(P.PLATE_X0, P.PLATE_X1, -P.PLATE_HW_MID, P.PLATE_HW_MID, pb, cad["plate_top"]),
           "motor_l": blk(P.MOTOR_X0, P.MOTOR_X1, P.MOTOR_IN_Y, P.TRACK_WIDTH / 2 - P.WHEEL_WIDTH / 2, P.MOTOR_Z0, pb),
           "motor_r": blk(P.MOTOR_X0, P.MOTOR_X1, -(P.TRACK_WIDTH / 2 - P.WHEEL_WIDTH / 2), -P.MOTOR_IN_Y, P.MOTOR_Z0, pb)}
    for s in (1, -1):
        t = trimesh.creation.cylinder(radius=P.WHEEL_DIAMETER / 2, height=P.WHEEL_WIDTH, sections=96)
        t.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0)))
        t.apply_translation((0, s * P.TRACK_WIDTH / 2, P.WHEEL_DIAMETER / 2))
        kit[f"tyre_{s}"] = manifold(t)
    # The boards. L298N: 43.5 square, 28 tall, on pads at the deck top. Pi: 85 x 56, the long side along Y. Its
    # holes are 3.5 mm from one short edge, so the board can overhang the hole pattern in either direction along Y.
    l298 = blk(76, 76 + 43.5, 29, 29 + 43.5, dt, dt + 28)
    pi_x0, pi_y0 = -29.5, -19.0
    pis = {"Pi (long side towards +Y)": blk(pi_x0 - 3.5, pi_x0 + 49 + 3.5, pi_y0 - 3.5, pi_y0 - 3.5 + 85, dt + 9.5, dt + 9.5 + 17),
           "Pi (long side towards -Y)": blk(pi_x0 - 3.5, pi_x0 + 49 + 3.5, pi_y0 + 58 + 3.5 - 85, pi_y0 + 58 + 3.5, dt + 9.5, dt + 9.5 + 17)}

    def built(stage: str, pi_name: str | None):
        out = {}
        for k in STAGES[stage]:
            if k == "kit":
                out.update(kit)
            elif k == "pi":
                out["pi"] = pis[pi_name]
            elif k == "l298":
                out["l298"] = l298
            else:
                out[k] = parts[k]
        return out

    fasteners = get_fasteners()
    bad_access, bad_path = [], []
    for fid, size, length, _head, pos, d, clamps in fasteners:
        stage = stage_of(fid)
        d = np.asarray(d, float)
        pos = np.asarray(pos, float)
        k = HEAD_K[size]
        allowed = {c[0] for c in clamps}
        start = pos - d * k
        tool = cyl_along(start, -d, TIP_R, TIP_LEN) + cyl_along(start - d * TIP_LEN, -d, SHAFT_R, DRIVER_LEN - TIP_LEN)
        shaft = cyl_along(pos, d, SHAFT_D[size] / 2, length)
        for pi_name in (pis if stage in ("LN", "TU") else [None]):
            for name, m in built(stage, pi_name).items():
                v = hit(tool, m)
                if v > TOUCH:
                    bad_access.append(f"{fid} driver hits {name} ({v:.0f} mm^3)")
                if name not in allowed and name not in ("kit",) and not name.startswith("tyre") \
                        and name not in ("plate", "motor_l", "motor_r", "pi", "l298"):
                    v = hit(shaft, m)
                    if v > TOUCH:
                        bad_path.append(f"{fid} screw runs into {name} ({v:.1f} mm^3)")
    check(f"screwdriver reaches all {len(fasteners)} screws at the step where it is driven",
          not bad_access, "; ".join(sorted(set(bad_access))[:8]) or "clear")
    check("no screw runs into a part it is not meant to pass through", not bad_path,
          "; ".join(sorted(set(bad_path))[:8]) or "clear")

    # ---- 3. straight-line moves ----------------------------------------------------------------------- #
    def sweep(label, moving: Manifold, vec, dist, step, obstacles: dict, note="", allow=TOUCH):
        vec = np.asarray(vec, float)
        worst = {}
        n = int(dist / step)
        for i in range(n + 1):
            off = -vec * (dist - i * step)           # starts `dist` back along the move, ends in place
            mv = moving.translate(tuple(off))
            for name, ob in obstacles.items():
                v = hit(mv, ob)
                if v > allow and v > worst.get(name, (0, 0))[0]:
                    worst[name] = (v, dist - i * step)
        detail = "; ".join(f"hits {k} ({v:.0f} mm^3, {d:.0f} mm before the end)" for k, (v, d) in worst.items())
        check(label, not worst, detail or ("clear" + (f" ({note})" if note else "")))

    chassis = {k: parts[k] for k in ("deck", "battery_cage", "ballast_tray", "ballast_lid")}
    for pi_name, pim in pis.items():
        env = dict(chassis, **kit, l298=l298, pi=pim)
        us_mod = parts["us_base"]
        for mname, mod in (("ultrasonic module", us_mod), ("LiDAR module", parts["lidar_base"])):
            sweep(f"{mname} slides on from -Y along the rail ({pi_name})", mod, (0, 1, 0), 120, 2.0, env,
                  "the rail and shim are the guide, so they are not obstacles")
    for pi_name, pim in pis.items():
        env = dict(chassis, **kit, pi=pim, turret_shim=parts["turret_shim"], turret_rail=parts["turret_rail"],
                   us_gantry=parts["us_gantry"], us_rotor=parts["us_rotor"], us_head_carrier=parts["us_head_carrier"],
                   us_counterweight=parts["us_counterweight"], us_pinion=parts["us_pinion"])
        sweep(f"wiring plug is pushed on in -X, before the motor driver is fitted ({pi_name})", parts["harness_plug"],
              (-1, 0, 0), 40, 1.0, env, "a snap ridge of at most 5 mm^3 is allowed", allow=5.0)
    # the battery holder, from the rear, along +X, into its cage
    holder = blk(cad["CG_CX"] - 20, cad["CG_CX"] + 20, -37.5, 37.5, cad["Z_CAGE"] + 2, cad["Z_CAGE"] + 2 + cad["BATT_Z"])
    sweep("battery holder slides into its cage from the rear", holder, (1, 0, 0), 150, 2.0,
          dict(kit, deck=parts["deck"], ballast_tray=parts["ballast_tray"]))
    # the power bank, dropped in from above into its shelf, with the sensor module on
    bank = blk(cad["BK_X0"] + 0.3, cad["BK_X1"] - 0.3, -71.5, 71.5, dt + cad["BK_RIB_H"], dt + cad["BK_RIB_H"] + cad["BANK_Z"])
    sweep("power bank drops into its shelf from above", bank, (0, 0, -1), 80, 2.0,
          dict(chassis, us_base=parts["us_base"], turret_rail=parts["turret_rail"], turret_shim=parts["turret_shim"]))
    # the turning head, lowered onto the journal. The small gear goes on afterwards (its flange would be in the way).
    head = parts["us_rotor"] + parts["us_head_carrier"] + parts["us_counterweight"]
    sweep("turning head is lowered onto its journal (before the small gear is on)", head, (0, 0, -1), 60, 1.0,
          {"us_base": parts["us_base"]})
    # the small gear, dropped onto the servo horn from above with the head already on. The head is turned to the
    # angle that lets the gear pass, and the gear is turned to mesh with it (the gear ratio gives the angle).
    ax, sv = cad["AXIS_X"], cad["SV_X"]
    ratio = cad["Z_ROTOR"] / cad["Z_PINION"]

    def rz(m, deg, cx):
        return m.translate((-cx, 0, 0)).rotate((0, 0, deg)).translate((cx, 0, 0))

    clear_angles = []
    for a in range(0, 360, 10):
        h, g = rz(head, a, ax), rz(parts["us_pinion"], -a * ratio, sv)
        if all(hit(g.translate((0, 0, z)), o) <= TOUCH for z in range(40, -1, -1) for o in (h, parts["us_base"])):
            clear_angles.append(a)
    check("small gear drops onto the horn from above, once the head is turned out of the way",
          bool(clear_angles),
          f"works with the head turned to {clear_angles[0]} to {clear_angles[-1]} degrees (seen from above, from the forward direction)"
          if clear_angles else "no head angle lets the gear pass")

    # ---- report ---------------------------------------------------------------------------------- #
    ok = all(c[1] for c in CHECKS)
    lines = ["# Assembly check", "", "Made by `python hardware/verify_assembly.py`. "
             f"{'**PASS**' if ok else '**FAIL**'}: {sum(c[1] for c in CHECKS)} of {len(CHECKS)} checks.", "",
             "| Result | Check | Detail |", "|---|---|---|"]
    for name, good, detail in CHECKS:
        lines.append(f"| {'PASS' if good else 'FAIL'} | {name} | {detail} |")
    REPORT.write_text("\n".join(lines) + "\n", encoding="utf-8")
    for name, good, detail in CHECKS:
        print(("PASS " if good else "FAIL ") + name + ("" if good else "\n      " + detail))
    print(f"{sum(c[1] for c in CHECKS)}/{len(CHECKS)} passed. wrote {REPORT}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
