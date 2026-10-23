"""
verify_assembly.py -- checks that the robot can really be put together, in the order of the build guide.

    python hardware/build_stl.py        # first: it makes the parts and the screw list
    python hardware/verify_assembly.py  # then run this

verify_fit.py checks the finished robot. This script checks the way to get there:
  1. SCREWDRIVER ACCESS. For every screw, a driver (5 mm across the tip for the first 10 mm, then 7 mm
     across the shaft, 50 mm long) goes straight onto the screw head. Nothing that is already built at
     that step may be in its way.
  2. SCREW PATHS. A screw may pass only through the parts listed for it in FASTENERS (in sensorbot.scad).
     It must not hit any other part that is built at that step.
  3. MOVES. Each part goes on in a straight line and touches nothing on the way, except the snaps that are
     meant to spring aside: the battery holder pushes up into its cage, the power bank slides in from the
     rear, the roof (with the Pi under it) goes down onto the body, the jumper housings slide into the
     dock and the sockets, the disc, the small gear and then the head go on, the HC-SR04 drops into its carrier,
     and each sensor module goes straight down onto the body.

The parts you buy are simple blocks (made by build_stl.py from sensorbot.scad). The floor is ignored
(you can turn the robot over or lift it).

It writes hardware/ASSEMBLY_REPORT.md. Exit code 0 means PASS, and 1 means FAIL.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold

from build_stl import BUILD
from verify_fit import ASM, KITD, VALUES, manifold

HW = Path(__file__).resolve().parent
REPORT = HW / "ASSEMBLY_REPORT.md"
CHECKS: list[tuple[str, bool, str]] = []

HEAD_K = {"M3": 2.4, "M2.5": 2.0, "M2": 1.6}          # pan-head heights, as in sensorbot.scad
SHAFT_D = {"M3": 3.0, "M2.5": 2.5, "M2": 2.0}
TIP_R, TIP_LEN, SHAFT_R, DRIVER_LEN = 2.5, 10.0, 3.5, 50.0
TOUCH = 1.0                                            # mm^3 of overlap that counts as a collision
KIT = ["plate", "motor_left", "motor_right", "wheel_left", "wheel_right", "caster"]

# What is built when each group of screws is driven (see the build order in sensorbot.scad).
# "kit" = the clear plate, the motors, the wheels and the caster.
STAGES = {
    "IMU": ["undertray"],                                                   # on the bench
    "LN": ["driver_tray", "l298n"],                                         # on the bench: the board is screwed to the tray
    "SB": ["kit", "undertray", "gy521", "body", "battery_holder", "dock_housings"],
    "PI": ["roof"],                                                         # on the bench, the roof upside down
    "RF": ["kit", "undertray", "gy521", "body", "battery_holder", "dock_housings", "bank", "driver_tray", "l298n", "roof", "pi"],
    "US_SV": ["us_base"],
    "US_HORN": ["us_base", "servo"],
    "US_SR": ["us_base", "servo"],
    "US_CWT": ["us_head"],                                                  # the trim bolts go in before the head goes on
    "US_AS": ["us_gantry"],
    "US_GT": ["us_base", "servo", "slip_ring", "us_rotor", "us_pinion", "us_head", "hcsr04", "us_gantry", "as5600"],
    "LD": ["lidar_base"],
}
NO_PATH_CHECK = {"kit", "plate", "motor_left", "motor_right", "wheel_left", "wheel_right", "caster", "pi", "l298n", "gy521",
                 "servo", "slip_ring", "as5600", "hcsr04", "ld19", "battery_holder", "bank", "dock_housings"}


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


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


def stage_of(fid: str) -> str:
    for key in sorted(STAGES, key=len, reverse=True):
        if fid.startswith(key):
            return key
    raise KeyError(fid)


def main() -> None:
    cad = json.loads(VALUES.read_text(encoding="utf-8"))
    names = ["body", "roof", "undertray", "driver_tray", "us_base", "us_gantry", "us_rotor", "us_head", "us_pinion", "lidar_base", "lidar_lid"]
    parts = {p: manifold(trimesh.load(ASM / f"{p}.stl")) for p in names}
    kits = {k.stem: manifold(trimesh.load(k)) for k in KITD.glob("*.stl")}
    every = dict(parts, **kits)

    def built(stage: str) -> dict:
        out = {}
        for k in STAGES[stage]:
            if k == "kit":
                out.update({n: every[n] for n in KIT})
            else:
                out[k] = every[k]
        return out

    fasteners = json.loads((BUILD / "fasteners.json").read_text(encoding="utf-8"))
    bad_access, bad_path = [], []
    for fid, size, length, _head, pos, d, clamps in fasteners:
        stage = stage_of(fid)
        d = np.asarray(d, float)
        pos = np.asarray(pos, float)
        allowed = {c[0] for c in clamps}
        start = pos - d * HEAD_K[size]
        tool = cyl_along(start, -d, TIP_R, TIP_LEN) + cyl_along(start - d * TIP_LEN, -d, SHAFT_R, DRIVER_LEN - TIP_LEN)
        shaft = cyl_along(pos, d, SHAFT_D[size] / 2, length)
        for name, m in built(stage).items():
            v = hit(tool, m)
            if v > TOUCH:
                bad_access.append(f"{fid} driver hits {name} ({v:.0f} mm^3)")
            if name not in allowed and name not in NO_PATH_CHECK:
                v = hit(shaft, m)
                if v > TOUCH:
                    bad_path.append(f"{fid} screw runs into {name} ({v:.1f} mm^3)")
    check(f"screwdriver reaches all {len(fasteners)} screws at the step where each is driven",
          not bad_access, "; ".join(sorted(set(bad_access))[:8]) or "clear")
    check("no screw runs into a part it is not meant to pass through", not bad_path,
          "; ".join(sorted(set(bad_path))[:8]) or "clear")

    # ---- 3. straight-line moves ----------------------------------------------------------------------- #
    def sweep(label, moving: Manifold, vec, dist, step, obstacles: dict, note="", allow=None):
        vec = np.asarray(vec, float)
        allow = allow or {}
        worst = {}
        n = int(dist / step)
        for i in range(n + 1):
            off = -vec * (dist - i * step)           # starts `dist` back along the move, ends in place
            mv = moving.translate(tuple(off))
            for name, ob in obstacles.items():
                v = hit(mv, ob)
                if v > allow.get(name, TOUCH) and v > worst.get(name, (0, 0))[0]:
                    worst[name] = (v, dist - i * step)
        detail = "; ".join(f"hits {k} ({v:.0f} mm^3, {d:.0f} mm before the end)" for k, (v, d) in worst.items())
        check(label, not worst, detail or ("clear" + (f" ({note})" if note else "")))

    kit = {n: every[n] for n in KIT}
    sweep("the battery holder pushes up into its cage, past its snap bumps", every["battery_holder"], (0, 0, 1), 40, 1.0,
          dict(kit, undertray=parts["undertray"], gy521=every["gy521"]),
          "the bumps spring aside", allow={"undertray": 40.0})
    base = dict(kit, undertray=parts["undertray"], body=parts["body"], gy521=every["gy521"],
                battery_holder=every["battery_holder"], dock_housings=every["dock_housings"])
    bank = every["bank"]
    sweep("the power bank slides in from the rear (lifted 1 mm over the ridge that keeps it in)",
          bank.translate((0, 0, 1.0)), (1, 0, 0), 180, 2.0, base)
    sweep("the power bank drops the last 1 mm behind the ridge", bank, (0, 0, -1), 1.0, 0.25, base)
    tray_board = parts["driver_tray"] + every["l298n"]
    sweep("the driver tray, with the L298N already screwed to it, goes straight down onto the power bank", tray_board, (0, 0, -1), 40, 0.5,
          dict(base, bank=bank), "its ring comes to rest on the bank and on the wall beside it")
    base = dict(base, driver_tray=parts["driver_tray"], l298n=every["l298n"])
    roof_pi = parts["roof"] + every["pi"]
    sweep("the roof, with the Pi under it, goes straight down onto the body", roof_pi, (0, 0, -1), 50, 1.0,
          dict(base, bank=bank))
    sweep("the dock's jumper housings slide in from the rear, past the small bumps", every["dock_housings"], (1, 0, 0), 30, 1.0,
          {"body": parts["body"]}, allow={"body": 2.0})
    for mod, mparts, extra in (("ultrasonic", ["us_base", "us_gantry", "us_rotor", "us_head", "us_pinion"],
                                ["servo", "slip_ring", "as5600", "hcsr04", "socket_housings"]),
                               ("LiDAR", ["lidar_base", "lidar_lid"], ["ld19", "socket_housings"])):
        module = parts[mparts[0]]
        for p in mparts[1:]:
            module = module + parts[p]
        for k in extra:
            module = module + every[k]
        sweep(f"the {mod} module goes straight down onto the body; its two clips spring aside and click over it",
              module, (0, 0, -1), 60, 1.0, dict(base, bank=bank, roof=parts["roof"], pi=every["pi"]),
              "each clip's hook passes the edge it holds", allow={"body": 60.0})
        sweep(f"the {mod} module's jumper housings slide into its socket from the rear", every["socket_housings"], (1, 0, 0), 30, 1.0,
              {mparts[0]: parts[mparts[0]]}, allow={mparts[0]: 2.0})
    sweep("the turning disc and gear drop onto the journal", parts["us_rotor"], (0, 0, -1), 60, 1.0,
          {"us_base": parts["us_base"], "servo": every["servo"], "slip_ring": every["slip_ring"]})
    # the small gear goes onto the servo horn from above BEFORE the head: the rotor is turned until its teeth let it pass
    ax, sv = cad["AXIS_X"], cad["SV_X"]
    ratio = cad["Z_ROTOR"] / cad["Z_PINION"]

    def rz(m, deg, cx):
        return m.translate((-cx, 0, 0)).rotate((0, 0, deg)).translate((cx, 0, 0))

    clear_angles = []
    for a in range(0, 360, 2):
        r, g = rz(parts["us_rotor"], a, ax), rz(parts["us_pinion"], -a * ratio, sv)
        if all(hit(g.translate((0, 0, z)), o) <= TOUCH for z in range(40, -1, -1) for o in (r, parts["us_base"], every["servo"])):
            clear_angles.append(a)
    check("the small gear drops onto the horn from above (before the head), meshing with the disc's gear", bool(clear_angles),
          f"it meshes as it goes on with the disc at {clear_angles[0]} degrees, and at {len(clear_angles)} of 180 tried angles"
          if clear_angles else "it cannot mesh at any angle")
    sweep("the head drops onto the rotor (over the small gear) and clips into its groove", parts["us_head"], (0, 0, -1), 50, 0.5,
          {"us_rotor": parts["us_rotor"], "us_base": parts["us_base"], "servo": every["servo"], "us_pinion": parts["us_pinion"]},
          "its two fingers spring over the neck", allow={"us_rotor": 25.0})
    sweep("the HC-SR04 drops into its carrier, past the two snaps", every["hcsr04"], (0, 0, -1), 40, 0.5,
          {"us_head": parts["us_head"], "us_rotor": parts["us_rotor"]}, allow={"us_head": 3.0})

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
