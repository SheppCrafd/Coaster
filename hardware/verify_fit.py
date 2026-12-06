"""
verify_fit.py -- checks that everything fits, prints, and matches the simulation.

    python hardware/build_stl.py       # first: it makes the parts and the numbers from the 3D design
    python hardware/verify_fit.py      # then run this

It needs trimesh, manifold3d and shapely (pip install trimesh manifold3d shapely).

It makes these checks, using hardware/cad/sensorbot.scad and kit_plate.scad (through the parts that
build_stl.py makes) and hardware/params.py:
  1. Every printed part is one solid piece with no holes in its surface, sits flat on the print bed,
     and fits the printer. The test piece is no bigger than two bank cards.
  2. The reference points and kit sizes in the 3D design equal the ones in params.py, and the plate's
     outline in params.py matches the plate in kit_plate.scad.
  3. In both builds, no two parts pass through each other: the printed parts, the kit's parts, and
     the parts you buy (touching faces are allowed; the weight box's lid is meant to press in).
  4. Nothing reaches past the edge of the clear plate, seen from above.
  5. The ultrasonic head and its small gear, turned through a full turn, touch nothing.
  6. The LD19 sits at the height of the scanning level, and nothing except the sensors and the
     angle-sensor gantry reaches the band of heights that the sensors see.
  7. The ultrasonic head's blind slice, measured on the finished parts by casting rays, equals
     params.SONAR_BLIND_HALF_DEG.
  8. The collision outline. Every part lies inside the params.OUTLINE boxes and OUTLINE_POLYS shapes
     that are no higher than the part's own lowest point, and the boxes fit their parts exactly.
  9. The copies of these numbers in src/robot/ and sim/ equal params.py.
 10. The weights: the two sensor modules can be made to weigh the same (the simulation allows 10 g),
     and the robot's centre of mass keeps the caster on the floor at the simulation's hardest start.

It writes hardware/FIT_REPORT.md. Exit code 0 means PASS, and 1 means FAIL.
"""

from __future__ import annotations

import importlib.util
import itertools
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh
from shapely.geometry import LineString, Point, Polygon, box as sbox
from shapely.ops import unary_union

import params as P
from build_stl import BASE, KIT, LIDAR, PRINT_PARTS, US_ROTOR, US_STATIC

HW = Path(__file__).resolve().parent
ROOT = HW.parent
STL = HW / "stl"
ASM = HW / "build" / "assembled"
KITD = HW / "build" / "kit"
VALUES = HW / "build" / "cad_values.json"
REPORT = HW / "FIT_REPORT.md"
PLA_G_PER_CM3 = 1.24
ACRYLIC_G_PER_CM3 = 1.19
CARD = (85.60, 53.98)               # a bank card, in mm

# The kit's own parts (they touch each other where the kit joins them)
KIT_OWN = {"plate", "motor_left", "motor_right", "wheel_left", "wheel_right", "caster"}
US_ONLY = {"servo", "slip_ring", "as5600", "hcsr04"}
LIDAR_ONLY = {"ld19"}
# The weights, in grams, of the parts you buy (from their makers, or weighed). Change them to your own if you weigh them.
MASS_G = {"ld19": 42.0, "servo": 9.0, "hcsr04": 8.5, "slip_ring": 5.0, "as5600": 2.1,
          "bank": 200.0, "battery_holder": 109.0, "pi": 46.0, "l298n": 26.0, "gy521": 3.0,
          "motor_left": 30.0, "motor_right": 30.0, "wheel_left": 30.0, "wheel_right": 30.0, "caster": 25.0,
          "battery_switch": 3.0, "dock_housings": 6.0, "socket_housings": 6.0}
SCREW_G = {("M2", 4): 0.15, ("M2", 8): 0.25, ("M2", 12): 0.35, ("M2.5", 6): 0.35, ("M2.5", 8): 0.45,
           ("M2.5", 12): 0.6, ("M3", 8): 0.65, ("M3", 12): 0.9, ("M3", 16): 1.1, ("M3", 20): 1.3}
NUT_G = {"M2": 0.1, "M2.5": 0.2, "M3": 0.37}
FILLS = (0.6, 1.0)                  # how much of each printed part's volume is plastic: a usual print, and solid

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, tol: float = 0.05) -> bool:
    return abs(a - b) <= tol


def manifold(m: trimesh.Trimesh) -> Manifold:
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


NUDGES = [(0.02, 0, 0), (-0.02, 0, 0), (0, 0.02, 0), (0, -0.02, 0), (0, 0, 0.02), (0, 0, -0.02)]


def overlap(a: Manifold, b: Manifold) -> float:
    """The overlap volume left after the best nudge of b by 0.02 mm. Two parts that only touch face to face
    come apart when one is nudged off the shared face. Parts that really pass through each other keep almost
    all of their overlap."""
    v = (a ^ b).volume()
    if v <= 0.5:
        return v
    return min((a ^ b.translate(d)).volume() for d in NUDGES)


def rotz(m: Manifold, deg: float, cx: float) -> Manifold:
    return m.translate((-cx, 0.0, 0.0)).rotate((0.0, 0.0, deg)).translate((cx, 0.0, 0.0))


def plan(m: trimesh.Trimesh):
    """The part seen from above, as a shapely shape."""
    try:
        g = trimesh.path.polygons.projected(m, normal=[0, 0, 1], ignore_sign=True)
    except Exception:
        g = None
    if g is not None and not g.is_empty:
        return g.buffer(0)
    tris = m.vertices[m.faces][:, :, :2]                        # (slower) the union of every triangle seen from above
    return unary_union([Polygon(t) for t in tris if Polygon(t).area > 1e-6]).buffer(0)


def main() -> None:
    printed_names = PRINT_PARTS
    assembled_names = BASE + US_STATIC + US_ROTOR + ["us_pinion"] + LIDAR
    missing = [p for p in printed_names if not (STL / f"{p}.stl").exists()] + \
              [p for p in assembled_names if not (ASM / f"{p}.stl").exists()] + \
              [k for k in KIT if not (KITD / f"{k}.stl").exists()]
    if missing or not VALUES.exists():
        sys.exit("Rendered parts missing -- run  python hardware/build_stl.py  first.")
    cad = json.loads(VALUES.read_text(encoding="utf-8"))

    # ---- 1. the printed parts ------------------------------------------------ #
    printed = {p: trimesh.load(STL / f"{p}.stl") for p in printed_names}
    bed = sorted([P.BED_X, P.BED_Y, P.BED_Z])
    for n, m in printed.items():
        bodies = len(m.split(only_watertight=False))
        check(f"[{n}] one watertight solid", m.is_watertight and m.is_volume and bodies == 1,
              f"watertight={m.is_watertight}, {bodies} bodies")
        check(f"[{n}] sits on the bed (z min = 0)", close(float(m.bounds[0][2]), 0.0, 0.01),
              f"z min {m.bounds[0][2]:.2f}")
        ext = sorted(m.bounding_box.extents)
        check(f"[{n}] fits the {P.BED_X:.0f} mm bed", all(e <= b for e, b in zip(ext, bed)),
              f"{ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.0f} mm")
    ft = printed["fit_test"].bounding_box.extents
    a, b = sorted(ft[:2])
    check("the test piece is no bigger than two bank cards",
          (a <= CARD[1] * 2 and b <= CARD[0]) or (a <= CARD[1] and b <= CARD[0] * 2) or (a <= CARD[0] and b <= 2 * CARD[1]),
          f"{b:.0f} x {a:.0f} mm, against two cards of {CARD[0]} x {CARD[1]}")

    cone = printed["cone"]
    ext = cone.bounding_box.extents
    rim = cone.section(plane_origin=[0, 0, P.CONE_HEIGHT - 0.05], plane_normal=[0, 0, 1])
    top_d = 2 * float(np.hypot(*(rim.vertices[:, :2] - cone.centroid[:2]).T).max()) if rim is not None else 0.0
    check("course cone size == params (base, top, height)",
          close(ext[0], P.CONE_BASE_D, 0.1) and close(ext[1], P.CONE_BASE_D, 0.1)
          and close(ext[2], P.CONE_HEIGHT, 0.1) and close(top_d, P.CONE_TOP_D, 0.3),
          f"base {ext[0]:.1f}, top {top_d:.1f}, height {ext[2]:.1f} mm vs "
          f"{P.CONE_BASE_D}, {P.CONE_TOP_D}, {P.CONE_HEIGHT}")

    # ---- 2. the 3D design's reference points equal params ---------------------------------------- #
    for key, want in [("plate_top", P.PLATE_TOP_Z), ("plate_t", P.PLATE_T), ("x_rear", P.PLATE_X0),
                      ("x_front", P.PLATE_X1), ("half_w", P.PLATE_HW_MID), ("half_w", P.PLATE_HW_FRONT),
                      ("track", P.TRACK_WIDTH), ("wheel_d", P.WHEEL_DIAMETER), ("wheel_w", P.WHEEL_WIDTH),
                      ("caster_r", P.CASTER_SWEEP_R), ("motor_x0", P.MOTOR_X0), ("motor_x1", P.MOTOR_X1),
                      ("motor_in_y", P.MOTOR_IN_Y), ("motor_z0", P.MOTOR_Z0),
                      ("Z_PLANE", P.SENSOR_PLANE_Z), ("AXIS_X", P.SPIN_AXIS_X), ("ORBIT_R", P.ORBIT_R_HEAD),
                      ("Z_HEAD0", P.SONAR_HEAD_Z0), ("HC_PF", P.HCSR04_BOARD_FRONT_R),
                      ("us_can_h", P.HCSR04_CAN_H), ("us_can_cc", P.HCSR04_CAN_PITCH), ("us_can_d", P.HCSR04_CAN_D),
                      ("SONAR_SWEPT_R", P.SONAR_SWEPT_R_HEAD), ("EXT_SWEPT_R", P.SONAR_SWEPT_R), ("EXT_TILT", P.EXT_TILT_DEG),
                      ("EXT_XF", P.EXT_XF), ("EXT_ZF", P.EXT_ZF), ("EXT_BEAM_Z", P.SONAR_BEAM_Z), ("MOD_Z0", P.MODULE_PLATE_Z), ("ROOF_Z1", P.ROOF_TOP_Z),
                      ("BODY_X0", P.BODY_X0)]:
        check(f"CAD {key} == params", close(cad[key], want, 1e-3), f"CAD {cad[key]} vs params {want}")   # (OpenSCAD prints 6 digits)
    check("the caster's position: params (the ruler) is within 0.5 of the plate model (the photos)",
          abs(cad["caster_x"] - P.CASTER_X) <= 0.5, f"model {cad['caster_x']} vs params {P.CASTER_X}")
    kit = {k: trimesh.load(KITD / f"{k}.stl") for k in KIT}
    plate_plan = plan(kit["plate"])
    plate_outer = Polygon(max(getattr(plate_plan, "geoms", [plate_plan]), key=lambda g: g.area).exterior)
    poly = Polygon(P.OUTLINE_POLYS["plate"][0])
    outside = plate_outer.difference(poly.buffer(1e-3)).area
    gap = poly.exterior.hausdorff_distance(plate_outer.exterior)
    check("params' plate outline contains the plate model and stays within 0.15 mm of its edge",
          outside < 0.01 and gap <= 0.15, f"{outside:.3f} mm^2 of the plate outside it; largest gap {gap:.3f} mm")

    # ---- 3. parts passing through each other, in both builds ------------------------------ #
    asm = {p: trimesh.load(ASM / f"{p}.stl") for p in assembled_names}
    man = {p: manifold(m) for p, m in asm.items()}
    kman = {k: manifold(m) for k, m in kit.items()}
    designed = {frozenset(("lidar_base", "lidar_lid")): 3.0}      # the lid's crush ribs
    builds = {"ultrasonic": (BASE + US_STATIC + US_ROTOR + ["us_pinion"], [k for k in KIT if k not in LIDAR_ONLY]),
              "LiDAR": (BASE + LIDAR, [k for k in KIT if k not in US_ONLY])}
    for label, (group, kits) in builds.items():
        worst = []
        for a, b in itertools.combinations(group, 2):
            v = overlap(man[a], man[b])
            if v > max(0.5, designed.get(frozenset((a, b)), 0.0)):
                worst.append(f"{a} x {b}: {v:.1f} mm^3")
        check(f"{label} build: no printed parts pass through each other", not worst, "; ".join(worst) or "clear")
        worst = []
        for a in group:
            for k in kits:
                v = overlap(man[a], kman[k])
                if v > 0.5:
                    worst.append(f"{a} x {k}: {v:.1f} mm^3")
        check(f"{label} build: no printed part runs into the kit or a part you buy", not worst, "; ".join(worst[:6]) or "clear")
        worst = []
        for a, b in itertools.combinations(kits, 2):
            if a in KIT_OWN and b in KIT_OWN:
                continue
            v = overlap(kman[a], kman[b])
            if v > 0.5:
                worst.append(f"{a} x {b}: {v:.1f} mm^3")
        check(f"{label} build: the parts you buy have room, clear of each other and of the kit", not worst,
              "; ".join(worst[:6]) or "clear")

    # ---- 4. nothing past the edge of the clear plate ------------------------------------------------ #
    edge = plate_outer.buffer(0.05)
    over = []
    for p in assembled_names:
        a = plan(asm[p]).difference(edge).area
        if a > 0.5:
            over.append(f"{p} ({a:.1f} mm^2)")
    for k in ("bank", "battery_holder", "battery_switch", "pi", "l298n", "gy521", "ld19", "servo", "as5600"):
        a = plan(kit[k]).difference(edge).area
        if a > 0.5:
            over.append(f"{k} ({a:.1f} mm^2)")
    head = Point(cad["AXIS_X"], 0).buffer(P.SONAR_SWEPT_R_HEAD, 256)
    a = head.difference(edge).area
    if a > 0.5:
        over.append(f"the ultrasonic head's swept circle ({a:.1f} mm^2)")
    # Accepted 2026-12-04: with us_extender fitted, the cans' circle passes the plate's front edge. Reported, and
    # held to what was accepted, so it can't grow unnoticed. 4 mm, then 7 mm from 2026-12-06: the board is 5 thick,
    # so it sits 3.4 further out (6.7 past); Micah's print works, and the sim's footprint carries the new radius.
    ext_over = cad["AXIS_X"] + P.SONAR_SWEPT_R - P.PLATE_X1
    check("with us_extender, the cans pass the plate's front edge by no more than 7 mm (accepted)", ext_over <= 7.0,
          f"{ext_over:.2f} mm past x = {P.PLATE_X1}")
    check("nothing reaches past the edge of the clear plate (seen from above)", not over, ", ".join(over) or "all inside")

    # ---- 5. the head through a full turn ------------------------------------ #
    ax, svx = cad["AXIS_X"], cad["SV_X"]
    ratio = cad["Z_ROTOR"] / cad["Z_PINION"]
    rotor = {p: man[p] for p in US_ROTOR}
    rotor["hcsr04"] = kman["hcsr04"]
    static = {p: man[p] for p in BASE + US_STATIC}
    static.update({k: kman[k] for k in builds["ultrasonic"][1] if k not in ("hcsr04", "bank_plug")})
    hits = []
    for k in range(0, 360, 5):
        pin = rotz(man["us_pinion"], -k * ratio, svx)
        for rp, rm0 in rotor.items():
            rm = rotz(rm0, k, ax)
            for sp, sm in list(static.items()) + ([("us_pinion", pin)] if rp != "us_rotor" else []):
                if overlap(rm, sm) > 0.5:
                    hits.append(f"{rp} x {sp} at {k} deg")
        for sp, sm in static.items():
            if overlap(pin, sm) > 0.5:
                hits.append(f"us_pinion x {sp} at {k} deg")
    check("the turning head and the small gear clear everything through 360 deg", not hits,
          "; ".join(sorted(set(hits))[:4]) or "clear at every 5 deg")
    swept = max(float(np.hypot(asm[p].vertices[:, 0] - ax, asm[p].vertices[:, 1]).max()) for p in US_ROTOR)
    can_r = math.hypot(cad["HC_PF"] + cad["us_can_h"], cad["us_can_cc"] / 2 + cad["us_can_d"] / 2)
    check("SONAR_SWEPT_R_HEAD == the transducer can rim, and covers the printed head parts",
          close(P.SONAR_SWEPT_R_HEAD, can_r, 0.01) and swept <= P.SONAR_SWEPT_R_HEAD,
          f"can rim {can_r:.2f} mm, printed parts {swept:.2f} mm, params {P.SONAR_SWEPT_R_HEAD:.2f} mm")
    check("SONAR_SWEPT_R (us_extender fitted) covers the head without it", P.SONAR_SWEPT_R >= P.SONAR_SWEPT_R_HEAD,
          f"{P.SONAR_SWEPT_R:.2f} >= {P.SONAR_SWEPT_R_HEAD:.2f} mm (verify_us_extender.py checks the extender itself)")
    head_z0 = min(float(asm[p].bounds[0][2]) for p in US_ROTOR if p != "us_rotor")
    check("the head's lowest point == SONAR_HEAD_Z0", close(head_z0, P.SONAR_HEAD_Z0), f"{head_z0:.2f} vs {P.SONAR_HEAD_Z0}")

    # ---- 6. the sensor heights and the scanning band ----------------------------- #
    lb = asm["lidar_base"].vertices
    seat = lb[(np.abs(lb[:, 0] - ax) <= 18.0) & (np.abs(lb[:, 1]) <= 18.0)]
    seat_z = float(seat[:, 2].max())
    check("LD19 window at SENSOR_PLANE_Z (seat + optic height)", close(seat_z + cad["ld_optic_h"], P.SENSOR_PLANE_Z),
          f"seat {seat_z:.2f} + {cad['ld_optic_h']} = {seat_z + cad['ld_optic_h']:.2f}")
    band0 = P.SENSOR_PLANE_Z - 5.0
    intr = [p for p in BASE + LIDAR if float(asm[p].bounds[1][2]) > band0] + \
           [k for k in builds["LiDAR"][1] if k not in KIT_OWN | {"ld19"} and float(kit[k].bounds[1][2]) > band0]
    check("LiDAR build: nothing but the LD19 reaches the band the sensors see", not intr,
          ", ".join(intr) or f"all below z {band0:.0f}")
    intr = [p for p in BASE if float(asm[p].bounds[1][2]) > band0] + \
           [k for k in builds["ultrasonic"][1] if k not in KIT_OWN | US_ONLY and float(kit[k].bounds[1][2]) > band0]
    check("ultrasonic build: only the head, its stub and the angle-sensor gantry reach the band", not intr,
          ", ".join(intr) or "clear")

    # ---- 7. the blind slice, measured by casting rays ---------------------------------------- #
    stat = trimesh.util.concatenate([asm["us_base"], asm["us_gantry"]])
    blocked = set()
    for z in [P.SENSOR_PLANE_Z + d for d in (-4.0, -2.0, 0.0, 2.0, 4.0)]:
        sec = stat.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None:
            continue
        planar, _ = sec.to_2D(to_2D=np.eye(4))
        geom = unary_union(list(planar.polygons_full))
        for k in range(-1500, 1501):
            a = 180.0 + k * 0.02
            th = math.radians(a)
            px, py = ax + P.SONAR_ARM_RADIUS * math.cos(th), P.SONAR_ARM_RADIUS * math.sin(th)
            if LineString([(px, py), (px + 4000 * math.cos(th), py + 4000 * math.sin(th))]).intersects(geom):
                blocked.add(round(a, 2))
    half, centre = ((max(blocked) - min(blocked)) / 2, (max(blocked) + min(blocked)) / 2) if blocked else (0.0, 180.0)
    check("ultrasonic blind slice (ray-cast) == params.SONAR_BLIND_HALF_DEG",
          close(half, P.SONAR_BLIND_HALF_DEG, 0.05) and close(centre, P.SONAR_BLIND_CENTER_DEG, 0.1),
          f"{half:.2f} deg half-angle centred at {centre:.2f} vs {P.SONAR_BLIND_HALF_DEG} at {P.SONAR_BLIND_CENTER_DEG}")

    # ---- 8. the collision outline -------------------------------------------- #
    covers = [(sbox(x0, y0, x1, y1), z0) for (x0, x1, y0, y1, z0) in P.OUTLINE.values()] + \
             [(Polygon(pts), z0) for pts, z0 in P.OUTLINE_POLYS.values()]
    head_c = Point(ax, 0).buffer(P.SONAR_SWEPT_R, 256)
    levels = sorted({z for _g, z in covers} | {P.SONAR_HEAD_Z0})
    parts = {p: asm[p] for p in assembled_names}
    parts.update({k: kit[k] for k in ("l298n", "gy521", "battery_holder", "battery_switch", "pi", "bank", "ld19", "servo",
                                      "slip_ring", "as5600", "dock_housings", "socket_housings")})
    for p, m in parts.items():
        z0 = float(m.bounds[0][2])
        outside = 0.0
        bands = [z0] + [lv for lv in levels if z0 < lv < m.bounds[1][2]]
        for i, lo in enumerate(bands):
            hi = bands[i + 1] if i + 1 < len(bands) else float(m.bounds[1][2]) + 1.0
            piece = m.slice_plane((0, 0, lo), (0, 0, 1)).slice_plane((0, 0, hi), (0, 0, -1))
            if len(piece.faces) == 0:
                continue
            cover = unary_union([g for g, bz in covers if bz <= lo + 0.05] +
                                ([head_c] if p in US_ROTOR and lo >= P.SONAR_HEAD_Z0 - 0.05 else []))
            outside += plan(piece).difference(cover.buffer(0.05)).area
        check(f"[{p}] inside the collision outline at every height (lowest {z0:.1f})", outside < 1.0,
              f"{outside:.1f} mm^2 outside")
    # each box fits its part exactly: the part, cut to the box, reaches all four sides, and its lowest point is z0
    owners = {"undertray_cage": "undertray", "undertray_tab_left": "undertray", "undertray_tab_right": "undertray", "undertray_mid": "undertray",
              "undertray_front": "undertray", "switch_clip": "undertray", "gy521": "gy521"}
    for name, owner in owners.items():
        x0, x1, y0, y1, z0 = P.OUTLINE[name]
        m = asm[owner] if owner in asm else kit[owner]
        cut = m
        for o, n in (((x0 + 0.05, 0, 0), (1, 0, 0)), ((x1 - 0.05, 0, 0), (-1, 0, 0)),     # (just inside, so a part that
                     ((0, y0 + 0.05, 0), (0, 1, 0)), ((0, y1 - 0.05, 0), (0, -1, 0))):   # only touches the box is left out)
            cut = cut.slice_plane(o, n)
        b = cut.bounds
        ok = b is not None and all(close(g, w, 0.15) for g, w in zip((b[0][0], b[1][0], b[0][1], b[1][1], b[0][2]), (x0, x1, y0, y1, z0)))
        got = tuple(round(float(v), 1) for v in (b[0][0], b[1][0], b[0][1], b[1][1], b[0][2])) if b is not None else None
        check(f"outline {name} fits {owner} exactly", ok, f"measured {got} vs {(x0, x1, y0, y1, z0)}")

    # ---- 9. the copies in src/robot and sim equal params ------------------------ #
    spec = importlib.util.spec_from_file_location("footprint", ROOT / "src" / "robot" / "footprint.py")
    fp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fp)
    mm = 1e-3
    want_boxes = [((x0 + x1) / 2 * mm, (y0 + y1) / 2 * mm, (x1 - x0) / 2 * mm, (y1 - y0) / 2 * mm, z0 * mm)
                  for (x0, x1, y0, y1, z0) in P.OUTLINE.values()]
    check("footprint.BOXES == params.OUTLINE", len(fp.BOXES) == len(want_boxes) and all(
        all(abs(g - w) < 5e-6 for g, w in zip(gb, wb)) for gb, wb in zip(fp.BOXES, want_boxes)),
        f"{len(fp.BOXES)} boxes vs {len(want_boxes)}")
    want_polys = [([(x * mm, y * mm) for x, y in pts], z0 * mm) for pts, z0 in P.OUTLINE_POLYS.values()]
    check("footprint.POLYS == params.OUTLINE_POLYS", len(fp.POLYS) == len(want_polys) and all(
        len(gp) == len(wp) and abs(gz - wz) < 1e-6 and all(abs(a - c) < 1e-5 and abs(b - d) < 1e-5 for (a, b), (c, d) in zip(gp, wp))
        for (gp, gz), (wp, wz) in zip(fp.POLYS, want_polys)), f"{[len(p) for p, _ in fp.POLYS]} points")
    for name, got, want in [
            ("WHEEL_LEFT", fp.WHEEL_LEFT, (0.0, P.TRACK_WIDTH / 2 * mm, P.WHEEL_DIAMETER / 2 * mm, P.WHEEL_WIDTH / 2 * mm)),
            ("WHEEL_RIGHT", fp.WHEEL_RIGHT, (0.0, -P.TRACK_WIDTH / 2 * mm, P.WHEEL_DIAMETER / 2 * mm, P.WHEEL_WIDTH / 2 * mm)),
            ("CASTER", fp.CASTER, (P.CASTER_X * mm, 0.0, P.CASTER_SWEEP_R * mm, 0.0)),
            ("sonar head", (fp.SONAR_AXIS_X, fp.SONAR_SWEPT_R, fp.SONAR_HEAD_Z0),
             (P.SPIN_AXIS_X * mm, P.SONAR_SWEPT_R * mm, P.SONAR_HEAD_Z0 * mm))]:
        check(f"footprint {name} == params", all(abs(g - w) < 5e-6 for g, w in zip(got, want)),
              f"{tuple(round(g, 5) for g in got)} vs {tuple(round(w, 5) for w in want)}")
    for rel, pat in [("sim/domain_randomization.py", r'"sonar_blind_half_deg":\s*([0-9.]+)\s*,'),
                     ("src/robot/sensors.py", r'SONAR_BLIND_HALF_DEG\s*=\s*([0-9.]+)')]:
        vals = {float(v) for v in re.findall(pat, (ROOT / rel).read_text(encoding="utf-8"))}
        check(f"{rel} sonar blind half-angle == params ({P.SONAR_BLIND_HALF_DEG})", vals == {P.SONAR_BLIND_HALF_DEG},
              f"found {sorted(vals)}")
    dr = (ROOT / "sim" / "domain_randomization.py").read_text(encoding="utf-8")
    rng = re.search(r'"sonar_blind_half_deg":\s*\(([0-9.]+),\s*([0-9.]+)', dr)
    check("randomised blind half-angle range brackets params",
          rng is not None and float(rng.group(1)) < P.SONAR_BLIND_HALF_DEG < float(rng.group(2)), rng.group(0) if rng else "missing")
    for key, want in [("sensor_mount_height_m", P.SENSOR_PLANE_Z * mm), ("lidar_fwd_offset_m", P.SPIN_AXIS_X * mm),
                      ("sonar_fwd_offset_m", P.SPIN_AXIS_X * mm), ("sonar_arm_m", P.SONAR_ARM_RADIUS * mm)]:
        pinned = [float(v) for v in re.findall(rf'"{key}":\s*([0-9.]+)\s*,', dr)]
        check(f"sim pinned {key} == params ({want:.4f} m)", len(pinned) == 1 and abs(pinned[0] - want) < 5e-5, f"found {pinned}")
        r = re.search(rf'"{key}":\s*\(([0-9.]+),\s*([0-9.]+)', dr)
        check(f"sim randomised {key} range is centred on params (within 0.5 mm)",
              r is not None and abs((float(r.group(1)) + float(r.group(2))) / 2 - want) <= 5e-4,
              r.group(0) if r else "missing")
    env = (ROOT / "sim" / "rl" / "env.py").read_text(encoding="utf-8")
    fwd = [float(v) for v in re.findall(r"fwd_offset_m=([0-9.]+) if z", env)]
    arm = [float(v) for v in re.findall(r"arm_m=([0-9.]+) if z", env)]
    check("sim/rl/env.py fixed sensor offsets == params", fwd and all(abs(v - P.SPIN_AXIS_X * mm) < 5e-5 for v in fwd)
          and len(arm) == 1 and abs(arm[0] - P.SONAR_ARM_RADIUS * mm) < 5e-5, f"forward {fwd}, arm {arm}")   # 48.3*0.001 isn't exactly 0.0483
    obs = (ROOT / "src" / "robot" / "obs_spec.py").read_text(encoding="utf-8")
    vals = {k: float(v) for k, v in re.findall(r"^(LIDAR_FWD_M|SONAR_FWD_M|SONAR_ARM_M) = ([0-9.]+)", obs, flags=re.M)}
    check("src/robot/obs_spec.py sensor offsets == params",
          all(abs(vals.get(k, -1) - v) < 5e-5 for k, v in (("LIDAR_FWD_M", P.SPIN_AXIS_X * mm), ("SONAR_FWD_M", P.SPIN_AXIS_X * mm),
                                                             ("SONAR_ARM_M", P.SONAR_ARM_RADIUS * mm))), f"{vals}")
    w2d = (ROOT / "sim" / "rl" / "world2d.py").read_text(encoding="utf-8")
    scan = re.search(r"^SCAN_PLANE_M = ([0-9.]+)", w2d, flags=re.M)
    check("sim SCAN_PLANE_M == params SENSOR_PLANE_Z", scan is not None and abs(float(scan.group(1)) - P.SENSOR_PLANE_Z * mm) < 1e-9,
          scan.group(0) if scan else "missing")
    taper = re.search(r"CONE_TOP_RATIO = ([0-9.]+) / ([0-9.]+)", w2d)
    check("sim cone taper == params CONE_TOP_D / CONE_BASE_D",
          taper is not None and abs(float(taper.group(1)) / float(taper.group(2)) - P.CONE_TOP_D / P.CONE_BASE_D) < 1e-6,
          taper.group(0) if taper else "missing")
    odo = (ROOT / "src" / "robot" / "odometry.py").read_text(encoding="utf-8")
    cal = json.loads((ROOT / "src" / "robot" / "calibration.json").read_text(encoding="utf-8"))
    check("calibration.json ENC_CPR == params ENC_COUNTS_PER_WHEEL_REV",
          float(cal.get("ENC_CPR", -1)) == P.ENC_COUNTS_PER_WHEEL_REV,
          f"calibration {cal.get('ENC_CPR')} vs params {P.ENC_COUNTS_PER_WHEEL_REV}")
    check("odometry.py reads ENC_CPR from calibration.json", 'ENC_CPR = _cal.get("ENC_CPR"' in odo, "")
    rad = [float(v) for v in re.findall(r"^WHEEL_RADIUS_M = ([0-9.]+)", odo, flags=re.M)]
    check("odometry WHEEL_RADIUS_M == params WHEEL_DIAMETER / 2", len(rad) == 1 and abs(rad[0] - P.WHEEL_DIAMETER / 2 * mm) < 1e-6,
          f"odometry {rad} vs params {P.WHEEL_DIAMETER / 2 * mm}")
    for rel, pat in [("src/robot/motors.py", r"^WHEEL_BASE = ([0-9.]+)"), ("sim/rl/world2d.py", r"^WHEEL_BASE_M = ([0-9.]+)"),
                     ("sim/rl/world2d.py", r"^    wheel_base: float = ([0-9.]+)")]:
        vals = [float(v) for v in re.findall(pat, (ROOT / rel).read_text(encoding="utf-8"), flags=re.M)]
        check(f"{rel} wheel base == params TRACK_WIDTH", len(vals) == 1 and abs(vals[0] - P.TRACK_WIDTH * mm) < 1e-6,
              f"found {vals} vs {P.TRACK_WIDTH * mm}")

    # ---- 10. the weights and the centre of mass -------------------------------------------- #
    fasteners = json.loads((HW / "build" / "fasteners.json").read_text(encoding="utf-8")) if (HW / "build" / "fasteners.json").exists() else []

    def screws_g(prefixes):
        g = 0.0
        for fid, size, length, _h, _p, _d, path in fasteners:
            if any(fid.startswith(px) for px in prefixes):
                g += SCREW_G.get((size, int(length)), 0.0) + (NUT_G[size] if any(r[1] == "nut" for r in path) else 0.0)
        return g

    vol = {p: asm[p].volume / 1000.0 for p in assembled_names}
    us_bought = sum(MASS_G[k] for k in US_ONLY) + MASS_G["socket_housings"]
    li_bought = MASS_G["ld19"] + MASS_G["socket_housings"]
    lines_w = []
    need = []
    for fill in FILLS:
        us = sum(vol[p] for p in US_STATIC + US_ROTOR + ["us_pinion"]) * PLA_G_PER_CM3 * fill + us_bought + screws_g(["US_"])
        li = sum(vol[p] for p in LIDAR) * PLA_G_PER_CM3 * fill + li_bought + screws_g(["LD"])
        need.append(us - li)
        lines_w.append(f"at {fill:.0%} plastic: ultrasonic {us:.0f} g, LiDAR {li:.0f} g")
    cap = cad["BAL_COLS"] * cad["BAL_ROWS"] * cad["BAL_N"] * cad["NUT_G"]
    plan_fill = cad["BAL_M3"] * cad["NUT_G"] + cad["BAL_M25"] * cad["NUT25_G"]
    check("the LiDAR module's weight box can take enough nuts to match the ultrasonic module (within the 10 g the sim allows)",
          all(-10.0 <= d <= cap + 10.0 for d in need),
          "; ".join(lines_w) + f"; the box takes up to {cap:.0f} g of M3 nuts (planned fill {plan_fill:.0f} g)")

    def centre(fill, module):
        items = []
        for p in BASE:
            items.append((vol[p] * PLA_G_PER_CM3 * fill, asm[p].center_mass))
        for k in ("bank", "battery_holder", "battery_switch", "pi", "l298n", "gy521", "motor_left", "motor_right",
                  "wheel_left", "wheel_right", "caster", "dock_housings"):
            items.append((MASS_G[k], kit[k].bounding_box.centroid))
        items.append((kit["plate"].volume / 1000.0 * ACRYLIC_G_PER_CM3, kit["plate"].center_mass))
        if module == "ultrasonic":
            for p in US_STATIC + US_ROTOR + ["us_pinion"]:
                items.append((vol[p] * PLA_G_PER_CM3 * fill, asm[p].center_mass))
            for k in US_ONLY | {"socket_housings"}:
                items.append((MASS_G[k], kit[k].bounding_box.centroid))
        else:
            for p in LIDAR:
                items.append((vol[p] * PLA_G_PER_CM3 * fill, asm[p].center_mass))
            for k in ("ld19", "socket_housings"):
                items.append((MASS_G[k], kit[k].bounding_box.centroid))
            items.append((max(0.0, need[0 if fill == FILLS[0] else 1]), np.array([41.0, 0.0, 82.0])))   # the matching nuts
        m = sum(w for w, _c in items)
        c = sum(w * np.asarray(cc, float) for w, cc in items) / m
        return m, c

    a_sim = 0.30 / 0.12      # V_MAX / motor_tau in sim/rl/world2d.py: the hardest start the simulation commands
    for module in ("ultrasonic", "LiDAR"):
        worst = None
        rows = []
        for fill in FILLS:
            m, c = centre(fill, module)
            a_lift = 9.81 * c[0] / c[2]
            rows.append(f"{fill:.0%}: {m:.0f} g, centre of mass X {c[0]:.1f} Y {c[1]:.1f} Z {c[2]:.1f} mm, caster lifts above {a_lift:.2f} m/s^2")
            worst = a_lift if worst is None else min(worst, a_lift)
        check(f"{module} build: the caster stays down at the simulation's hardest start ({a_sim:.1f} m/s^2)", worst > a_sim,
              "; ".join(rows) + " (estimated from the part weights in verify_fit.py)")

    # ---- the report ---------------------------------------------------------- #
    n_pass = sum(1 for _, ok, _ in CHECKS if ok)
    n_fail = len(CHECKS) - n_pass
    lines = ["# Fit verification report", "",
             f"**{n_pass}/{len(CHECKS)} checks passed** ({'ALL PASS' if n_fail == 0 else str(n_fail) + ' FAILED'})", "",
             "| ok | check | detail |", "|:--:|---|---|"]
    for name, ok, detail in CHECKS:
        lines.append(f"| {'PASS' if ok else '**FAIL**'} | {name} | {detail} |")
    lines += ["", "## Printed parts", "", "Every part prints in the orientation it is exported in, without supports.", "",
              "| part | size (mm) | volume | PLA (solid) |", "|---|---|--:|--:|"]
    for n, m in printed.items():
        e = m.bounding_box.extents
        lines.append(f"| {n} | {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} | {m.volume / 1000:.1f} cm³ | {m.volume / 1000 * PLA_G_PER_CM3:.1f} g |")
    lines += ["", "_Values marked (MEASURE) in `hardware/params.py` and the .scad files must be confirmed on the real kit "
              "and parts before the final print._"]
    REPORT.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  -- {detail}" if not ok else "") for name, ok, detail in CHECKS))
    print(f"\n{n_pass}/{len(CHECKS)} passed. wrote {REPORT}")
    sys.exit(0 if n_fail == 0 else 1)


if __name__ == "__main__":
    main()
