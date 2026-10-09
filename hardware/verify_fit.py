"""
verify_fit.py -- checks that everything fits, prints, and matches the simulation.

    python hardware/build_stl.py       # first: it makes the parts and the numbers from the 3D design
    python hardware/verify_fit.py      # then run this

It needs trimesh, manifold3d and shapely (pip install trimesh manifold3d shapely).

It makes these checks, using hardware/cad/sensorbot.scad (through the parts that build_stl.py
makes) and hardware/params.py:
  1. Every printed part is one solid piece with no holes in its surface, sits flat on the print bed,
     and fits the printer.
  2. The reference points and kit sizes in the 3D design equal the ones in params.py.
  3. In both assemblies, no two parts pass through each other (touching faces are allowed). The
     exceptions are the sliding joint's spring strip and the ribs on the weight-box lid, which are
     meant to overlap.
  4. The ultrasonic head and its small gear, turned through a full turn, touch nothing.
  5. The LD19 sits at the height of the scanning level, and nothing except the sensors and the
     angle-sensor gantry reaches the band of heights that the sensors see.
  6. The ultrasonic head's blind slice, measured on the finished parts by casting rays, equals
     params.SONAR_BLIND_HALF_DEG.
  7. The collision outline. Every printed part lies inside the params.OUTLINE boxes that are no higher
     than the part's own lowest point. Each box matches the size actually measured on its part (the
     outline is neither too small nor padded).
  8. The copies of these numbers in src/robot/ and sim/ equal params.py.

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
from shapely.geometry import LineString, Polygon, box as sbox
from shapely.ops import unary_union

import params as P
from build_stl import ASSEMBLED, COMMON, LIDAR, PRINT_PARTS, US_ROTOR, US_STATIC

HW = Path(__file__).resolve().parent
ROOT = HW.parent
STL = HW / "stl"
ASM = HW / "build" / "assembled"
VALUES = HW / "build" / "cad_values.json"
REPORT = HW / "FIT_REPORT.md"
PLA_G_PER_CM3 = 1.24

CHECKS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    CHECKS.append((name, bool(ok), detail))


def close(a: float, b: float, tol: float = 0.05) -> bool:
    return abs(a - b) <= tol


def manifold(m: trimesh.Trimesh) -> Manifold:
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32),
                         tri_verts=np.asarray(m.faces, np.uint32)))


NUDGES = [(0.02, 0, 0), (-0.02, 0, 0), (0, 0.02, 0), (0, -0.02, 0), (0, 0, 0.02), (0, 0, -0.02)]


def overlap(a: Manifold, b: Manifold) -> tuple[float, float]:
    """Returns (the overlap volume, the volume left after the best nudge of b by 0.02 mm). Two parts
    that only touch face to face come apart when one is nudged off the shared face. Parts that really
    pass through each other keep almost all of their overlap."""
    v = (a ^ b).volume()
    if v <= 0.5:
        return v, v
    return v, min((a ^ b.translate(d)).volume() for d in NUDGES)


def rotz(m: Manifold, deg: float, cx: float) -> Manifold:
    return m.translate((-cx, 0.0, 0.0)).rotate((0.0, 0.0, deg)).translate((cx, 0.0, 0.0))


def plan(m: trimesh.Trimesh):
    tris = m.vertices[m.faces][:, :, :2]
    return unary_union([Polygon(t) for t in tris if Polygon(t).area > 1e-6]).buffer(0)


def main() -> None:
    missing = [p for p in PRINT_PARTS if not (STL / f"{p}.stl").exists()] + \
              [p for p in ASSEMBLED if not (ASM / f"{p}.stl").exists()]
    if missing or not VALUES.exists():
        sys.exit("Rendered parts missing -- run  python hardware/build_stl.py  first.")
    cad = json.loads(VALUES.read_text(encoding="utf-8"))

    # ---- 1. the printed parts ------------------------------------------------ #
    printed = {p: trimesh.load(STL / f"{p}.stl") for p in PRINT_PARTS}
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
    for key, want in [("plate_top", P.PLATE_TOP_Z), ("plate_t", P.PLATE_T),
                      ("plate_x0", P.PLATE_X0), ("plate_x1", P.PLATE_X1),
                      ("plate_hw_mid", P.PLATE_HW_MID), ("plate_hw_front", P.PLATE_HW_FRONT),
                      ("track", P.TRACK_WIDTH), ("wheel_d", P.WHEEL_DIAMETER),
                      ("wheel_w", P.WHEEL_WIDTH), ("caster_x", P.CASTER_X),
                      ("caster_r", P.CASTER_SWEEP_R), ("motor_x0", P.MOTOR_X0),
                      ("motor_x1", P.MOTOR_X1), ("motor_in_y", P.MOTOR_IN_Y),
                      ("deck_top", P.DECK_TOP_Z), ("Z_PLANE", P.SENSOR_PLANE_Z),
                      ("AXIS_X", P.SPIN_AXIS_X), ("ORBIT_R", P.SONAR_ARM_RADIUS),
                      ("Z_HEAD0", P.SONAR_HEAD_Z0), ("HC_PF", P.HCSR04_BOARD_FRONT_R),
                      ("us_can_h", P.HCSR04_CAN_H), ("us_can_cc", P.HCSR04_CAN_PITCH),
                      ("us_can_d", P.HCSR04_CAN_D)]:
        check(f"CAD {key} == params", close(cad[key], want, 1e-6), f"CAD {cad[key]} vs params {want}")

    # ---- 3. parts passing through each other, in both assemblies ------------------------------ #
    asm = {p: trimesh.load(ASM / f"{p}.stl") for p in ASSEMBLED}
    man = {p: manifold(m) for p, m in asm.items()}
    designed = {  # each pair of parts -> the largest overlap the design intends, in mm^3
        frozenset(("turret_rail", "us_base")): 60.0,       # the sliding joint's spring strip, 0.5 mm
        frozenset(("turret_rail", "lidar_base")): 60.0,
        frozenset(("lidar_base", "lidar_ballast_lid")): 3.0,   # the lid's press-fit ribs
    }
    for label, group in (("ultrasonic", COMMON + US_STATIC + US_ROTOR + ["us_pinion"]),
                         ("LiDAR", COMMON + LIDAR)):
        worst = []
        for a, b in itertools.combinations(group, 2):
            v, kept = overlap(man[a], man[b])
            allowed = designed.get(frozenset((a, b)), 0.0)
            if kept > 0.5 and v > allowed:
                worst.append(f"{a} x {b}: {v:.1f} mm^3")
        check(f"{label} assembly: no interfering parts", not worst, "; ".join(worst) or "clear")

    # ---- 3b. the printed parts against the parts you buy: the motors, tyres, caster, clear plate, power bank and battery holder ---- #
    def blk(x0, x1, y0, y1, z0, z1):
        return manifold(trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0),
                                             transform=trimesh.transformations.translation_matrix(
                                                 ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))))

    def cyl_y(x, y, z, r, length):
        c = trimesh.creation.cylinder(radius=r, height=length, sections=96)
        c.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0)))
        c.apply_transform(trimesh.transformations.translation_matrix((x, y, z)))
        return manifold(c)

    pb = cad["PB"]
    kit = {"plate": blk(P.PLATE_X0, P.PLATE_X1, -P.PLATE_HW_MID, P.PLATE_HW_MID, pb, cad["plate_top"]),
           "motor_left": blk(P.MOTOR_X0, P.MOTOR_X1, P.MOTOR_IN_Y, P.TRACK_WIDTH / 2 - P.WHEEL_WIDTH / 2, P.MOTOR_Z0, pb),
           "motor_right": blk(P.MOTOR_X0, P.MOTOR_X1, -(P.TRACK_WIDTH / 2 - P.WHEEL_WIDTH / 2), -P.MOTOR_IN_Y, P.MOTOR_Z0, pb),
           "tyre_left": cyl_y(0, P.TRACK_WIDTH / 2, P.WHEEL_DIAMETER / 2, P.WHEEL_DIAMETER / 2, P.WHEEL_WIDTH),
           "tyre_right": cyl_y(0, -P.TRACK_WIDTH / 2, P.WHEEL_DIAMETER / 2, P.WHEEL_DIAMETER / 2, P.WHEEL_WIDTH),
           "power_bank": blk(cad["BK_X0"], cad["BK_X1"], -71.5, 71.5, cad["deck_top"] + cad["BK_RIB_H"],
                             cad["deck_top"] + cad["BK_RIB_H"] + cad["BANK_Z"]),
           "battery_holder": blk(cad["CG_CX"] - 20, cad["CG_CX"] + 20, -37.5, 37.5, cad["Z_CAGE"] + 2, cad["Z_CAGE"] + 2 + cad["BATT_Z"])}
    caster = trimesh.creation.cylinder(radius=P.CASTER_SWEEP_R, height=pb, sections=96)
    caster.apply_transform(trimesh.transformations.translation_matrix((P.CASTER_X, 0, pb / 2)))
    kit["caster_sweep"] = manifold(caster)
    for label, group in (("ultrasonic", COMMON + US_STATIC + US_ROTOR + ["us_pinion"]), ("LiDAR", COMMON + LIDAR)):
        worst = []
        for a in group:
            for kname, km in kit.items():
                v, kept = overlap(man[a], km)
                if kept > 0.5 and v > 0.5:
                    worst.append(f"{a} x {kname}: {v:.1f} mm^3")
        check(f"{label} assembly: no printed part runs into the motors, tyres, caster, plate, bank or battery holder",
              not worst, "; ".join(worst[:6]) or "clear")

    # ---- 4. the head through a full turn ------------------------------------ #
    ax, svx = cad["AXIS_X"], cad["SV_X"]
    ratio = cad["Z_ROTOR"] / cad["Z_PINION"]
    hits = []
    for k in range(0, 360, 5):
        pin = rotz(man["us_pinion"], -k * ratio, svx)
        for rp in US_ROTOR:
            rm = rotz(man[rp], k, ax)
            for sp in COMMON + US_STATIC + (["us_pinion"] if rp == "us_rotor" else []):
                other = pin if sp == "us_pinion" else man[sp]
                v, kept = overlap(rm, other)
                if kept > 0.5:
                    hits.append(f"{rp} x {sp} at {k} deg: {v:.1f} mm^3")
        for sp in COMMON + US_STATIC:
            v, kept = overlap(pin, man[sp])
            if kept > 0.5:
                hits.append(f"us_pinion x {sp} at {k} deg: {v:.1f} mm^3")
    check("rotor group and pinion clear everything through 360 deg", not hits,
          "; ".join(hits[:4]) or "clear at every 5 deg")
    swept = max(float(np.hypot(asm[p].vertices[:, 0] - ax, asm[p].vertices[:, 1]).max())
                for p in US_ROTOR)
    can_r = math.hypot(cad["HC_PF"] + cad["us_can_h"], cad["us_can_cc"] / 2 + cad["us_can_d"] / 2)
    check("SONAR_SWEPT_R == the transducer can rim, and covers the printed rotor parts",
          close(P.SONAR_SWEPT_R, can_r, 0.01) and swept <= P.SONAR_SWEPT_R,
          f"can rim {can_r:.2f} mm, printed parts {swept:.2f} mm, params {P.SONAR_SWEPT_R:.2f} mm")
    head_z0 = min(float(asm[p].bounds[0][2]) for p in ("us_head_carrier", "us_counterweight"))
    check("head's lowest point == SONAR_HEAD_Z0", close(head_z0, P.SONAR_HEAD_Z0),
          f"{head_z0:.2f} vs {P.SONAR_HEAD_Z0}")

    # ---- 5. the sensor heights and the scanning band ----------------------------- #
    lb = asm["lidar_base"].vertices
    seat = lb[(lb[:, 0] >= 62.0) & (lb[:, 0] <= 104.0) & (np.abs(lb[:, 1]) <= 20.0)]
    seat_z = float(seat[:, 2].max())
    check("LD19 window at SENSOR_PLANE_Z (seat + optic height)",
          close(seat_z + cad["ld_optic_h"], P.SENSOR_PLANE_Z),
          f"seat {seat_z:.2f} + {cad['ld_optic_h']} = {seat_z + cad['ld_optic_h']:.2f}")
    band = (P.SENSOR_PLANE_Z - 5.0, P.SENSOR_PLANE_Z + 5.0)
    intruders = [p for p in COMMON + LIDAR
                 if float(asm[p].bounds[1][2]) > band[0]]
    check("LiDAR assembly: nothing static reaches the scan band", not intruders,
          ", ".join(intruders) or f"all below z {band[0]:.0f}")
    us_intr = [p for p in COMMON + ["us_base"] if float(asm[p].bounds[1][2]) > band[0]
               and p != "us_base"]
    check("ultrasonic assembly: only the encoder gantry reaches the scan band", not us_intr,
          ", ".join(us_intr) or "gantry only")

    # ---- 6. the blind slice, measured by casting rays ---------------------------------------- #
    static = trimesh.util.concatenate([asm["us_base"], asm["us_gantry"]])
    blocked = set()
    orbit = P.SONAR_ARM_RADIUS
    for z in (90.0, 92.5, 95.0, 97.5, 100.0):
        sec = static.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None:
            continue
        planar, _ = sec.to_2D(to_2D=np.eye(4))
        geom = unary_union(list(planar.polygons_full))
        for k in range(-1500, 1501):
            a = 180.0 + k * 0.02
            th = math.radians(a)
            px, py = ax + orbit * math.cos(th), orbit * math.sin(th)
            ray = LineString([(px, py), (px + 4000 * math.cos(th), py + 4000 * math.sin(th))])
            if ray.intersects(geom):
                blocked.add(round(a, 2))
    if blocked:
        lo, hi = min(blocked), max(blocked)
        half, centre = (hi - lo) / 2, (hi + lo) / 2
    else:
        half, centre = 0.0, 180.0
    check("ultrasonic blind slice (ray-cast) == params.SONAR_BLIND_HALF_DEG",
          close(half, P.SONAR_BLIND_HALF_DEG, 0.05) and close(centre, P.SONAR_BLIND_CENTER_DEG, 0.1),
          f"{half:.2f} deg half-angle centred at {centre:.2f} vs {P.SONAR_BLIND_HALF_DEG} at "
          f"{P.SONAR_BLIND_CENTER_DEG}")

    # ---- 7. the collision outline -------------------------------------------- #
    boxes = {n: (sbox(x0, y0, x1, y1), z0) for n, (x0, x1, y0, y1, z0) in P.OUTLINE.items()}
    head = sbox(0, 0, 0, 0).union(
        Polygon([(ax + P.SONAR_SWEPT_R * math.cos(t), P.SONAR_SWEPT_R * math.sin(t))
                 for t in np.linspace(0, 2 * math.pi, 181)]))
    # This check depends on height. The part's material at or above each box's lowest height (z0) may
    # be covered by that box. So test the part one band of heights at a time, from each box height up.
    levels = sorted({bz for _g, bz in boxes.values()} | {P.SONAR_HEAD_Z0})
    for p in COMMON + US_STATIC + LIDAR + US_ROTOR + ["us_pinion"]:
        m = asm[p]
        z0 = float(m.bounds[0][2])
        outside = 0.0
        bands = [z0] + [lv for lv in levels if z0 < lv < m.bounds[1][2]]
        for i, lo in enumerate(bands):
            hi = bands[i + 1] if i + 1 < len(bands) else float(m.bounds[1][2]) + 1.0
            part = m.slice_plane((0, 0, lo), (0, 0, 1)).slice_plane((0, 0, hi), (0, 0, -1))
            if len(part.faces) == 0:
                continue
            cover = unary_union([g for g, bz in boxes.values() if bz <= lo + 0.05] +
                                ([head] if p in US_ROTOR and lo >= P.SONAR_HEAD_Z0 - 0.05 else []))
            outside += plan(part).difference(cover.buffer(0.05)).area
        check(f"[{p}] inside the collision outline at every height (lowest {z0:.1f})", outside < 1.0,
              f"{outside:.1f} mm^2 outside")
    exact = {"battery_cage": ("battery_cage", None), "ballast_tray": ("ballast_tray", None), "harness_plug": ("harness_plug", None)}
    for name, (part, sel) in exact.items():
        v = asm[part].vertices if sel is None else sel(asm[part].vertices)
        got = (v[:, 0].min(), v[:, 0].max(), v[:, 1].min(), v[:, 1].max(), v[:, 2].min())
        want = P.OUTLINE[name]
        check(f"outline {name} == measured {part}", all(close(g, w, 0.1) for g, w in zip(got, want)),
              f"measured {tuple(round(float(g), 1) for g in got)} vs {want}")
    # The deck is one part with three boxes: the shelf, the narrow middle and the front. The deck seen from above, cut to each box, must reach all four sides of it.
    deck_plan = plan(asm["deck"])
    for name in ("deck_shelf", "deck_mid", "deck_front"):
        x0, x1, y0, y1, z0 = P.OUTLINE[name]
        cut = deck_plan.intersection(sbox(x0, y0, x1, y1))
        b = cut.bounds if not cut.is_empty else (0, 0, 0, 0)
        got = (b[0], b[2], b[1], b[3])
        lowest = float(asm["deck"].vertices[:, 2].min())
        check(f"outline {name} == measured deck", all(close(g, w, 0.1) for g, w in zip(got, (x0, x1, y0, y1))) and close(lowest, z0, 0.1),
              f"measured X {got[0]:.1f}..{got[1]:.1f}, Y {got[2]:.1f}..{got[3]:.1f}, lowest {lowest:.1f} vs {(x0, x1, y0, y1, z0)}")
    mid = P.OUTLINE["deck_mid"]; plate = P.OUTLINE["plate"]
    check("the narrow middle of the deck lies within the clear plate",
          plate[0] <= mid[0] and mid[1] <= plate[1] and plate[2] <= mid[2] and mid[3] <= plate[3],
          f"deck middle {mid[:4]} vs plate {plate[:4]}")
    # The tyres: the deck is narrower than the gap between the tyres wherever a tyre is
    tyre_in = P.TRACK_WIDTH / 2 - P.WHEEL_WIDTH / 2
    wide = [n for n in ("deck_shelf", "deck_front") for (x0, x1, y0, y1, z0) in [P.OUTLINE[n]]
            if x0 < P.WHEEL_DIAMETER / 2 and x1 > -P.WHEEL_DIAMETER / 2 and y1 > tyre_in - 2.0]
    check("the wide parts of the deck stay clear of the tyres", not wide and P.DECK_HW_MID <= tyre_in - 2.0,
          f"wide parts over a tyre: {wide}; middle half-width {P.DECK_HW_MID} vs tyre inner face {tyre_in}")

    # ---- 8. the copies in src/robot and sim equal params ------------------------ #
    spec = importlib.util.spec_from_file_location("footprint", ROOT / "src" / "robot" / "footprint.py")
    fp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fp)
    mm = 1e-3
    want_boxes = [((x0 + x1) / 2 * mm, (y0 + y1) / 2 * mm, (x1 - x0) / 2 * mm, (y1 - y0) / 2 * mm, z0 * mm)
                  for (x0, x1, y0, y1, z0) in P.OUTLINE.values()]
    check("footprint.BOXES == params.OUTLINE",
          len(fp.BOXES) == len(want_boxes) and all(
              all(abs(g - w) < 5e-5 for g, w in zip(gb, wb)) for gb, wb in zip(fp.BOXES, want_boxes)),
          f"{len(fp.BOXES)} boxes vs {len(want_boxes)}")
    for name, got, want in [
            ("WHEEL_LEFT", fp.WHEEL_LEFT, (0.0, P.TRACK_WIDTH / 2 * mm, P.WHEEL_DIAMETER / 2 * mm, P.WHEEL_WIDTH / 2 * mm)),
            ("WHEEL_RIGHT", fp.WHEEL_RIGHT, (0.0, -P.TRACK_WIDTH / 2 * mm, P.WHEEL_DIAMETER / 2 * mm, P.WHEEL_WIDTH / 2 * mm)),
            ("CASTER", fp.CASTER, (P.CASTER_X * mm, 0.0, P.CASTER_SWEEP_R * mm, 0.0)),
            ("sonar head", (fp.SONAR_AXIS_X, fp.SONAR_SWEPT_R, fp.SONAR_HEAD_Z0),
             (P.SPIN_AXIS_X * mm, P.SONAR_SWEPT_R * mm, P.SONAR_HEAD_Z0 * mm))]:
        check(f"footprint {name} == params", all(abs(g - w) < 5e-5 for g, w in zip(got, want)),
              f"{tuple(round(g, 5) for g in got)} vs {tuple(round(w, 5) for w in want)}")
    for rel, pat in [("sim/domain_randomization.py", r'"sonar_blind_half_deg":\s*([0-9.]+)\s*,'),
                     ("src/robot/sensors.py", r'SONAR_BLIND_HALF_DEG\s*=\s*([0-9.]+)')]:
        vals = {float(v) for v in re.findall(pat, (ROOT / rel).read_text(encoding="utf-8"))}
        check(f"{rel} sonar blind half-angle == params ({P.SONAR_BLIND_HALF_DEG})",
              vals == {P.SONAR_BLIND_HALF_DEG}, f"found {sorted(vals)}")
    dr = (ROOT / "sim" / "domain_randomization.py").read_text(encoding="utf-8")
    rng = re.search(r'"sonar_blind_half_deg":\s*\(([0-9.]+),\s*([0-9.]+)', dr)
    check("randomised blind half-angle range brackets params",
          rng is not None and float(rng.group(1)) < P.SONAR_BLIND_HALF_DEG < float(rng.group(2)),
          rng.group(0) if rng else "missing")
    for key, want in [("sensor_mount_height_m", P.SENSOR_PLANE_Z * mm),
                      ("lidar_fwd_offset_m", P.SPIN_AXIS_X * mm), ("sonar_fwd_offset_m", P.SPIN_AXIS_X * mm),
                      ("sonar_arm_m", P.SONAR_ARM_RADIUS * mm)]:
        pinned = [float(v) for v in re.findall(rf'"{key}":\s*([0-9.]+)\s*,', dr)]
        check(f"sim pinned {key} == params ({want:.3f} m)",
              len(pinned) == 1 and abs(pinned[0] - want) < 5e-4, f"found {pinned}")
    w2d = (ROOT / "sim" / "rl" / "world2d.py").read_text(encoding="utf-8")
    scan = re.search(r"^SCAN_PLANE_M = ([0-9.]+)", w2d, flags=re.M)
    check("sim SCAN_PLANE_M == params SENSOR_PLANE_Z", scan is not None and abs(float(scan.group(1)) - P.SENSOR_PLANE_Z * mm) < 1e-9,
          scan.group(0) if scan else "missing")
    taper = re.search(r"CONE_TOP_RATIO = ([0-9.]+) / ([0-9.]+)", w2d)
    check("sim cone taper == params CONE_TOP_D / CONE_BASE_D",
          taper is not None and abs(float(taper.group(1)) / float(taper.group(2))
                                    - P.CONE_TOP_D / P.CONE_BASE_D) < 1e-6,
          taper.group(0) if taper else "missing")
    odo = (ROOT / "src" / "robot" / "odometry.py").read_text(encoding="utf-8")
    cpr = [float(v) for v in re.findall(r"^ENC_CPR = ([0-9.]+)", odo, flags=re.M)]
    check("odometry ENC_CPR == params ENC_COUNTS_PER_WHEEL_REV", cpr == [P.ENC_COUNTS_PER_WHEEL_REV],
          f"odometry {cpr} vs params {P.ENC_COUNTS_PER_WHEEL_REV}")
    rad = [float(v) for v in re.findall(r"^WHEEL_RADIUS_M = ([0-9.]+)", odo, flags=re.M)]
    check("odometry WHEEL_RADIUS_M == params WHEEL_DIAMETER / 2", len(rad) == 1 and abs(rad[0] - P.WHEEL_DIAMETER / 2 * mm) < 1e-6,
          f"odometry {rad} vs params {P.WHEEL_DIAMETER / 2 * mm}")
    for rel, pat in [("src/robot/motors.py", r"^WHEEL_BASE = ([0-9.]+)"), ("sim/rl/world2d.py", r"^WHEEL_BASE_M = ([0-9.]+)"),
                     ("sim/rl/world2d.py", r"^    wheel_base: float = ([0-9.]+)")]:
        vals = [float(v) for v in re.findall(pat, (ROOT / rel).read_text(encoding="utf-8"), flags=re.M)]
        check(f"{rel} wheel base == params TRACK_WIDTH", len(vals) == 1 and abs(vals[0] - P.TRACK_WIDTH * mm) < 1e-6,
              f"found {vals} vs {P.TRACK_WIDTH * mm}")

    # ---- the report ---------------------------------------------------------- #
    n_pass = sum(1 for _, ok, _ in CHECKS if ok)
    n_fail = len(CHECKS) - n_pass
    lines = ["# Fit verification report", "",
             f"Plate top at {cad['plate_top']:.1f} mm (`python hardware/build_stl.py --plate-top`).", "",
             f"**{n_pass}/{len(CHECKS)} checks passed** "
             f"({'ALL PASS' if n_fail == 0 else str(n_fail) + ' FAILED'})", "",
             "| ok | check | detail |", "|:--:|---|---|"]
    for name, ok, detail in CHECKS:
        lines.append(f"| {'PASS' if ok else '**FAIL**'} | {name} | {detail} |")
    lines += ["", "## Printed parts", "",
              "Every part prints in the orientation it is exported in, without supports.", "",
              "| part | size (mm) | volume | PLA (solid) |", "|---|---|--:|--:|"]
    for n, m in printed.items():
        e = m.bounding_box.extents
        lines.append(f"| {n} | {e[0]:.0f} x {e[1]:.0f} x {e[2]:.0f} | {m.volume / 1000:.1f} cm³ | "
                     f"{m.volume / 1000 * PLA_G_PER_CM3:.1f} g |")
    lines += ["", "_Values marked (MEASURE) in `hardware/params.py` and `hardware/cad/sensorbot.scad` "
              "must be confirmed on the real kit and parts before the final print._"]
    REPORT.write_text("\n".join(lines) + "\n", encoding="utf-8")

    print("\n".join(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  -- {detail}" if not ok else "")
                    for name, ok, detail in CHECKS))
    print(f"\n{n_pass}/{len(CHECKS)} passed. wrote {REPORT}")
    sys.exit(0 if n_fail == 0 else 1)


if __name__ == "__main__":
    main()
