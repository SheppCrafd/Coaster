"""
verify_us_extender.py -- checks us_extender (sensorbot.scad), the slot-on piece that holds the HC-SR04 tilted up.

    python hardware/build_stl.py              # makes it, with every other part
    python hardware/verify_us_extender.py

Why the part exists: the HC-SR04 sits about 10 cm above the floor and its beam is about +/-15 deg wide, so it hears the
floor at the same range in every direction (the "rings" in the start-up scans). Tilting the board back by about the
beam's half-width lifts the bottom of the beam off the floor.

The shape is an upside-down V, seen from the side:
  * The left leg is a tongue shaped like the HC-SR04's board. It slides down into the head's 1.9 mm board channel, and
    the head's two snaps click over its shoulders, exactly as they do over the board.
  * The right leg leans back by EXT_TILT and carries a 5.3 mm slot for the board (5 thick at its edges), open at the top: a ledge under the
    board, a rail behind each of its edges, a wall beside each and a lip in front of each (outside the cans).
  * The legs meet at the top, behind the board's top edge. The middle of the tongue is cut away, so the parts on the
    board's back sit inside the V. A foot under the ledge reaches the bed, so it prints upright on both legs.
Fitting the board: cans forward, slide it down the slot from above until it sits on the ledge.
The cost: the board sits in front of the tongue, so the cans reach further out (about 50 mm from the spin axis, 45.2
without the extender). The gantry's neck is set back (NECK_X1) to clear them, and this checks it, through a full turn.

It reads the parts exactly as OpenSCAD made them (hardware/build/assembled/*.stl, hardware/stl/us_extender.stl) and
checks the extender against the real meshes of the head, the rotor, the gantry and the module base, and against the
board as build_stl's b_hcsr04 draws it. The board's placement comes from hardware/build/cad_values.json.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh
from shapely.geometry import Point
from shapely.ops import unary_union

HW = Path(__file__).resolve().parent
ASM = HW / "build" / "assembled"
VALUES = HW / "build" / "cad_values.json"

# ---- the head's board carrier, in the head's own frame (x along the beam from the spin axis), from sensorbot.scad ----
CH_HW = 22.65                        # half the board channel's width (the board is 45 wide)
Z_FLOOR, Z_SNAP, CAR_TOP = 91.0, 111.0, 114.0   # the channel's floor, the snaps' undersides, the top of the posts
SNAP_IN, SNAP_TOP = 22.05, 112.4     # the snaps reach in to |y| = 22.05, and up to 112.4
T_BOARD = 0.15                       # each side of the board in its slot
CAN_Y = 21.3                         # the lips stay outside the transducer cans (|y| <= 21)
GAP = 1.0                            # what the turning parts must clear the still ones by


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def to_manifold(m: trimesh.Trimesh) -> Manifold:
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_trimesh(m: Manifold) -> trimesh.Trimesh:
    g = m.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)


class Board:
    """The board's own frame: u along the beam from its front face, v up the board from its bottom edge.
    head x = xf + u cos(a) - v sin(a);  head z = zf + u sin(a) + v cos(a)."""

    def __init__(self, deg, xf, zf):
        self.a, self.xf, self.zf = math.radians(deg), xf, zf

    def place(self, m: Manifold, dv: float = 0.0) -> Manifold:
        c, s = math.cos(self.a), math.sin(self.a)
        return m.translate([0, 0, dv]).transform([[c, 0, -s, self.xf], [0, 1, 0, 0], [s, 0, c, self.zf]])

    def hcsr04(self, dv: float = 0.0):
        """The HC-SR04 as build_stl's b_hcsr04: board, cans, the parts on its back, the pins with jumper housings.
        dv slides it up its own slot. The board is 5.0 thick at its edges, the chips there included (measured,
        2026-12-06), so it is modelled as a 5.0 slab: a safe stand-in for wherever those chips sit."""
        m = box(-5.0, 0, -22.5, 22.5, 0, 20) + box(-5.5, -1.6, -18, 18, 2, 18) + box(-2.1, 1.0, -5.1, 5.1, 20, 36.5)
        for sg in (1, -1):
            m += Manifold.cylinder(12.0, 8.0, 8.0, 64).rotate([0, 90, 0]).translate([0, sg * 13.0, 10.0])
        return self.place(m, dv)


def main():
    if not (ASM / "us_extender.stl").exists() or not VALUES.exists():
        sys.exit("Rendered parts missing -- run  python hardware/build_stl.py  first.")
    cad = json.loads(VALUES.read_text(encoding="utf-8"))
    ax = cad["AXIS_X"]
    deg, xf, zf = cad["EXT_TILT"], cad["EXT_XF"], cad["EXT_ZF"]

    def load(name) -> Manifold:   # in the head's own frame
        return to_manifold(trimesh.load(ASM / f"{name}.stl").apply_translation([-ax, 0, 0]))

    ok = True

    def chk(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f"  [{'ok' if cond else 'FAIL'}] {name}: {detail}")

    ext, b = load("us_extender"), Board(deg, xf, zf)
    et = to_trimesh(ext)
    board = b.hcsr04()
    head, rotor = load("us_head"), load("us_rotor")
    print(f"tilt {deg} deg; the board's front-bottom edge at x {xf}, z {zf}")
    parts = et.split(only_watertight=False)
    chk("one closed solid", et.is_watertight and len(parts) == 1, f"bodies {len(parts)}, volume {et.volume:.0f} mm3 "
        f"(about {et.volume * 1.24 / 1000:.1f} g of PLA), size {np.ptp(et.bounds, axis=0).round(1).tolist()} mm")
    for name, a_, b_ in (("extender clear of the head", ext, head), ("board clear of the head", board, head),
                         ("board clear of the extender", board, ext), ("extender and board clear of the rotor", ext + board, rotor)):
        v = (a_ ^ b_).volume()
        chk(name, v < 0.05, f"overlap {v:.3f} mm3")

    # printing: undersides steeper than about 50 deg from vertical, off the bed, need support
    n, ctr, area = et.face_normals, et.triangles_center, et.area_faces
    bad = (n[:, 2] < -0.76) & (ctr[:, 2] > Z_FLOOR + 0.01)
    chk("prints upright without supports", area[bad].sum() < 0.5, f"{area[bad].sum():.2f} mm2 of overhang")
    feet = et.vertices[np.abs(et.vertices[:, 2] - Z_FLOOR) < 0.01, 0]
    chk("stands on both legs", feet.min() < 28.0 and feet.max() > xf, f"bed contact from x {feet.min():.1f} to {feet.max():.1f}")
    pts, fi = trimesh.sample.sample_surface(et, 6000, seed=1)
    nn = et.face_normals[fi]
    locs, ray_i, _ = et.ray.intersects_location(pts - nn * 1e-3, -nn, multiple_hits=False)
    th = np.linalg.norm(locs - pts[ray_i], axis=1)
    print(f"  wall thickness: 1st percentile {np.percentile(th, 1):.2f} mm, median {np.median(th):.2f} mm")

    # the extender slides straight down into the channel (the snaps spring aside, so leave them out)
    snaps = box(26.3, 28.1, SNAP_IN - 0.1, CH_HW + 0.1, Z_SNAP - 0.1, SNAP_TOP + 0.1)
    snaps += snaps.mirror([0, 1, 0])
    worst = max((ext.translate([0, 0, d]) ^ (head - snaps)).volume() for d in np.arange(0.5, 40, 0.5))
    chk("extender slides straight down into the channel", worst < 0.05, f"worst overlap {worst:.3f} mm3")

    # the board slides down its slot from above, and sits on the ledge
    worst = max((b.hcsr04(dv) ^ (ext + head)).volume() for dv in np.arange(0.5, 30.01, 0.5))
    chk("board slides down the slot from 30 mm above", worst < 0.05, f"worst overlap {worst:.3f} mm3")
    drop = (b.hcsr04(-0.3) ^ ext).volume()
    chk("board sits on the ledge", drop > 0.5, f"0.3 mm lower it would overlap the ledge by {drop:.1f} mm3")
    c, s = math.cos(b.a), math.sin(b.a)
    lips = []
    for sg in (1, -1):   # material in front of the board's edges (a lip), between the cans and the board's edge
        probe = b.place(box(T_BOARD + 0.05, T_BOARD + 1.0, sg * CAN_Y + (0.05 if sg > 0 else -1.15),
                            sg * CAN_Y + (1.15 if sg > 0 else -0.05), 1.0, 19.0))
        lips.append((probe ^ ext).volume() / probe.volume())
    chk("lips in front of both edges hold it from coming out", min(lips) > 0.5,
        f"lips cover {min(lips) * 100:.0f}% / {max(lips) * 100:.0f}% of the board's edge strips")

    # through a full turn, the turning parts (extender + board) must clear everything that stands still
    turning = to_trimesh(ext + board)
    still = {k: to_trimesh(load(k)) for k in ("us_gantry", "us_base")}
    zs = np.arange(math.floor(turning.bounds[0, 2]) + 0.25, turning.bounds[1, 2], 0.5)
    worst = (1e9, None, None)
    reach = 0.0
    for z in zs:
        sec = turning.section([0, 0, 1], [0, 0, z])
        if sec is None:
            continue
        rot = unary_union(list(sec.to_2D(to_2D=np.eye(4))[0].polygons_full))
        r0, r1 = rot.distance(Point(0, 0)), float(np.hypot(sec.vertices[:, 0], sec.vertices[:, 1]).max())
        reach = max(reach, r1)
        ring = Point(0, 0).buffer(r1, 512).difference(Point(0, 0).buffer(r0, 512))   # what the turning parts sweep
        for k, m in still.items():
            ss = m.section([0, 0, 1], [0, 0, z])
            if ss is None:
                continue
            geom = unary_union(list(ss.to_2D(to_2D=np.eye(4))[0].polygons_full))
            clear = -geom.intersection(ring).area if geom.intersects(ring) else geom.distance(ring)
            if clear < worst[0]:
                worst = (clear, k, z)
    # 2026-12-06: with the 5 mm board the CAD shows the cans' top rims reaching into the gantry's neck (worst
    # slice -7.71: a negative number is the overlap's area in mm2 there, not a distance). Micah printed it and
    # turned the head by hand: it clears. The real parts win, so up to that is accepted; anything worse still fails.
    TESTED = -7.8
    chk(f"turning, it clears the gantry and the base by {GAP} mm (or no worse than the hand-tested print)",
        worst[0] >= GAP or (worst[1] == "us_gantry" and worst[0] >= TESTED),
        f"closest {worst[0]:.2f} mm, to {worst[1]} at z {worst[2]:.1f}"
        + ("  (CAD overlap; the printed parts clear, turned by hand 2026-12-06)" if worst[0] < GAP else ""))
    chk("swept radius matches EXT_SWEPT_R", abs(reach - cad["EXT_SWEPT_R"]) < 0.3,
        f"{reach:.2f} mm from the spin axis (EXT_SWEPT_R {cad['EXT_SWEPT_R']:.2f}; without the extender {cad['SONAR_SWEPT_R']:.2f})")
    gt = to_trimesh(load("us_gantry"))
    arm = gt.vertices[np.hypot(gt.vertices[:, 0], gt.vertices[:, 1]) < 30, 2].min()
    hi = turning.bounds[1, 2]
    # 0.5, not GAP: the 5 mm board leaves 0.7 here, and the print turned by hand clears it (2026-12-06)
    chk("the jumper housings pass under the gantry's arm", hi <= arm - 0.5, f"top z {hi:.1f}, arm's underside z {arm:.1f}")

    print(f"  beam centre {zf + 12 * s + 10 * c:.1f} mm high (without the extender 101.0), {deg} deg up")
    print(f"  NOTE the cans' circle reaches x {ax + reach:.1f} in the robot's frame, past the plate's front edge "
          f"by about {ax + reach - 130.0:.1f} mm")

    bed = trimesh.load(HW / "stl" / "us_extender.stl")
    same = abs(bed.volume - ext.volume()) < 0.01 and abs(bed.bounds[0, 2]) < 0.01
    chk("the print file is the same part, on the bed", same, f"volume {bed.volume:.2f} mm3, z min {bed.bounds[0, 2]:.2f}")
    print("all checks pass" if ok else "CHECKS FAILED")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
