"""
build_us_extender.py -- a thin slot-on extender that holds the HC-SR04 tilted up, on top of the printed us_head.

    python hardware/build_us_extender.py [--deg 15]

Why: the HC-SR04 sits about 10 cm above the floor and its beam is about +/-15 deg wide, so it hears the floor at the
same range in every direction (the "rings" in the start-up scans). Tilting the board back by about the beam's
half-width lifts the bottom of the beam off the floor.

How it fits: the bottom of the extender is a tongue shaped like the HC-SR04's board. It slides into the head's
1.9 mm board channel and the head's two snaps click over it, exactly as they do over the board. Its top is a new
1.9 mm channel the same width, tilted back by --deg:
  * the board stands on the tongue's top edge, its front-bottom edge where it is now (x = 28.0 from the spin axis),
    so nothing moves forward and the sensor's swept circle does not grow;
  * a low front lip on each side keeps the board's bottom edge in place. Its top is less than 2.5 mm above the top
    of the old channel, so the board goes in without stretching its wires;
  * a rib behind each edge of the board sets the angle. The board comes in from the front, leans back onto the ribs
    and drops about 2 mm, so the ribs do not change how high it must be lifted.
Clearances: 0.2 mm on each side of the tongue in the old channel (1.5 mm thick in 1.9), 0.15 mm on each side of the
board in the new channel (the same 1.9 mm as the head's), and at least 0.2 mm everywhere else.

It writes hardware/stl/us_extender_tilt<deg>.stl, printed upright (the tongue's bottom edge on the bed), and checks
the fit against the real meshes of the head, the rotor and the gantry (hardware/build/assembled/*.stl, which
build_stl.py makes from sensorbot.scad).
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

HW = Path(__file__).resolve().parent
ASM = HW / "build" / "assembled"
AXIS_X = 83.5

# ---- the head's board carrier, in the head's own frame (x along the beam from the spin axis), from sensorbot.scad ----
HC_PF, HC_PB = 28.0, 26.4            # the board's front and back faces
CH_X0, CH_X1 = 26.25, 28.15          # the 1.9 mm channel
CH_HW = 22.65                        # half the channel's width (the board is 45 wide)
HC_X0, HC_BK = 19.6, 2.5             # the back of the carrier, and its back plate
HC_LIP = 29.35                       # the front of the side posts
HC_IN, HC_W = 21.5, 24.5             # the side posts span |y| 21.5..24.5
Z_FLOOR, Z_SNAP, CAR_TOP = 91.0, 111.0, 114.0   # the channel's floor, the snaps' undersides, the top of the posts
SNAP_IN = 22.05                      # the snaps reach in to |y| = 22.05

# ---- the extender ----
T_TONGUE = 0.2       # each side of the tongue in the old channel
T_BOARD = 0.15       # each side of the board in the new channel (1.9 mm, the same as the head's)
GAP = 0.2            # everywhere else
LIP_RISE = 2.4       # the front lip's top, above the old channel's top (the wires allow less than 2.5)
LIP_T, RIB_T = 1.2, 1.6
RIB_V = 12.0         # how far up the board's back the ribs reach
SIDE_Y0 = 18.5       # the ribs stay outside the parts on the board's back (|y| <= 18)
CAN_Y = 21.2         # the lips stay outside the transducer cans (|y| <= 21)


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def to_manifold(m: trimesh.Trimesh) -> Manifold:
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_trimesh(m: Manifold) -> trimesh.Trimesh:
    g = m.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)


def load(name) -> Manifold:
    return to_manifold(trimesh.load(ASM / f"{name}.stl").apply_translation([-AXIS_X, 0, 0]))


class Board:
    """The board's own frame: u along the beam from its front face, v up the board from its bottom edge.
    head x = HC_PF + u cos(a) - v sin(a);  head z = zf + u sin(a) + v cos(a)."""

    def __init__(self, deg, zf):
        self.a, self.zf = math.radians(deg), zf

    def place(self, m: Manifold) -> Manifold:
        c, s = math.cos(self.a), math.sin(self.a)
        # local (u, y, v) is built as manifold (x, y, z)
        return m.transform([[c, 0, -s, HC_PF], [0, 1, 0, 0], [s, 0, c, self.zf]])

    def lbox(self, u0, u1, y0, y1, v0, v1):
        return self.place(box(u0, u1, y0, y1, v0, v1))

    def hcsr04(self):
        """The HC-SR04 as build_stl's b_hcsr04: board, cans, the parts on its back, the pins with jumper housings."""
        m = box(-1.6, 0, -22.5, 22.5, 0, 20) + box(-5.5, -1.6, -18, 18, 2, 18) + box(-2.1, 1.0, -5.1, 5.1, 20, 36.5)
        for sg in (1, -1):
            m += Manifold.cylinder(12.0, 8.0, 8.0, 64).rotate([0, 90, 0]).translate([0, sg * 13.0, 10.0])
        return self.place(m)


def head_keepout(g):
    """The head's carrier (side posts, back plate, snaps), grown by g. The extender stays out of it."""
    return (box(HC_X0 - g, HC_LIP + g, HC_IN - g, HC_W + g, 80, CAR_TOP + g)
            + box(HC_X0 - g, HC_LIP + g, -HC_W - g, -HC_IN + g, 80, CAR_TOP + g)
            + box(HC_X0 - g, HC_X0 + HC_BK + g, -HC_W - g, HC_W + g, 80, CAR_TOP + g))


def seat_height(deg):
    """The lowest board seat (its front-bottom edge) that keeps the board 0.3 clear of the head's carrier."""
    keep = head_keepout(0.3)
    lo, hi = 105.0, 125.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if (Board(deg, mid).hcsr04() ^ keep).volume() > 1e-6:
            lo = mid
        else:
            hi = mid
    return math.ceil(hi * 100) / 100


def build(deg):
    zf = seat_height(deg)
    b = Board(deg, zf)
    below_seat = b.lbox(-60, 60, -60, 60, -80, 0)              # everything under the board's bottom edge
    # the tongue: a board-shaped plate in the old channel; the snaps click over its shoulders at 110.85
    tongue = (box(CH_X0 + T_TONGUE, CH_X1 - T_TONGUE, -(CH_HW - T_TONGUE), CH_HW - T_TONGUE, Z_FLOOR, Z_SNAP - 0.15)
              + (box(CH_X0 + T_TONGUE, CH_X1 - T_TONGUE, -(SNAP_IN - 0.2), SNAP_IN - 0.2, Z_SNAP - 0.2, 140) ^ below_seat))
    # the two cradles: a rib behind the board's edge, a side wall, and a low lip in front, around a 1.9 mm channel
    lip_top = box(-60, 60, -60, 60, CAR_TOP + LIP_RISE, 200)
    cradles = Manifold()
    for sg in (1, -1):
        y0, y1 = sorted((sg * SIDE_Y0, sg * HC_W))
        c = b.lbox(-1.6 - T_BOARD - RIB_T, T_BOARD + LIP_T, y0, y1, -8, RIB_V)
        c -= b.lbox(-1.6 - T_BOARD, T_BOARD, -(22.5 + T_BOARD), 22.5 + T_BOARD, 0, 100)      # the new channel
        yc0, yc1 = sorted((0, sg * CAN_Y))
        c -= b.lbox(T_BOARD, 20, yc0, yc1, -20, 100)                                       # room for the cans
        c -= (b.lbox(T_BOARD, 20, -60, 60, -20, 100) ^ lip_top)                            # the lip stays low
        cradles += c
    ext = (tongue + (cradles - head_keepout(GAP))) ^ box(-60, 60, -60, 60, Z_FLOOR, 200)
    return ext, b, zf


def report(ext, b, zf, deg):
    ok = True

    def chk(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f"  [{'ok' if cond else 'FAIL'}] {name}: {detail}")

    et = to_trimesh(ext)
    board = b.hcsr04()
    head, rotor, gantry = load("us_head"), load("us_rotor"), load("us_gantry")
    print(f"tilt {deg} deg; the board's front-bottom edge at x {HC_PF}, z {zf:.2f}")
    parts = et.split(only_watertight=False)
    chk("one closed solid", et.is_watertight and len(parts) == 1, f"bodies {len(parts)}, volume {et.volume:.0f} mm3 "
        f"(about {et.volume * 1.24 / 1000:.1f} g of PLA), size {np.ptp(et.bounds, axis=0).round(1).tolist()} mm")
    chk("extender clear of the head", (ext ^ head).volume() < 0.05, f"overlap {(ext ^ head).volume():.3f} mm3")
    chk("board clear of the head", (board ^ head).volume() < 0.05, f"overlap {(board ^ head).volume():.3f} mm3")
    chk("board clear of the extender", (board ^ ext).volume() < 0.05, f"overlap {(board ^ ext).volume():.3f} mm3")
    v = ((ext + board) ^ rotor).volume()
    chk("clear of the rotor", v < 0.05, f"overlap {v:.3f} mm3")
    lip = et.vertices[(et.vertices[:, 0] > HC_PF) & (np.abs(et.vertices[:, 1]) > CAN_Y - 0.01), 2].max()
    chk("front lip under 2.5 above the old channel's top", lip - CAR_TOP < 2.5, f"{lip - CAR_TOP:.2f} mm")
    # the extender slides straight down into the channel (the snaps spring aside, so leave them out)
    snaps = box(HC_PB - 0.1, HC_PB + 1.7, SNAP_IN - 0.1, CH_HW + 0.1, Z_SNAP - 0.1, Z_SNAP + 1.5)
    snaps += snaps.mirror([0, 1, 0])
    worst = max(((ext.translate([0, 0, d]) ^ (head - snaps)).volume() for d in np.arange(0.5, 26, 0.5)))
    chk("extender slides straight down into the channel", worst < 0.05, f"worst overlap {worst:.3f} mm3")
    # the board: in from the front, over the lip, then down along the ribs
    a = math.radians(deg)
    up = np.array([-math.sin(a), 0, math.cos(a)])
    fwd = np.array([math.cos(a), 0, math.sin(a)])
    lift = (LIP_RISE + CAR_TOP - zf) / math.cos(a) + 0.3
    w1 = max(((board.translate(list(up * lift + fwd * f)) ^ ext).volume() for f in np.arange(0, 6.5, 0.5)))
    w2 = max(((board.translate(list(up * d)) ^ ext).volume() for d in np.arange(0, lift + 0.01, 0.25)))
    chk("board drops in over the lip", max(w1, w2) < 0.05, f"lifted {lift:.1f} mm along the slot; worst overlap {max(w1, w2):.3f} mm3")
    # where the board ends up
    c, s = math.cos(a), math.sin(a)
    print(f"  board's bottom edge {zf - 1.6 * s:.2f}..{zf:.2f} (was 91.0); beam centre {zf + 12 * s + 10 * c:.1f} mm high (was 101.0), {deg} deg up")
    print(f"  jumper-housing tops x {HC_PF - 2.1 * c - 36.5 * s:.1f}..{HC_PF + 1.0 * c - 36.5 * s:.1f}, "
          f"z {zf + 1.0 * s + 36.5 * c:.1f} (were x 25.9..29.0, z 127.5)")
    # the gantry arm is over the head; check the turning board against it at every head angle
    bt = to_trimesh(board)
    pts = np.vstack([bt.vertices, bt.sample(40000)])
    gt = to_trimesh(gantry)
    over = gt.vertices[np.hypot(gt.vertices[:, 0], gt.vertices[:, 1]) < 46, 2].min()
    hi = pts[:, 2].max()
    print(f"  NOTE the AS5600 gantry's arm is at z {over:.1f} over the head; the board+housings reach z {hi:.1f}"
          + (" -> they pass under it" if hi < over - 1 else " -> they reach the arm's height as the head turns"))
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--deg", type=float, default=15.0)
    args = ap.parse_args()
    ext, b, zf = build(args.deg)
    ok = report(ext, b, zf, args.deg)
    out = HW / "stl" / f"us_extender_tilt{args.deg:g}.stl"
    to_trimesh(ext.translate([0, 0, -Z_FLOOR])).export(out)          # printed upright, the tongue's bottom on the bed
    print(("all checks pass: " if ok else "CHECKS FAILED: ") + str(out))


if __name__ == "__main__":
    main()
