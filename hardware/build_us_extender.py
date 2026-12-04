"""
build_us_extender.py -- a thin slot-on extender that holds the HC-SR04 tilted up, on top of the printed us_head.

    python hardware/build_us_extender.py [--deg 15]

Why: the HC-SR04 sits about 10 cm above the floor and its beam is about +/-15 deg wide, so it hears the floor at the
same range in every direction (the "rings" in the start-up scans). Tilting the board back by about the beam's
half-width lifts the bottom of the beam off the floor.

How it fits:
  * The bottom is a tongue shaped like the HC-SR04's board. It slides down into the head's 1.9 mm board channel and
    the head's two snaps click over its shoulders, exactly as they do over the board.
  * On top is a new 1.9 mm channel, the same width, tilted back by --deg. The board stands on the tongue's top edge
    with its front-bottom edge where it is now (x = 28.0 from the spin axis), so nothing moves forward and the
    sensor's swept circle does not grow.
  * A low lip in front of the board's bottom edge: its top is 2.4 mm above the top of the old channel, so the board
    goes in without stretching its wires.
  * A rib behind each edge of the board sets the angle, and a springy post beside each edge (freed from the rib by
    a slit) has a small catch that holds the board's top. Fitting the board: set its bottom edge in behind the lip with the top leaning forward,
    then rotate the top back until both catches click.
Clearances: 0.2 mm each side of the tongue in the old channel (1.5 mm thick in 1.9), 0.15 mm each side of the board
in the new channel (the same 1.9 mm as the head's), and at least 0.2 mm from the head everywhere else.
Printing: upright, the tongue's bottom edge on the bed (use a brim: it stands on a 1.5 x 45 mm edge). Every
underside is at 45 deg or steeper, so it needs no supports, and the bed edge is chamfered 0.4 mm against
elephant's foot.

It writes hardware/stl/us_extender_tilt<deg>.stl and checks the fit against the real meshes of the head, the rotor
and the gantry (hardware/build/assembled/*.stl, which build_stl.py makes from sensorbot.scad).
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
HC_PF = 28.0                         # the board's front face
CH_X0, CH_X1 = 26.25, 28.15          # the 1.9 mm channel
CH_HW = 22.65                        # half the channel's width (the board is 45 wide)
HC_X0, HC_BK = 19.6, 2.5             # the back of the carrier, and its back plate
HC_LIP = 29.35                       # the front of the side posts
HC_IN, HC_W = 21.5, 24.5             # the side posts span |y| 21.5..24.5
Z_FLOOR, Z_SNAP, CAR_TOP = 91.0, 111.0, 114.0   # the channel's floor, the snaps' undersides, the top of the posts
SNAP_IN, SNAP_TOP = 22.05, 112.4     # the snaps reach in to |y| = 22.05, and up to 112.4

# ---- the extender ----
T_TONGUE = 0.2       # each side of the tongue in the old channel
T_BOARD = 0.15       # each side of the board in the new channel (1.9 mm, the same as the head's)
GAP = 0.2            # from the head everywhere else
LIP_RISE = 2.0       # the lip's top, above the old channel's top (the wires allow less than 2.5)
RIB_V0 = 4.5         # the ribs start this far up the board, so its bottom can swing back as it is rotated in
LIP_T, RIB_T = 1.2, 1.6
POST_V = 19.5        # how far up the board the ribs and posts reach (the board is 20 tall)
CATCH_V = (14.6, 19.2)   # the catches over the board's front face, near its top
CATCH_IN = 0.5       # how far each catch reaches in over the board's edge
SLIT, SLIT_V0 = 0.6, 3.0   # a slit between each post and its rib, so the post springs on its own
SIDE_Y0 = 18.5       # the ribs stay outside the parts on the board's back (|y| <= 18)
CAN_Y = HC_IN - GAP  # 21.3: the lips stay outside the transducer cans (|y| <= 21) and over the head's posts
FOOT = 0.4           # the chamfer on the bed edge
X_T0, X_T1 = CH_X0 + T_TONGUE, CH_X1 - T_TONGUE       # the tongue: 26.45..27.95
Y_T = CH_HW - T_TONGUE                                # 22.45
Y_NECK = SNAP_IN - 0.2                                # 21.85: past the snaps


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def to_manifold(m: trimesh.Trimesh) -> Manifold:
    return Manifold(Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def to_trimesh(m: Manifold) -> trimesh.Trimesh:
    g = m.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts), process=True)


def load(name) -> Manifold:
    return to_manifold(trimesh.load(ASM / f"{name}.stl").apply_translation([-AXIS_X, 0, 0]))


def frustum(x0, x1, y0, y1, z0, grow_y=True, h=60.0):
    """Everything above a rectangle at z0 that a 45-deg overhang can reach: prints without supports."""
    g = h if grow_y else 0.0
    return Manifold.hull(box(x0, x1, y0, y1, z0, z0 + 0.01) + box(x0 - h, x1 + h, y0 - g, y1 + g, z0 + h, z0 + h + 0.01))


class Board:
    """The board's own frame: u along the beam from its front face, v up the board from its bottom edge.
    head x = HC_PF + u cos(a) - v sin(a);  head z = zf + u sin(a) + v cos(a)."""

    def __init__(self, deg, zf):
        self.a, self.zf = math.radians(deg), zf

    def place(self, m: Manifold) -> Manifold:
        c, s = math.cos(self.a), math.sin(self.a)
        return m.transform([[c, 0, -s, HC_PF], [0, 1, 0, 0], [s, 0, c, self.zf]])     # local (u, y, v) as (x, y, z)

    def lbox(self, u0, u1, y0, y1, v0, v1):
        return self.place(box(u0, u1, y0, y1, v0, v1))

    def hcsr04(self):
        """The HC-SR04 as build_stl's b_hcsr04: board, cans, the parts on its back, the pins with jumper housings."""
        m = box(-1.6, 0, -22.5, 22.5, 0, 20) + box(-5.5, -1.6, -18, 18, 2, 18) + box(-2.1, 1.0, -5.1, 5.1, 20, 36.5)
        for sg in (1, -1):
            m += Manifold.cylinder(12.0, 8.0, 8.0, 64).rotate([0, 90, 0]).translate([0, sg * 13.0, 10.0])
        return self.place(m)


def head_keepout(g):
    """The head's carrier (side posts, back plate), grown by g. The extender stays out of it."""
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


def catches(b: Board, sg):
    """A catch on the post: a wedge over the board's front-face edge. Flat behind (it holds the board), sloped in
    front (the board pushes the post aside on its way back), and 45 deg underneath (it prints)."""
    t, v0, v1 = T_BOARD, CATCH_V[0], CATCH_V[1]
    yi, yo = sg * (22.5 - CATCH_IN), sg * (22.5 + T_BOARD + 0.3)
    pts = [(t, yo, v0), (t + 1.2, yo, v0), (t, yo, v1), (t + 1.2, yo, v1),
           (t, yi, v0 + 3 * CATCH_IN), (t + 0.3, yi, v0 + 3 * CATCH_IN), (t, yi, v1), (t + 0.3, yi, v1)]
    return b.place(Manifold.hull_points(pts))


def build(deg):
    zf = seat_height(deg)
    b = Board(deg, zf)
    below_seat = b.lbox(-60, 60, -60, 60, -80, 0)
    # the tongue: board-shaped, chamfered at the bed; the snaps click over its shoulders at 110.85
    tongue = (Manifold.hull(box(X_T0 + FOOT, X_T1 - FOOT, -Y_T + FOOT, Y_T - FOOT, Z_FLOOR, Z_FLOOR + 0.01)
                            + box(X_T0, X_T1, -Y_T, Y_T, Z_FLOOR + FOOT, Z_FLOOR + FOOT + 0.01))
              + box(X_T0, X_T1, -Y_T, Y_T, Z_FLOOR + FOOT, Z_SNAP - 0.15)
              + box(X_T0, X_T1, -Y_NECK, Y_NECK, Z_SNAP - 0.2, SNAP_TOP + 0.2)                  # the neck, past the snaps
              + Manifold.hull(box(X_T0, X_T1, -Y_NECK, Y_NECK, SNAP_TOP + 0.2, SNAP_TOP + 0.21)  # wide again above them,
                              + box(X_T0, X_T1, -Y_T, Y_T, SNAP_TOP + 0.8, SNAP_TOP + 0.81))     # by a 45-deg step
              + (box(X_T0, X_T1, -Y_T, Y_T, SNAP_TOP + 0.8, 140) ^ below_seat))
    # the cradles: seat, rib and post behind and beside each edge of the board, a lip in front, and the catches
    lip_top = box(-60, 60, -60, 60, CAR_TOP + LIP_RISE, 200)
    u_back, u_front = -1.6 - T_BOARD - RIB_T, T_BOARD + LIP_T
    cradles = Manifold()
    for sg in (1, -1):
        ys = lambda a, c: sorted((sg * a, sg * c))
        c = b.lbox(u_back, -1.6 - T_BOARD, *ys(SIDE_Y0, HC_W), RIB_V0, POST_V)                    # the rib
        c += b.lbox(u_back, u_front, *ys(SIDE_Y0, HC_W), -8, 0)                                  # the seat
        c += b.lbox(u_back, u_front, *ys(22.5 + T_BOARD, HC_W), -8, POST_V)                      # the post
        c += b.lbox(u_back, -1.6 - T_BOARD - 0.6, *ys(SIDE_Y0, HC_W), -8, RIB_V0 + 0.01)         # the rib's foot, set back,
        c += Manifold.hull(b.lbox(u_back, -1.6 - T_BOARD - 0.6, *ys(SIDE_Y0, HC_W), RIB_V0 - 1.5, RIB_V0)   # with a slope
                           + b.lbox(u_back, -1.6 - T_BOARD, *ys(SIDE_Y0, HC_W), RIB_V0, RIB_V0 + 0.01))  # up to the rib
        c += b.lbox(T_BOARD, u_front, *ys(CAN_Y, HC_W), -8, 20) - lip_top                        # the lip
        c -= b.lbox(-1.6 - T_BOARD, T_BOARD, -(22.5 + T_BOARD), 22.5 + T_BOARD, 0, 100)         # the new channel
        c -= b.lbox(u_back - 1, -1.6 - T_BOARD + 0.01, *ys(22.5 + T_BOARD - SLIT, 22.5 + T_BOARD + 0.01), SLIT_V0, 100)  # frees the post
        cradles += c + catches(b, sg)
    # only what prints without supports: 45-deg undersides from the tongue (below the head's post tops only
    # between the posts), and 45-deg undersides from the neck above the posts
    printable = (frustum(X_T0, X_T1, -CAN_Y, CAN_Y, 107.0, grow_y=False)
                 + frustum(X_T0, X_T1, -Y_T, Y_T, CAR_TOP + GAP))
    ext = tongue + ((cradles ^ printable) - head_keepout(GAP))
    return ext ^ box(-60, 60, -60, 60, Z_FLOOR, 200), b, zf


def lean(m: Manifold, b: Board, ddeg):
    """Lean the board's top forward by ddeg, pivoting on the lip's top edge (where its front face rests)."""
    pv = (CAR_TOP + LIP_RISE - b.zf) / math.cos(b.a) + 0.1          # the lip's top, up the board's front face
    px, pz = HC_PF - pv * math.sin(b.a), b.zf + pv * math.cos(b.a)
    a = math.radians(-ddeg)
    c, s = math.cos(a), math.sin(a)
    return m.transform([[c, 0, -s, px - px * c + pz * s], [0, 1, 0, 0], [s, 0, c, pz - px * s - pz * c]])


def report(ext, b, zf, deg):
    ok = True

    def chk(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f"  [{'ok' if cond else 'FAIL'}] {name}: {detail}")

    et = to_trimesh(ext)
    board = b.hcsr04()
    head, rotor = load("us_head"), load("us_rotor")
    print(f"tilt {deg} deg; the board's front-bottom edge at x {HC_PF}, z {zf:.2f}")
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
    # wall thickness: from points on the surface, straight in to the far side
    pts, fi = trimesh.sample.sample_surface(et, 6000, seed=1)
    nn = et.face_normals[fi]
    locs, ray_i, _ = et.ray.intersects_location(pts - nn * 1e-3, -nn, multiple_hits=False)
    th = np.linalg.norm(locs - pts[ray_i], axis=1)
    print(f"  wall thickness: 1st percentile {np.percentile(th, 1):.2f} mm, median {np.median(th):.2f} mm")
    lip = et.vertices[(et.vertices[:, 0] > HC_PF + 0.1) & (np.abs(et.vertices[:, 1]) > CAN_Y - 0.01)
                      & (np.abs(et.vertices[:, 1]) < 22.5) , 2].max()
    chk("lip under 2.5 above the old channel's top", lip - CAR_TOP < 2.5, f"{lip - CAR_TOP:.2f} mm")
    # the extender slides straight down into the channel (the snaps spring aside, so leave them out)
    snaps = box(26.3, 28.1, SNAP_IN - 0.1, CH_HW + 0.1, Z_SNAP - 0.1, SNAP_TOP + 0.1)
    snaps += snaps.mirror([0, 1, 0])
    worst = max((ext.translate([0, 0, d]) ^ (head - snaps)).volume() for d in np.arange(0.5, 26, 0.5))
    chk("extender slides straight down into the channel", worst < 0.05, f"worst overlap {worst:.3f} mm3")
    # fitting the board: lean it forward, in over the lip, down onto the seat, then rotate back into the catches
    cat = catches(b, 1) + catches(b, -1)
    body = ext - cat
    LEAN = 12.0
    leaned = lean(board, b, LEAN)
    chk("leaned forward, the board's top clears the catches", (leaned ^ ext).volume() < 0.05,
        f"at {LEAN:.0f} deg forward, overlap {(leaned ^ ext).volume():.3f} mm3")
    lift = CAR_TOP + LIP_RISE + 0.25 - to_trimesh(leaned).bounds[0, 2]
    path = [leaned.translate([f, 0, lift]) for f in np.arange(0, 3.5, 0.5)] +            [leaned.translate([0, 0, d]) for d in np.arange(0, lift + 0.01, 0.25)]
    w = max((p ^ ext).volume() for p in path)
    low = to_trimesh(path[0]).bounds[0, 2] - CAR_TOP
    chk("board goes in over the lip", w < 0.05 and low < 2.5,
        f"its bottom passes {low:.2f} above the old channel's top; overlap {w:.3f} mm3")
    snap_w, body_w, depth = 0.0, 0.0, 0.0
    for d in np.arange(LEAN, -0.01, -0.25):
        r = lean(board, b, d)
        snap_w = max(snap_w, (r ^ cat).volume())
        body_w = max(body_w, (r ^ body).volume())
        one = r ^ catches(b, 1)
        if one.volume() > 0:
            depth = max(depth, 22.5 - to_trimesh(one).bounds[0, 1])
    chk("rotating back, only the catches touch the board (they spring aside)", body_w < 0.05,
        f"overlap with the rest {body_w:.3f} mm3; each post springs out up to {depth:.2f} mm")
    L = (CATCH_V[0] + CATCH_V[1]) / 2 - SLIT_V0
    t, w = 2.0 - T_BOARD, T_BOARD + LIP_T + 1.6 + T_BOARD + RIB_T
    print(f"  each post: {t:.2f} x {w:.2f} mm, springs {depth:.2f} mm over {L:.1f} mm: strain {300 * depth * t / 2 / L**2:.2f}% "
          f"(PLA yields near 3%), about {3 * 3500 * w * t**3 / 12 * depth / L**3:.0f} N to push past")
    seated = (board ^ cat).volume()
    chk("seated, the catches hold the board's front with a gap", seated < 0.01, f"overlap {seated:.3f} mm3")
    # where the board ends up
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    print(f"  beam centre {zf + 12 * s + 10 * c:.1f} mm high (was 101.0), {deg} deg up")
    print(f"  jumper-housing tops x {HC_PF - 2.1 * c - 36.5 * s:.1f}..{HC_PF + 1.0 * c - 36.5 * s:.1f}, "
          f"z {zf + 1.0 * s + 36.5 * c:.1f} (were x 25.9..29.0, z 127.5)")
    gt = to_trimesh(load("us_gantry"))
    over = gt.vertices[np.hypot(gt.vertices[:, 0], gt.vertices[:, 1]) < 46, 2].min()
    hi = max(to_trimesh(board).bounds[1, 2], et.bounds[1, 2])
    print(f"  NOTE in the CAD the AS5600 gantry's arm is at z {over:.1f} over the head; the board+housings reach z {hi:.1f}"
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
