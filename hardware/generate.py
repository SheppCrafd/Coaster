"""
generate.py -- build every printable STL from hardware/params.py.

    pip install trimesh manifold3d numpy-stl
    python hardware/generate.py            # writes hardware/stl/*.stl

Each part is modelled in a PRINTABLE local frame (z = 0 is the build plate, the
part sits flat, no overhangs steeper than ~45 deg). The assembly transform that
places each part on the robot lives in hardware/verify_fit.py.

Parts:
    deck.stl                  main plate: front sensor mount + Pi standoffs + ballast tray
    lidar_mast.stl            raises the LD19 so its scan plane is at SENSOR_PLANE_Z
    sonar_turret_base.stl     cradles the continuous servo + slip-ring stator + post bosses
    sonar_turret_rotor.stl    spinning arm: HC-SR04 at SENSOR_PLANE_Z + magnet crown
    sonar_encoder_post.stl    thin pillar holding the AS5600 over the rotor magnet
    battery_clip.stl          under-chassis 18650-holder cradle
    wall_corner_bracket.stl   ARENA accessory (not robot): tapes down, grips a
                              rolled-paper wall through a 90-deg corner turn
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh
from trimesh.transformations import translation_matrix as T

import params as P

STL_DIR = Path(__file__).parent / "stl"
_ENGINE = "manifold"


def _box(x, y, z, at=(0, 0, 0)):
    assert min(x, y, z) > 1e-6, f"degenerate box {(x, y, z)}"
    return trimesh.creation.box(extents=(x, y, z), transform=T(at))


def _cyl(d, h, at=(0, 0, 0), sections=64):
    return trimesh.creation.cylinder(radius=d / 2, height=h, sections=sections,
                                     transform=T(at))


def _obround(length, width, h, at=(0, 0, 0), axis="x"):
    """A slot: rectangle with semicircular ends, extruded in z."""
    r = width / 2
    run = max(length - width, 0.0)
    parts = [_box(run if axis == "x" else width,
                  width if axis == "x" else run, h, at)]
    for s in (-1, 1):
        off = (s * run / 2, 0, 0) if axis == "x" else (0, s * run / 2, 0)
        parts.append(_cyl(width, h, at=(at[0] + off[0], at[1] + off[1], at[2])))
    return trimesh.boolean.union(parts, engine=_ENGINE)


def _sub(base, cutters):
    return trimesh.boolean.difference([base, trimesh.boolean.union(cutters, engine=_ENGINE)],
                                      engine=_ENGINE)


def _add(parts):
    return trimesh.boolean.union(parts, engine=_ENGINE)


# --------------------------------------------------------------------------- #
# Aesthetic primitives -- LeRobot LeKiwi / SO-101 language: filleted outer
# vertical edges, chamfered top edges, no concave fillets, flat bottoms.
# --------------------------------------------------------------------------- #
def _rrect_pts(x, y, r, n_arc=10):
    """XY points around a rounded-rectangle outline (radius r on the 4 corners)."""
    r = max(min(r, x / 2 - 1e-3, y / 2 - 1e-3), 0.0)
    if r <= 0:
        return [(x / 2, y / 2), (x / 2, -y / 2), (-x / 2, -y / 2), (-x / 2, y / 2)]
    centres = [(x / 2 - r, y / 2 - r, 0.0),
               (x / 2 - r, -(y / 2 - r), -np.pi / 2),
               (-(x / 2 - r), -(y / 2 - r), np.pi),
               (-(x / 2 - r), y / 2 - r, np.pi / 2)]
    pts = []
    for ccx, ccy, a0 in centres:
        for k in range(n_arc + 1):
            a = a0 + (np.pi / 2) * k / n_arc
            pts.append((ccx + r * np.cos(a), ccy + r * np.sin(a)))
    return pts


def _rbox(x, y, z, at=(0, 0, 0), r=None, ch=None, chamfer_top=True):
    """Box with rounded outer vertical edges (r) and a chamfered top edge (ch)
    that wraps continuously around the rounded corners -- built as ONE convex
    hull of three stacked rounded-rect rings, so there is no pinwheel artefact
    where straight-edge bevels would otherwise meet.

    Bottom stays flat on the plate. Outer shell only -- keep plain `_box` for
    internal cutters, bores and mating faces. The shell is convex by
    construction; subtract features afterwards with `_sub`.
    """
    r = P.CORNER_R if r is None else r
    ch = P.CHAMFER if ch is None else ch
    ch = 0.0 if not chamfer_top else min(ch, x / 2 - r - 1e-3, y / 2 - r - 1e-3, z * 0.49)
    cx, cy, cz = at
    z0, z1 = cz - z / 2, cz + z / 2
    ring = _rrect_pts(x, y, r)
    top = _rrect_pts(x - 2 * ch, y - 2 * ch, max(r - ch, 0.4)) if ch > 0 else ring
    P3 = ([(cx + px, cy + py, z0) for px, py in ring] +          # sharp bottom on the plate
          [(cx + px, cy + py, z1 - ch) for px, py in ring] +     # start of the chamfer
          [(cx + px, cy + py, z1) for px, py in top])            # inset top face
    return trimesh.convex.convex_hull(np.asarray(P3, float))


def _dovetail(length, base_w, top_w, h, at=(0, 0, 0), axis="y"):
    """Trapezoidal-prism dovetail: base_w wide at z=at[2] (the mating face),
    narrowing to top_w at z=at[2]+h, extruded `length` along `axis`. base_w >
    top_w locks the joint against pulling straight off in z; it still slides
    freely along `axis`. Convex hull of 8 points, same trick as `_rbox` -- no
    boolean needed for the base shape. Cut a second one with `base_w`/`top_w`/
    `h` each grown by 2*DOVETAIL_CLEARANCE for the mating socket.
    """
    cx, cy, cz = at
    half = length / 2

    def face(w, z):
        if axis == "y":
            return [(cx - w / 2, cy - half, cz + z), (cx + w / 2, cy - half, cz + z),
                    (cx - w / 2, cy + half, cz + z), (cx + w / 2, cy + half, cz + z)]
        return [(cx - half, cy - w / 2, cz + z), (cx - half, cy + w / 2, cz + z),
                (cx + half, cy - w / 2, cz + z), (cx + half, cy + w / 2, cz + z)]

    pts = face(base_w, 0.0) + face(top_w, h)
    return trimesh.convex.convex_hull(np.asarray(pts, float))


def _frustum(r0, r1, h, at=(0, 0, 0), sections=48):
    """Truncated cone: convex hull of two circular rings, radius r0 at z=at[2]
    widening/narrowing to r1 at z=at[2]+h. Same construction as `_rbox`/
    `_dovetail` -- always a clean convex solid, no boolean needed for the
    base shape.
    """
    cx, cy, cz = at
    pts = []
    for r, z in ((r0, 0.0), (r1, h)):
        for k in range(sections):
            a = 2 * np.pi * k / sections
            pts.append((cx + r * np.cos(a), cy + r * np.sin(a), cz + z))
    return trimesh.convex.convex_hull(np.asarray(pts, float))


def _tri_prism(pts_xy, h, z0=0.0):
    """Vertical triangular prism: convex hull of a 3-point XY triangle at z0
    and z0+h. Same construction as `_frustum`/`_dovetail`. Used to gusset two
    perpendicular walls together along their full height -- a flat plate
    braced only at its ends flutters under nozzle motion / cooling airflow
    for anything tall and thin; a continuous diagonal web fixes that at
    every layer, not just a few point connections.
    """
    P3 = [(x, y, z0) for x, y in pts_xy] + [(x, y, z0 + h) for x, y in pts_xy]
    return trimesh.convex.convex_hull(np.asarray(P3, float))


def _bezel_cut(d, depth, at, box_wh=None):
    """A shallow lip recess around a seated component: a cutter slightly wider
    than the pocket, `depth` deep, opening at the surface. Add to a `cut` list.
    """
    if box_wh is not None:
        w, h = box_wh
        return _box(w + 2 * P.BEZEL_DEPTH, h + 2 * P.BEZEL_DEPTH, depth, at=at)
    return _cyl(d + 2 * P.BEZEL_DEPTH, depth, at=at)


def _square_holes(pitch_x, pitch_y, d, h, at=(0, 0, 0)):
    return [_cyl(d, h, at=(at[0] + sx * pitch_x / 2, at[1] + sy * pitch_y / 2, at[2]))
            for sx in (-1, 1) for sy in (-1, 1)]


# --------------------------------------------------------------------------- #
def _pi_holes():
    """Pi mount-hole XY positions, honouring PI_YAW (0 or 90)."""
    rx, ry = P.PI_HOLE_RECT_X, P.PI_HOLE_RECT_Y
    if abs(P.PI_YAW - 90.0) < 1e-6:
        rx, ry = ry, rx
    return [(P.PI_XY[0] + sx * rx / 2, P.PI_XY[1] + sy * ry / 2)
            for sx in (-1, 1) for sy in (-1, 1)]


def build_deck() -> trimesh.Trimesh:
    t = P.DECK_THICK
    dcx = P.DECK_CX                                  # deck-plate centre, ahead of the driven axle
    plate = _rbox(P.DECK_LEN_X, P.DECK_WID_Y, t, at=(dcx, 0, t / 2))
    add = [plate]

    # Pi standoff bosses
    for (x, y) in _pi_holes():
        add.append(_cyl(7.0, P.PI_STANDOFF_H, at=(x, y, t + P.PI_STANDOFF_H / 2)))

    # rear ballast tray -- open-top walled box moulded into the deck
    tx0, tx1, ty = P.BALLAST_TRAY_X0, P.BALLAST_TRAY_X1, P.BALLAST_TRAY_Y
    tw, th = 3.0, P.BALLAST_WALL_H
    tcx = (tx0 + tx1) / 2
    # NOTE: chamfering these via _rbox was tried and reverted -- the 4 tray
    # walls meet each other at their corners, and the chamfered convex hulls
    # didn't close cleanly there (deck came out NOT watertight). Plain boxes;
    # the tray's a small functional ballast bin, not a primary visible face.
    add += [
        _box(tx1 - tx0, tw, th, at=(tcx, +ty / 2 - tw / 2, t + th / 2)),
        _box(tx1 - tx0, tw, th, at=(tcx, -ty / 2 + tw / 2, t + th / 2)),
        _box(tw, ty, th, at=(tx0 + tw / 2, 0, t + th / 2)),
        _box(tw, ty, th, at=(tx1 - tw / 2, 0, t + th / 2)),
    ]
    # shared front sensor mount: a dovetail rail (module slides on along Y) --
    # base_w > top_w locks the joint against lifting straight off; the rail's
    # own material also doubles as the retention screw's boss (see cut below).
    add.append(_dovetail(P.DOVETAIL_LEN, P.DOVETAIL_BASE_W, P.DOVETAIL_TOP_W,
                         P.DOVETAIL_H, at=(P.FRONT_MOUNT_CENTER_X, 0, t)))
    body = _add(add)

    cut = []
    for (x, y) in P.FOOT_XY:
        cut.append(_obround(P.FOOT_SLOT_LEN, P.FOOT_SLOT_WID, t + 2, at=(x, y, t / 2)))
    # retention screw pilot -- through the rail's own material + the deck, so
    # the slid-on module can't walk off under vibration. Self-tapping M3:
    # DOVETAIL_SCREW_PILOT_D here (undersized, so it bites), the module's own
    # hole is the larger DOVETAIL_SCREW_D clearance size (see the mast/turret
    # builders) so the screw's head clamps the module down, not just itself.
    cut.append(_cyl(P.DOVETAIL_SCREW_PILOT_D, t + P.DOVETAIL_H + 2,
                    at=(P.FRONT_MOUNT_CENTER_X, 0, (t + P.DOVETAIL_H) / 2)))
    for (x, y) in _pi_holes():
        cut.append(_cyl(P.PI_HOLE_D, t + P.PI_STANDOFF_H + 2,
                        at=(x, y, (t + P.PI_STANDOFF_H) / 2)))
    # wiring pass-throughs: one under the sensor mount, one over the Pi, one at
    # the rear feeding the under-chassis L298N
    wp = [(P.FRONT_MOUNT_CENTER_X - 34, 26, 8),
          (P.PI_XY[0] + 22, 30, 9),
          (tx1 + 8, 20, 8)]
    for (wx, wl, ww) in wp:
        cut.append(_obround(wl, ww, t + 2, at=(wx, 0, t / 2)))

    # underside lightening -- a dense grid of blind pockets from the deck
    # UNDERSIDE, leaving a >=1.5 mm top skin and ~3 mm ribs. Only cells fully
    # clear of every hole / boss / wall / cutout keep-out survive.
    m = 3.0                                          # keep-out margin
    keepout = [
        (P.FRONT_MOUNT_CENTER_X - 22 - m, P.FRONT_MOUNT_CENTER_X + 22 + m, -22 - m, 22 + m),  # front sensor mount
        (P.BALLAST_TRAY_X0 - m, P.BALLAST_TRAY_X1 + m, -42 - m, 42 + m),                      # ballast tray
    ]
    for (wx, wl, ww) in wp:                          # wiring pass-throughs
        keepout.append((wx - wl / 2 - m, wx + wl / 2 + m, -ww / 2 - m, ww / 2 + m))
    for (fx, fy) in P.FOOT_XY:                       # 4 foot slots
        keepout.append((fx - 15, fx + 15, fy - 6, fy + 6))
    for (hx, hy) in _pi_holes():                     # 4 Pi standoff bosses only
        keepout.append((hx - 8, hx + 8, hy - 8, hy + 8))

    cell, pitch, depth = 8.0, 11.0, t - 1.5   # 8mm bridge span -- prints clean unsupported
    nx = int((P.DECK_LEN_X - 16) // pitch)
    ny = int((P.DECK_WID_Y - 16) // pitch)
    for ix in range(-(nx // 2), nx // 2 + 1):
        for iy in range(-(ny // 2), ny // 2 + 1):
            cx, cy = dcx + ix * pitch, iy * pitch
            x0, x1, y0, y1 = cx - cell / 2, cx + cell / 2, cy - cell / 2, cy + cell / 2
            if any(x1 > kx0 and x0 < kx1 and y1 > ky0 and y0 < ky1
                   for kx0, kx1, ky0, ky1 in keepout):
                continue
            cut.append(_box(cell, cell, depth + 1, at=(cx, cy, (depth + 1) / 2 - 0.5)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_lidar_mast() -> trimesh.Trimesh:
    H = P.LIDAR_MAST_HEIGHT           # 22 mm: deck top -> LiDAR base
    outer_x = max(P.LIDAR_HOLE_SPAN_FWD + 16, 44.0)
    outer_y = max(P.LIDAR_HOLE_SPAN_LAT + 12, 58.0)
    wall = 4.0
    shell = _rbox(outer_x, outer_y, H, at=(0, 0, H / 2))
    # the hollow interior's TOP PLATE is a roof over the whole cavity -- with
    # only one rib, that was a ~36mm unsupported bridge (11% of the part's
    # area, the mast's original worst offender). Cut the cavity as SEPARATE
    # pockets with ribs left as the UNCUT material between them (the same
    # pattern the deck's underside lightening uses), rather than hollowing
    # one big cavity and unioning ribs back in -- that "hollow then re-add"
    # order is a genuine manifold3d robustness problem: tightening the rib
    # spacing that way (tested at 5 and 6 ribs) reliably produced multi-cm^3
    # disconnected phantom chunks, silently dropped by the stray-fragment
    # safeguard -- up to 15% of the part's volume. Cutting pockets directly
    # has none of that failure mode and lets the bays go tighter.
    inner_x, inner_y = outer_x - 2 * wall, outer_y - 2 * wall
    pocket_w, rib_w = 6.0, 3.0                     # ~6mm bridge span, 3mm rib between pockets
    n_pockets = max(int(inner_y // (pocket_w + rib_w)), 1)
    pitch = inner_y / n_pockets
    pocket_ys = [-inner_y / 2 + pitch * (i + 0.5) for i in range(n_pockets)]
    cavity_cuts = [_box(inner_x, pitch - rib_w, H - 2 * wall, at=(0, py, H / 2)) for py in pocket_ys]
    body = _sub(shell, cavity_cuts)

    cut = []
    # side windows (+Y / -Y walls) -- lighten + LeRobot-style vent look. Split
    # into two slots with a centre mullion so no single bridge over the
    # window's roof exceeds ~10mm (one full-width 26mm cut sagged badly).
    win_w = outer_x - 22
    slot_w = (win_w - 4.0) / 2          # 4mm mullion between the two slots
    for sy in (-1, 1):
        for sx in (-1, 1):
            cut.append(_box(slot_w, wall + 2, H - 12,
                            at=(-4.0 + sx * (slot_w / 2 + 2.0), sy * (outer_y / 2 - wall / 2), H / 2)))
    # front sensor mount: dovetail socket in the base, slides onto the deck's
    # rail (open at both +/-Y ends so it can slide on/off), + one retention
    # screw clearance hole through the socket floor into the deck's pilot.
    cut.append(_dovetail(P.DOVETAIL_LEN + 4.0, P.DOVETAIL_BASE_W + 2 * P.DOVETAIL_CLEARANCE,
                         P.DOVETAIL_TOP_W + 2 * P.DOVETAIL_CLEARANCE,
                         P.DOVETAIL_H + P.DOVETAIL_CLEARANCE, at=(0, 0, 0)))
    cut.append(_cyl(P.DOVETAIL_SCREW_D, wall + 2, at=(0, 0, wall / 2)))
    # LD19's 3 mounting holes in the top platform (robot frame, +X forward)
    for (hx, hy) in P.LIDAR_HOLES_XY:
        cut.append(_cyl(P.LIDAR_MOUNT_HOLE_D, wall + 2, at=(hx, hy, H - wall / 2)))
    # central clearance for the module's rotor boss / downward features
    cut.append(_cyl(22.0, wall + 2, at=(0, 0, H - wall / 2)))
    # bezel lip so the LD19 reads as seated, not just dropped on a slab
    cut.append(_bezel_cut(22.0, P.BEZEL_DEPTH, at=(0, 0, H - P.BEZEL_DEPTH / 2)))
    # rear (-X) cable slot through the top plate and the rear wall. Used to
    # run the full outer_x length (~48mm) -- a genuine, visible floating
    # cantilever: the roof strips flanking a slot that long had nothing
    # under them for nearly the part's whole length, way past what the rib
    # grid (spaced for ~10mm bays) was ever sized to bridge. A wire pass-
    # through doesn't need to be that long; 18mm from the rear wall inward
    # is plenty and keeps every remaining roof strip within normal bay span.
    #
    # Offset off the centreline (Y=0), not on it: the REAR of LD19's 3
    # mounting holes is at (-LIDAR_HOLE_SPAN_FWD/2, 0) -- dead centre of
    # where a Y=0 slot sits -- so a centred slot removed the only material
    # that hole had to cut into, silently leaving the LD19's third screw
    # with nothing to bite (found by directly ray-casting the mesh; no
    # checker here catches a specific real hole missing its material).
    # slot_yoff clears the hole (radius LIDAR_MOUNT_HOLE_D/2) with margin;
    # the wall pass-through moves with it so the wire path stays straight.
    slot_len = 18.0
    slot_yoff = 10.0
    cut.append(_obround(slot_len, 9.0, wall + 2,
                        at=(-outer_x / 2 + wall + slot_len / 2, slot_yoff, H - wall / 2), axis="x"))
    cut.append(_box(wall + 2, 10.0, 11.0, at=(-outer_x / 2 + wall / 2, slot_yoff, H - 5.5)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_sonar_turret_base() -> trimesh.Trimesh:
    """
    Bolts to the shared front mount. Cradles the continuous-rotation servo
    (shaft up), a shelf clamps the slip-ring stator concentric with the shaft,
    and two rear bosses take `sonar_encoder_post`. Local +X points toward the
    robot; the post sits rearward so it occludes only a thin arc of the
    HC-SR04's spin.
    """
    base_t = 4.0
    wall_h = P.CRSERVO_FLANGE_FROM_BASE
    wall = 3.0
    inner_w = P.CRSERVO_BODY_W + 1.0    # was +0.6 -- too tight for FDM slip fit
    inner_l = P.CRSERVO_BODY_L + 1.0    # was +0.6
    outer_w = max(inner_w + 2 * wall + 10.0, 40.0)
    post_x = P.POST_R                                        # encoder-post foot (rearward)
    plate_x0, plate_x1 = post_x - 8.0, inner_l / 2 + 12.0

    lid_z = base_t + wall_h + 1.5
    total_h = lid_z + 1.5                                     # base -> top of the 3mm lid
    # thin base plate spans the FULL footprint (servo cradle -> rear post
    # bosses), same as before
    base = _rbox(plate_x1 - plate_x0, outer_w, base_t,
                 at=((plate_x0 + plate_x1) / 2, 0, base_t / 2))
    # the servo cradle (walls+lid) is ONE filleted/chamfered shell over just
    # that zone -- like lidar_mast's -- instead of separate sharp-cornered
    # wall boxes + a separate flat lid, which was the one visibly blocky
    # feature next to everything else's polished language, and whose thin
    # inset walls used to leave the lid overhanging with nothing below.
    cradle_w = inner_l + 12.0                                # matches the old lid footprint
    cradle = _rbox(cradle_w, outer_w, total_h, at=(0, 0, total_h / 2))
    # two encoder-post bosses at the rear foot
    bosses = [_cyl(8.0, 10.0, at=(post_x, s * 10.0, base_t + 5.0)) for s in (-1, 1)]
    body = _add([base, cradle, *bosses])

    cut = []
    # front sensor mount: dovetail socket, same interface as lidar_mast --
    # slides onto the deck's rail, one retention screw through the floor.
    cut.append(_dovetail(P.DOVETAIL_LEN + 4.0, P.DOVETAIL_BASE_W + 2 * P.DOVETAIL_CLEARANCE,
                         P.DOVETAIL_TOP_W + 2 * P.DOVETAIL_CLEARANCE,
                         P.DOVETAIL_H + P.DOVETAIL_CLEARANCE, at=(0, 0, 0)))
    cut.append(_cyl(P.DOVETAIL_SCREW_D, base_t + 4, at=(0, 0, base_t / 2)))
    cut.append(_box(inner_l, inner_w, wall_h + 6, at=(0, 0, base_t + wall_h / 2 + 3)))  # servo pocket
    for s in (-1, 1):                                                                  # flange pilots
        cut.append(_cyl(P.CRSERVO_FLANGE_HOLE_D, wall_h + 8,
                        at=(s * P.CRSERVO_FLANGE_HOLE_PITCH / 2, 0, base_t + wall_h / 2)))
    cut.append(_cyl(P.SLIPRING_BODY_D + 1.2, 8.0, at=(0, 0, lid_z)))                   # slip-ring bore (was +0.8)
    cut.append(_bezel_cut(P.SLIPRING_BODY_D + 1.2, P.BEZEL_DEPTH,                       # slip-ring bezel
                          at=(0, 0, lid_z + 1.5 - P.BEZEL_DEPTH / 2)))
    for s in (-1, 1):                                                                  # encoder-post M3
        cut.append(_cyl(P.FRONT_MOUNT_BOLT_D, 14.0, at=(post_x, s * 10.0, base_t + 4.0)))
    # (bug fix) was `-plate_x0 * 0 + leg_x + 3` -- the plate_x0 term always
    # evaluated to zero (dead arithmetic, no geometry change); simplified to
    # what it already computed.
    cut.append(_box(8.0, 6.0, 10.0, at=(post_x + 3, 0, base_t + wall_h - 4)))  # cable notch
    # base-plate underside lightening (clear rear + forward zones + the new spar).
    # Split each pocket into narrower strips with a centre rib -- one 24 x 30mm
    # blind pocket bridges 24mm unsupported, which sagged; ~9mm strips don't.
    for (px_c, wx, wy) in ((-40.0, 24.0, 30.0), (16.0, 10.0, 30.0), (post_x + 20.0, 16.0, 26.0)):
        n_strips = max(int(wx // 7), 1)
        strip_w = (wx - 2.0 * (n_strips - 1)) / n_strips   # 2mm rib between strips
        for i in range(n_strips):
            sx = px_c + (i - (n_strips - 1) / 2) * (strip_w + 2.0)
            cut.append(_box(strip_w, wy, base_t - 1.5, at=(sx, 0, (base_t - 1.5) / 2 - 0.5)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_sonar_turret_rotor() -> trimesh.Trimesh:
    """
    Presses onto the CR-servo horn, rides in the slip-ring rotor. A radial arm
    carries the HC-SR04 so the acoustic axis sits at SENSOR_PLANE_Z; a magnet
    pocket in the crown faces up at the AS5600 on the post. A SOLID
    counterweight mirrors the sensor arm on -X so the assembly is balanced
    about the spin axis, and a thrust-bearing ring on the underside rides on
    the turret base's lid -- the old design hung the whole spinning arm off
    the servo horn alone (a "hook"), with a light electrical slip-ring
    coupling as the only other contact; this gives it real support from
    below, not just from the horn.

    Local z = 0 is now the BEARING RING's underside (the true print bed /
    lid-contact face) -- ROTOR_BEARING_DROP below the old horn-interface
    reference, which every internal offset below is still measured from
    (P.ROTOR_MESH_BASE_Z is the assembly placement that puts the horn back
    at its original, already-tuned ROTOR_HUB_Z; see params.py).
    """
    hub_r = 11.0
    crown_z = P.ROTOR_TOP_Z - P.ROTOR_HUB_Z                     # magnet crown, local (old frame)
    arm_z = P.SONAR_ARM_RISE                                    # HC-SR04 axis, local (old frame)
    R = P.SONAR_ARM_RADIUS
    drop = P.ROTOR_BEARING_DROP

    # hub: straight cylinder with a small chamfered top rim (frustum cap) --
    # the bottom stays a plain straight cylinder on purpose, flush with the
    # bearing ring added below (chamfering that joint would reintroduce a
    # step in what's meant to be one continuous bearing surface).
    hub_bevel = 1.2
    hub = _add([_cyl(2 * hub_r, crown_z - hub_bevel, at=(0, 0, (crown_z - hub_bevel) / 2)),
               _frustum(hub_r, hub_r - hub_bevel, hub_bevel, at=(0, 0, crown_z - hub_bevel))])
    ring_lip = _cyl(P.SLIPRING_FLANGE_D + 3.0, 4.0, at=(0, 0, 2.0))   # engages slip-ring rotor
    # radial arm out along +X to the sensor
    arm = _rbox(R + 10.0, 16.0, 10.0, at=((R + 10.0) / 2, 0, arm_z))
    # head is a CRADLE, not a sealed box: it only rises from the head's own
    # bottom face up to `arm_z` (the transducer bore's own centreline). A
    # separate build_sonar_rotor_cap() closes the other half after the
    # HC-SR04 is dropped in from above -- see that function's docstring for
    # why (the sealed one-piece version had no opening big enough to pass
    # the board through, only the two small round transducer holes).
    head_bottom_z = arm_z - P.SONAR_HEAD_H / 2
    head = _rbox(10.0, P.HCSR04_CAN_PITCH + P.HCSR04_CAN_D + 12.0,
                 P.SONAR_HEAD_H / 2, at=(R + 3.0, 0, (head_bottom_z + arm_z) / 2))
    # counterweight: mirrors the arm+head on -X, SOLID (no I-beam pockets, no
    # PCB/transducer cavities) -- the extra plastic mass roughly offsets the
    # real HC-SR04 module + wiring that only the +X side carries. If it still
    # runs out of balance in practice, that's a known, expected tuning step:
    # add a washer or a strip of tape to whichever side is light, same as
    # balancing any small rotor -- there's no way to know the exact real
    # module weight from here.
    cw_arm = _rbox(R + 10.0, 16.0, 10.0, at=(-(R + 10.0) / 2, 0, arm_z))
    cw_head = _rbox(10.0, P.HCSR04_CAN_PITCH + P.HCSR04_CAN_D + 12.0,
                    P.SONAR_HEAD_H, at=(-(R + 3.0), 0, arm_z))
    # support ribs under the arm/head AND the counterweight, at the transducer
    # centrelines (+X) / the mirrored positions (-X). Built from the NEW bed
    # (local z = -drop, i.e. z=0 after the shift below) up to each arm's
    # underside -- flush with the bed is inherently self-supporting, no
    # incline to get right. This was the single worst overhang in the whole
    # part before (18.7% of its area); building supports for the new
    # counterweight the same way from the start keeps it that way.
    arm_bottom = arm_z - 5.0                       # arm is 10mm tall, centred at arm_z
    rib_h = arm_bottom + drop                      # new-bed -> arm underside
    rib_cz = (arm_bottom - drop) / 2                # centre z, old frame
    ribs = [_box(R + 10.0 - hub_r, 6.0, rib_h, at=((hub_r + R + 10.0) / 2, s * (P.HCSR04_CAN_PITCH / 2), rib_cz))
            for s in (-1, 1)]
    cw_ribs = [_box(R + 10.0 - hub_r, 6.0, rib_h, at=(-(hub_r + R + 10.0) / 2, s * (P.HCSR04_CAN_PITCH / 2), rib_cz))
              for s in (-1, 1)]
    body = _add([hub, ring_lip, arm, head, cw_arm, cw_head, *ribs, *cw_ribs])

    cut = []
    # I-beam the arm: a shallow pocket in each side face, web left in the
    # middle. +X (sensor) side only -- the counterweight stays solid.
    for s in (-1, 1):
        cut.append(_box(R - 4.0, 4.0, 4.0, at=((R - 4.0) / 2 + 6.0, s * 6.0, arm_z)))
    # horn capture (single-arm) + centre screw
    cut.append(_box(5.2, 24.0, 2.6, at=(0, 0, 1.3)))
    cut.append(_cyl(5.5, 8.0, at=(0, 0, 4.0)))
    # magnet pocket in the crown, opening UP toward the encoder post
    cut.append(_cyl(P.MAGNET_D, P.MAGNET_H + 0.3, at=(0, 0, crown_z - P.MAGNET_H / 2)))
    # transducer bores through the +X face of the head, axis along X.
    # A real HC-SR04's two transducer cans always face AWAY from its 4-pin
    # header (opposite ends of the board -- see HCSR04_HEADER_H's comment).
    # So the cans must be the OUTERMOST feature (facing the room, at the
    # tip) and the PCB body + header must sit INNERMOST (facing the hub) --
    # previously this was backwards (header outward, cans inward), which
    # pointed the sensing face at the counterweight instead of the room.
    rotY = trimesh.transformations.rotation_matrix(np.pi / 2, (0, 1, 0))
    for s in (-1, 1):
        cut.append(trimesh.creation.cylinder(
            radius=P.HCSR04_CAN_D / 2 + 0.4, height=14.0, sections=48,   # was +0.25 -- snug for a press-fit can
            transform=T((R + 7.0, s * P.HCSR04_CAN_PITCH / 2, arm_z)) @ rotY))
    cut.append(_box(2.4, P.HCSR04_PCB_L + 1.6, P.HCSR04_PCB_W + 1.6, at=(R + 3.0, 0, arm_z)))
    # header pocket's top is pulled up to reach `arm_z` (the cradle's own new
    # top face / parting line) instead of stopping partway up -- otherwise
    # the solid roof left above it would block the header end of the rigid
    # board+header assembly from descending straight down with the rest of
    # the module during assembly.
    header_bottom_z = arm_z - P.HCSR04_CAN_D / 2 - 2.0 - (P.HCSR04_HEADER_H + 2) / 2
    cut.append(_box(6.0, 16.0, arm_z - header_bottom_z,
                    at=(R - 3.0, 0, (header_bottom_z + arm_z) / 2)))
    result = _sub(body, cut)
    # 2 alignment pegs on the cradle's new (flat, open) top face, diagonal
    # corners of the head footprint -- build_sonar_rotor_cap() has the
    # matching pilot holes on its underside. Same plain peg/hole convention
    # used for the encoder-post bosses elsewhere in this file (no dovetail --
    # this is a fixed cap, not a sliding joint).
    for sx, sy in ((-1, 1), (1, -1)):
        result = _add([result, _cyl(P.ROTOR_CAP_PEG_D, P.ROTOR_CAP_PEG_H,
                                    at=(R + 3.0 + sx * 3.0, sy * 20.0,
                                        arm_z + P.ROTOR_CAP_PEG_H / 2))])

    # shift the whole rotor UP by `drop` so local z=0 becomes the bearing
    # ring's underside (the new print bed / lid-contact face) instead of the
    # old horn-interface reference, then add the ring itself -- one
    # continuous cylinder with the hub (same diameter), so there's no printed
    # step or overhang at the join, just a taller straight column.
    result.apply_translation((0, 0, drop))
    bearing = _sub(_cyl(P.ROTOR_BEARING_OD, drop, at=(0, 0, drop / 2)),
                   [_cyl(P.ROTOR_BEARING_ID, drop + 2, at=(0, 0, drop / 2))])
    return _add([result, bearing])


def build_sonar_rotor_cap() -> trimesh.Trimesh:
    """
    The other half of the sonar rotor's sensor head -- build_sonar_turret_rotor()
    only builds the head up to `arm_z` (the transducer bore's own centreline)
    so the HC-SR04 module can be dropped in from above during assembly; this
    small cap closes it, printed separately and glued/pinned on afterward.

    Splitting the head at the bore's own centreline means each half only
    needs a HALF-cylinder cut for the transducer bores -- an open channel,
    not an overhang -- and together the two halves re-form the full round
    hole. Uses the exact same bore-cut geometry as the cradle so they line up
    by construction, not by matching two independently-chosen numbers.
    """
    arm_z = P.SONAR_ARM_RISE
    R = P.SONAR_ARM_RADIUS
    head_top_z = arm_z + P.SONAR_HEAD_H / 2

    body = _rbox(10.0, P.HCSR04_CAN_PITCH + P.HCSR04_CAN_D + 12.0,
                P.SONAR_HEAD_H / 2, at=(R + 3.0, 0, (arm_z + head_top_z) / 2))

    cut = []
    # upper halves of the transducer bores -- identical cut to the cradle's,
    # so it only removes the portion overlapping THIS half.
    rotY = trimesh.transformations.rotation_matrix(np.pi / 2, (0, 1, 0))
    for s in (-1, 1):
        cut.append(trimesh.creation.cylinder(
            radius=P.HCSR04_CAN_D / 2 + 0.4, height=14.0, sections=48,
            transform=T((R + 7.0, s * P.HCSR04_CAN_PITCH / 2, arm_z)) @ rotY))
    # wire-routing relief right at the parting line, above the header pocket --
    # sized on the sonar_turret_base cable-notch precedent (no dedicated
    # wire/cable params constant exists to derive this from).
    cut.append(_box(6.0, 8.0, 3.0, at=(R - 3.0, 0, arm_z + 1.5)))
    # 2 pilot holes for the cradle's alignment pegs (clearance fit for glue).
    for sx, sy in ((-1, 1), (1, -1)):
        cut.append(_cyl(P.ROTOR_CAP_PEG_D + 0.3, P.ROTOR_CAP_PEG_H + 0.4,
                        at=(R + 3.0 + sx * 3.0, sy * 20.0,
                            arm_z + (P.ROTOR_CAP_PEG_H + 0.4) / 2)))
    result = _sub(body, cut)

    # shift up by the same `drop` as the rotor so the cap sits at the right
    # absolute height when both parts are viewed/printed in the same frame.
    result.apply_translation((0, 0, P.ROTOR_BEARING_DROP))
    return result


# --------------------------------------------------------------------------- #
def build_sonar_encoder_post() -> trimesh.Trimesh:
    """
    A thin lens-section PILLAR (not a blocking beam) rearward of the swept
    circle, and a short top arm reaching in over the spin axis to hold the
    AS5600 face-down AS5600_MAGNET_GAP above the rotor magnet.

    The pillar is POST_RAD deep (radial -> stiff cantilever) but only POST_TANG
    wide (tangential -> the only thing the transducer sees). Its rearward shadow
    is modelled 1:1 by SONAR_BLIND_HALF_DEG so the sim matches (RTSG zero).

    PRINT NOTE -- this is the one part on the robot that genuinely needs sliced
    supports, and there's no real way around it: the arm has to clear the
    spinning HC-SR04 assembly underneath, so nothing permanent can prop it up
    for most of its ~86.5 mm reach without either colliding with the rotor in
    the assembled robot OR (tried, reverted) growing the pillar enough to
    measurably widen the sonar's real acoustic shadow past what the trained
    policies assume (3.75deg CAD -> 6.5deg with a support rib added -- an RTSG
    break, not worth it for a printability shortcut). Enable tree/organic
    supports in the slicer for this part, touching only the arm's underside.
    Every other part in this file prints support-free; this one doesn't, and
    that's a physical constraint, not an oversight.
    """
    px = P.POST_R                                    # local X of the pillar centreline (rearward)
    top_z = P.POST_Z - P.DECK_TOP_Z                  # local: base underside 0 = assembly POST_Z
    arm_t = P.POST_ARM_T

    pillar = _rbox(P.POST_RAD, P.POST_TANG, top_z, at=(px, 0, top_z / 2))
    foot = _rbox(P.POST_RAD + 6.0, 24.0, 5.0, at=(px, 0, 2.5))          # bolt pad, below the beam
    blend = _rbox(P.POST_RAD, 10.0, 16.0, at=(px, 0, 3.0), r=0)          # foot -> pillar fillet-ish
    arm_len = P.POST_RAD / 2 - px                                       # pillar to just past axis
    arm = _rbox(arm_len, 20.0, arm_t, at=(px / 2 + P.POST_RAD / 4, 0, top_z - arm_t / 2))
    gusset = _rbox(P.POST_RAD + 4.0, P.POST_TANG, 22.0, at=(px, 0, top_z - 12.0), r=0)  # -X corner, behind the pillar
    ribs = [_rbox(arm_len - 8.0, 3.0, 10.0, at=(px / 2 + P.POST_RAD / 4, s * 8.0, top_z + 5.0), r=0)
            for s in (-1, 1)]                        # arm-edge ribs, clear of the rotor below
    # NOTE: a permanent support rib was tried here (filling the reach outside
    # the rotor's swept circle) and rejected -- it measurably widened the
    # sonar's real acoustic shadow (3.75deg -> 6.50deg CAD-measured), which
    # would silently break RTSG against the already-trained policies (the sim
    # nulls the sonar return inside +-SONAR_BLIND_HALF_DEG=3.75deg; widening
    # the real shadow without retraining is exactly the kind of sim/real
    # divergence this project forbids). This part's full arm reach genuinely
    # needs sliced print supports -- see the docstring above.
    body = _add([pillar, foot, blend, arm, gusset, *ribs])

    cut = []
    for s in (-1, 1):                                                  # bolts to the base rear bosses
        cut.append(_cyl(P.FRONT_MOUNT_BOLT_D, 14.0, at=(px, s * 10.0, 3.0)))
    # AS5600 board recess in the arm UNDERSIDE (chip faces down at the rotor magnet)
    cut.append(_cyl(P.AS5600_PCB_D + 1.0, 2.0, at=(0, 0, top_z - arm_t + 1.0)))          # was +0.6
    # AS5600_MOUNT_PITCH/2 (9.0mm) lands almost exactly on the arm-edge ribs
    # below (centred at Y=+-8.0, 3mm wide -- see `ribs` above), which reach
    # 10mm ABOVE the arm's own top surface. A hole cut sized to just the
    # arm's own thickness (arm_t+2) only grazes the rib's underside, leaving
    # most of its height solid and blocking the M2 screw -- found by directly
    # ray-casting the mesh (center probe still hit ~8.5mm of material where a
    # clean through-hole should have hit none). Extended through the rib's
    # full height too, rather than relocating the rib -- moving it risks a
    # new collision with the spinning rotor below, already verified clear at
    # this position (`verify_fit.py`'s rotor-clearance checks).
    for s in (-1, 1):
        cut.append(_cyl(P.AS5600_MOUNT_HOLE_D, arm_t + 14,
                        at=(0, s * P.AS5600_MOUNT_PITCH / 2, top_z - arm_t / 2 + 6.0)))
    cut.append(_cyl(8.0, arm_t + 2, at=(0, 0, top_z - arm_t / 2)))     # field / wire clearance
    # wire channel down the -X face of the pillar (behind it -- no added shadow)
    cut.append(_box(3.0, 2.4, top_z, at=(px - P.POST_RAD / 2 + 1.5, 0, top_z / 2)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_battery_clip() -> trimesh.Trimesh:
    """
    Under-chassis cradle for the 2x 18650 holder: the holder drops into the
    channel and two zip ties through the slots lash the whole thing to the
    chassis lower plate (heavy items low, short motor wires). Prints channel-up,
    no supports.
    (Mass matching between the two sensor builds is done in the deck's rear
    ballast tray, not here -- see docs/procedure.md step 4.)
    """
    wall = 3.0
    L = P.BATT_L + 8.0
    W = P.BATT_W + 2 * wall + 2.0
    H = P.BATT_H * 0.6 + wall
    body = _rbox(L, W, H, at=(0, 0, H / 2))
    cut = [
        _box(P.BATT_L + 3.0, P.BATT_W + 2.5, P.BATT_H, at=(0, 0, wall + P.BATT_H / 2)),   # was +2.0/+1.5
        _box(L + 4, P.BATT_W - 14.0, H + 4, at=(0, 0, H / 2 + 6.0)),   # open top
    ]
    for s in (-1, 1):                                                  # zip-tie slots
        cut.append(_box(4.0, W + 4, H - wall, at=(s * (P.BATT_L / 2 - 4), 0, H / 2 + 1)))
    return _sub(body, cut)


def build_imu_bracket() -> trimesh.Trimesh:
    """
    (Change 35, restarted from scratch -- see docs/iteration-history.md for
    why the previous ledge/post framing kept failing.) A flat mounting PLATE
    for the MPU-6050/GY-521 breakout, not a framework: a solid base under the
    board's ENTIRE footprint, with a thin registration rim around the edge
    and the board's own 2x M2.5 holes cut straight through the base. Because
    the base is solid everywhere under the board, the real hole position
    (from the datasheet: `IMU_HOLE_PITCH_X`/`IMU_HOLE_OFFSET_Y`, a SINGLE row,
    both holes at the same Y -- `IMU_HOLE_PITCH_Y = 0`) is GUARANTEED to land
    in material, by construction, not by matching a rail's position to it.

    The rim is sized to the real board (`IMU_PCB_L` x `IMU_PCB_W`) plus a
    small snug clearance -- the part the board actually fits inside, not an
    oversized frame. One side of the rim is open (no wall, full width) where
    the header + its wire bundle exit, matching `IMU_HDR_H`'s note that the
    header runs the long edge and points toward the deck rear (-X).

    Deck mounting: 2x M3 clearance holes through two small tabs beyond the
    rim's short ends (self-tap into the deck, or bolt through if the deck has
    a boss there -- the deck itself is unchanged, nothing here assumes new
    deck features). Prints flat, no supports.
    """
    wall = P.IMU_BRACKET_WALL
    base_t = 2.4              # plate thickness -- 2x M2.5 self-tapper thread depth
    rim_h = 3.0                # registration wall height (board is 1.6mm thick; leaves
                                # the screw head sitting slightly proud, easy to reach)
    clear = 0.4                # snug per-side clearance around the real board
    tab = 7.0                  # deck-screw tab length beyond each rim end

    board_l, board_w = P.IMU_PCB_L, P.IMU_PCB_W
    pocket_l, pocket_w = board_l + 2 * clear, board_w + 2 * clear
    rim_l, rim_w = pocket_l + 2 * wall, pocket_w + 2 * wall   # outer size of the rim block
    L = rim_l + 2 * tab                                        # full plate length incl. deck tabs
    W = rim_w
    H = base_t + rim_h

    body = _add([
        _rbox(L, W, base_t, at=(0, 0, base_t / 2)),                       # the plate itself
        _rbox(rim_l, rim_w, rim_h, at=(0, 0, base_t + rim_h / 2), ch=0.6),  # registration rim
    ])
    cut = []
    # hollow the rim down to a snug pocket sized to the REAL board -- open at
    # the top, stops right at the plate's top face (tiny 0.02mm overshoot
    # into the plate to avoid a coincident-face sliver, not a real cut).
    cut.append(_rbox(pocket_l, pocket_w, rim_h + 0.02,
                     at=(0, 0, base_t + rim_h / 2), r=0))
    # board mount holes -- straight through the solid plate, at the real
    # datasheet position. Guaranteed to hit material: the plate is solid
    # under the whole board footprint, not just under a rail.
    for sx in (-1, 1):
        cut.append(_cyl(P.IMU_MOUNT_HOLE_D, base_t + 2,
                        at=(sx * P.IMU_HOLE_PITCH_X / 2, P.IMU_HOLE_OFFSET_Y, base_t / 2)))
    # header + wire-bundle exit -- the -X rim wall is left off entirely
    # (pocket cut already open there via its own width) plus the plate itself
    # is notched so the bundle isn't pinched flat against the deck either.
    cut.append(_box(wall + 1.0, pocket_w, rim_h + base_t + 0.02,
                    at=(-rim_l / 2 + wall / 2, 0, H / 2)))
    # deck bolts -- 2x M3 clearance, through the end tabs
    for sx in (-1, 1):
        cut.append(_cyl(3.4, base_t + 2, at=(sx * (L / 2 - tab / 2), 0, base_t / 2)))
    return _sub(body, cut)


def build_wall_corner_bracket() -> trimesh.Trimesh:
    """
    ARENA ACCESSORY -- not a robot part, not swept/collision-checked against
    anything on the robot. One per course corner (4x): tapes to the floor and
    grips a rolled-paper wall through a 90-deg turn -- TWO NESTED L-SHAPED
    WALLS with a paper-width gap between them (an outer L and a smaller
    inner L, not one L split down the middle by a slot). Prints flat (corner
    down), no supports. Re-check WALL_BRACKET_SLOT_GAP against your actual
    paper's thickness before printing all 4 -- too tight won't accept the
    paper, too loose won't grip it.

    Earlier version: one solid L-shaped post with a slot cut down the
    middle of each arm to make two "sandwich" walls. That doesn't actually
    work -- each arm only ever extended in its OWN positive direction from
    the corner (the standard `_l_shape` union), so the slot cut split each
    arm into an inner sub-wall and an outer sub-wall that never shared any
    footprint with the OTHER arm's corresponding sub-wall at all. The outer
    sub-walls (the ones actually gripping the paper's outside face) were
    two fully independent ~200mm flaps, exactly the flutter problem this
    was supposed to fix -- a gusset on the inner sub-walls didn't touch it.

    Fixed properly here with `_l_flush`: an L-shape flush with the true
    exterior corner at the origin (both legs start AT the axis, not
    centred on it), so building the outer wall and the inner wall as two
    SEPARATE flush L's -- each individually a real, connected, one-piece L
    -- means each one is solid all the way around its own corner, and the
    gap between them is just... a gap, open at the top and both ends by
    construction, no cutting required.
    """
    arm = P.WALL_BRACKET_ARM_LEN
    wall = P.WALL_BRACKET_WALL_T
    gap = P.WALL_BRACKET_SLOT_GAP
    post_h = P.WALL_BRACKET_POST_H
    foot_t = P.WALL_BRACKET_FOOT_T
    margin = P.WALL_BRACKET_FOOT_MARGIN
    bevel = P.WALL_BRACKET_EDGE_BEVEL
    arm_w = 2 * wall + gap                                  # outer-wall face -> inner-wall face

    def _l_box(reach, y0, y1, h, z0):
        """Plain L-shape: the X-leg spans X in [y0,reach], Y in [y0,y1];
        the Y-leg spans Y in [y0,reach], X in [y0,y1]. Both legs share the
        corner square X,Y in [y0,y1], so this is ONE genuinely connected L
        by construction. A plain union of two boxes is always valid for a
        concave outline like an L (unlike `_rbox`'s convex-hull trick,
        which can't represent one at all).

        BUG FIXED HERE: each leg used to run the FULL [0,reach] span no
        matter what y0 was, instead of starting at the leg's own corner
        (y0). For a single L (y0=0, the outer wall) that's invisible --
        but for the INNER wall (y0 = wall+gap, offset inward), its
        horizontal leg reached all the way back past the gap and through
        the OUTER wall's territory, and its vertical leg did the same the
        other way. Two nested L's each individually "correct" in isolation
        still crossed each other into a # -- exactly what was reported.
        Starting each leg at X/Y = y0 (its own corner) instead of 0 keeps
        every wall confined to its own footprint.
        """
        w, c = y1 - y0, (y0 + y1) / 2
        leg = reach - y0
        a = _box(leg, w, h, at=((reach + y0) / 2, c, z0 + h / 2))
        b = _box(w, leg, h, at=(c, (reach + y0) / 2, z0 + h / 2))
        return _add([a, b])

    def _l_flush(reach, y0, y1, h, z0, fillet_r=0.0, n=6):
        """`_l_box` with a CURVED (filleted, not flat-chamfered) top edge --
        a stack of thin plain L-slabs (each independently valid, see
        `_l_box`), narrowing on BOTH the y0 and y1 sides as height
        increases, tracing a quarter-circle profile. NOT built as two
        independently-chamfered `_rbox` legs unioned together -- at the
        corner square where two separately-beveled convex hulls overlap,
        their differently-angled chamfer planes intersect and the join
        reads as broken/pinched right at the one place (the corner) this
        part most needs to look clean. A stack of plain L-slabs has no
        such seam: every layer is the same kind of clean 2-box union as
        the body below it, just a bit narrower, so the whole top edge --
        corner included -- rolls off as one continuous surface.
        """
        fillet_r = max(min(fillet_r, (y1 - y0) / 2 - 0.3, h * 0.6), 0.0)
        if fillet_r <= 0.05:
            return _l_box(reach, y0, y1, h, z0)
        body_h = h - fillet_r
        parts = [_l_box(reach, y0, y1, body_h, z0)] if body_h > 0.05 else []
        prev_s = 0.0
        for i in range(1, n + 1):
            theta = (np.pi / 2) * i / n
            s = fillet_r * (1 - np.cos(theta))         # inward shrink at this step, each side
            z_top = fillet_r * np.sin(theta)
            z_bot = fillet_r * np.sin((np.pi / 2) * (i - 1) / n)
            layer_y0, layer_y1 = y0 + s, y1 - s
            if layer_y1 - layer_y0 > 0.3:
                parts.append(_l_box(reach, layer_y0, layer_y1, z_top - z_bot, z0 + body_h + z_bot))
            prev_s = s
        return _add(parts)

    fr = P.WALL_BRACKET_FILLET_R
    foot = _l_flush(arm + margin, -margin, arm_w + margin, foot_t, 0.0, fillet_r=fr)
    outer_wall = _l_flush(arm, 0.0, wall, post_h, foot_t, fillet_r=fr)
    inner_wall = _l_flush(arm, wall + gap, arm_w, post_h, foot_t, fillet_r=fr)
    body = _add([foot, outer_wall, inner_wall])

    # round the outer wall's sharp 90deg EXTERIOR corner edge, full height,
    # as a genuine quarter-circle fillet (not a flat chamfer plane): the
    # material to remove is the small square corner MINUS the quarter-disk
    # that belongs to a rounded corner of that radius -- a real curve, and
    # a single clean boolean since a convex corner has none of the
    # concave-shape problem the top-edge fillet above has to work around.
    corner_square = _box(bevel, bevel, post_h, at=(bevel / 2, bevel / 2, foot_t + post_h / 2))
    corner_disk = _cyl(2 * bevel, post_h, at=(bevel, bevel, foot_t + post_h / 2))
    corner_bevel = _sub(corner_square, [corner_disk])
    return _sub(body, [corner_bevel])


def build_cone() -> trimesh.Trimesh:
    """
    COURSE PROP -- not a robot part, not swept/collision-checked. Print x14.
    A simple tapered shell (open top, no flared flange -- stays inside
    CONE_BASE_D the whole way up, per the "less than 5in wide" constraint) with
    a solid floor and a hollow interior that doubles as the ballast pocket
    (drop in washers/sand after printing). Prints base-down, no supports --
    the whole outer surface is a single continuous taper.
    """
    R0, R1 = P.CONE_BASE_D / 2, P.CONE_TOP_D / 2
    H = P.CONE_HEIGHT
    wall, floor = P.CONE_WALL_T, P.CONE_FLOOR_T

    def r_at(z):
        return R0 + (R1 - R0) * z / H

    outer = _frustum(R0, R1, H)
    # inner cavity: the same taper line offset inward by `wall`, starting
    # above the solid floor and extended a few mm past the real top so the
    # cut perforates it cleanly (a true open top, not a thin membrane cap)
    r_in0 = r_at(floor) - wall
    r_in1 = r_at(H) - wall
    cavity = _frustum(r_in0, r_in1, H - floor + 3.0, at=(0, 0, floor))
    return _sub(outer, [cavity])


PARTS = {
    "deck": build_deck,
    "lidar_mast": build_lidar_mast,
    "sonar_turret_base": build_sonar_turret_base,
    "sonar_turret_rotor": build_sonar_turret_rotor,
    "sonar_rotor_cap": build_sonar_rotor_cap,
    "sonar_encoder_post": build_sonar_encoder_post,
    "battery_clip": build_battery_clip,
    "imu_bracket": build_imu_bracket,
    "wall_corner_bracket": build_wall_corner_bracket,
    "cone": build_cone,
}


def main() -> None:
    STL_DIR.mkdir(exist_ok=True)
    for name, fn in PARTS.items():
        m = fn()
        if not m.is_volume:
            m.fill_holes()
            m.remove_degenerate_faces()
        m.process(validate=True)
        # boolean cuts can leave a stray disconnected sliver where two cuts
        # nearly meet (found by inspection in sonar_turret_rotor: a 0.17 cm^3
        # shard, <1% of the part's volume, that would print as a separate
        # floating fragment). Keep only the dominant connected body -- a real
        # multi-body part would fail this loudly (huge volume drop), so it's
        # safe across every part, not just the one it was caught in.
        bodies = m.split(only_watertight=False)
        if len(bodies) > 1:
            bodies = sorted(bodies, key=lambda b: b.volume, reverse=True)
            dropped = sum(b.volume for b in bodies[1:])
            print(f"  [{name}] dropped {len(bodies) - 1} stray fragment(s), "
                  f"{dropped/1000:.3f} cm^3 ({100*dropped/m.volume:.2f}% of the part)")
            m = bodies[0]
        out = STL_DIR / f"{name}.stl"
        m.export(out)
        bb = m.bounding_box.extents
        flag = "" if m.is_watertight else "  <-- NOT watertight, inspect!"
        print(f"{name:16s}  bbox {bb[0]:6.1f} x {bb[1]:6.1f} x {bb[2]:6.1f} mm   "
              f"vol {m.volume/1000:7.1f} cm^3{flag}")
    print(f"\nwrote {len(PARTS)} STLs to {STL_DIR}")


if __name__ == "__main__":
    main()
