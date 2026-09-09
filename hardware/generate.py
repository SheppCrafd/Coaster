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
    sonar_turret_base.stl     cradles the continuous servo + slip-ring stator + gantry bosses
    sonar_turret_rotor.stl    spinning arm: HC-SR04 at SENSOR_PLANE_Z + magnet crown
    sonar_encoder_gantry.stl  fixed arch holding the AS5600 over the rotor magnet
    battery_clip.stl          under-chassis 18650-holder cradle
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
def _rrect_prism(x, y, z, r, at=(0, 0, 0)):
    """A rectangular prism with its four vertical edges rounded to radius r."""
    r = min(r, x / 2 - 1e-3, y / 2 - 1e-3)
    if r <= 0:
        return _box(x, y, z, at)
    parts = [_box(x - 2 * r, y, z, at), _box(x, y - 2 * r, z, at)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(_cyl(2 * r, z, at=(at[0] + sx * (x / 2 - r),
                                            at[1] + sy * (y / 2 - r), at[2])))
    return trimesh.boolean.union(parts, engine=_ENGINE)


def _cham_prism(length, ch, at, along, side):
    """A 45 deg triangular cutter to bevel one TOP edge of a box.

    `along` in {'x','y'} = the edge direction; `side` = (+1/-1) which face the
    edge is on (the sign of the OTHER horizontal axis). Positioned so a
    difference removes a right-triangle of leg `ch` in both that axis and z.
    """
    s = ch * 2.0                                   # box side; corner reaches ~ch*sqrt2
    if along == "x":
        b = _box(length, s, s, at=(at[0], at[1] + side * 0, at[2]))
        rot = trimesh.transformations.rotation_matrix(np.pi / 4, (1, 0, 0),
                                                      point=(at[0], at[1], at[2]))
    else:
        b = _box(s, length, s, at=(at[0], at[1], at[2]))
        rot = trimesh.transformations.rotation_matrix(np.pi / 4, (0, 1, 0),
                                                      point=(at[0], at[1], at[2]))
    b.apply_transform(rot)
    return b


def _rbox(x, y, z, at=(0, 0, 0), r=None, ch=None, chamfer_top=True):
    """Box with rounded outer vertical edges (r) and chamfered top edges (ch).

    Bottom stays flat (build plate). Use for the VISIBLE outer shell of a part;
    keep plain `_box` for internal cutters, bores and mating faces.
    """
    r = P.CORNER_R if r is None else r
    ch = P.CHAMFER if ch is None else ch
    body = _rrect_prism(x, y, z, r, at)
    if not chamfer_top or ch <= 0:
        return body
    ztop = at[2] + z / 2
    cutters = [
        _cham_prism(x + 4, ch, (at[0], at[1] + (y / 2 - r), ztop), "x", +1),
        _cham_prism(x + 4, ch, (at[0], at[1] - (y / 2 - r), ztop), "x", -1),
        _cham_prism(y + 4, ch, (at[0] + (x / 2 - r), at[1], ztop), "y", +1),
        _cham_prism(y + 4, ch, (at[0] - (x / 2 - r), at[1], ztop), "y", -1),
    ]
    return _sub(body, cutters)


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
    plate = _rbox(P.DECK_LEN_X, P.DECK_WID_Y, t, at=(0, 0, t / 2))
    add = [plate]

    # Pi standoff bosses
    for (x, y) in _pi_holes():
        add.append(_cyl(7.0, P.PI_STANDOFF_H, at=(x, y, t + P.PI_STANDOFF_H / 2)))

    # rear ballast tray -- open-top walled box moulded into the deck
    tx0, tx1, ty = P.BALLAST_TRAY_X0, P.BALLAST_TRAY_X1, P.BALLAST_TRAY_Y
    tw, th = 3.0, P.BALLAST_WALL_H
    tcx = (tx0 + tx1) / 2
    add += [
        _box(tx1 - tx0, tw, th, at=(tcx, +ty / 2 - tw / 2, t + th / 2)),
        _box(tx1 - tx0, tw, th, at=(tcx, -ty / 2 + tw / 2, t + th / 2)),
        _box(tw, ty, th, at=(tx0 + tw / 2, 0, t + th / 2)),
        _box(tw, ty, th, at=(tx1 - tw / 2, 0, t + th / 2)),
    ]
    body = _add(add)

    cut = []
    for (x, y) in P.FOOT_XY:
        cut.append(_obround(P.FOOT_SLOT_LEN, P.FOOT_SLOT_WID, t + 2, at=(x, y, t / 2)))
    cut += _square_holes(P.FRONT_MOUNT_BOLT_SQUARE, P.FRONT_MOUNT_BOLT_SQUARE,
                         P.FRONT_MOUNT_BOLT_D, t + 4, at=(P.FRONT_MOUNT_CENTER_X, 0, t / 2))
    for (x, y) in _pi_holes():
        cut.append(_cyl(P.PI_HOLE_D, t + P.PI_STANDOFF_H + 2,
                        at=(x, y, (t + P.PI_STANDOFF_H) / 2)))
    # wiring pass-throughs
    cut.append(_obround(26, 8, t + 2, at=(P.FRONT_MOUNT_CENTER_X - 30, 0, t / 2)))
    cut.append(_obround(30, 9, t + 2, at=(6, 0, t / 2)))
    cut.append(_obround(20, 8, t + 2, at=(tx1 + 8, 0, t / 2)))    # feed to under-chassis L298N

    # underside lightening -- a dense grid of blind pockets from the deck
    # UNDERSIDE, leaving a >=1.5 mm top skin and ~3 mm ribs. Only cells fully
    # clear of every hole / boss / wall / cutout keep-out survive.
    m = 3.0                                          # keep-out margin
    keepout = [
        (34 - m, 76 + m, -21 - m, 21 + m),          # front sensor mount
        (P.BALLAST_TRAY_X0 - m, P.BALLAST_TRAY_X1 + m, -42 - m, 42 + m),  # ballast tray
        (8 - m, 42 + m, -8 - m, 8 + m),             # wiring pass-throughs
        (-13 - m, 25 + m, -8 - m, 8 + m),
        (P.BALLAST_TRAY_X1 - 2, P.BALLAST_TRAY_X1 + 18, -8 - m, 8 + m),
    ]
    for (fx, fy) in P.FOOT_XY:                       # 4 foot slots
        keepout.append((fx - 15, fx + 15, fy - 6, fy + 6))
    for (hx, hy) in _pi_holes():                     # 4 Pi standoff bosses only
        keepout.append((hx - 8, hx + 8, hy - 8, hy + 8))

    cell, pitch, depth = 12.0, 15.0, t - 1.5
    nx = int((P.DECK_LEN_X - 16) // pitch)
    ny = int((P.DECK_WID_Y - 16) // pitch)
    for ix in range(-(nx // 2), nx // 2 + 1):
        for iy in range(-(ny // 2), ny // 2 + 1):
            cx, cy = ix * pitch, iy * pitch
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
    rib = _box(outer_x - 2 * wall, wall, H - 2 * wall, at=(0, 11.0, H / 2))  # anti-sag
    body = _add([_sub(shell, [_box(outer_x - 2 * wall, outer_y - 2 * wall,
                                   H - 2 * wall, at=(0, 0, H / 2))]),        # hollow it
                 rib])

    cut = []
    # side windows (+Y / -Y walls) -- lighten + LeRobot-style vent look
    for sy in (-1, 1):
        cut.append(_box(outer_x - 22, wall + 2, H - 12,
                        at=(-4.0, sy * (outer_y / 2 - wall / 2), H / 2)))
    # front sensor-mount bolts (into the deck)
    cut += _square_holes(P.FRONT_MOUNT_BOLT_SQUARE, P.FRONT_MOUNT_BOLT_SQUARE,
                         P.FRONT_MOUNT_BOLT_D, wall + 2, at=(0, 0, wall / 2))
    # LD19's 3 mounting holes in the top platform (robot frame, +X forward)
    for (hx, hy) in P.LIDAR_HOLES_XY:
        cut.append(_cyl(P.LIDAR_MOUNT_HOLE_D, wall + 2, at=(hx, hy, H - wall / 2)))
    # central clearance for the module's rotor boss / downward features
    cut.append(_cyl(22.0, wall + 2, at=(0, 0, H - wall / 2)))
    # bezel lip so the LD19 reads as seated, not just dropped on a slab
    cut.append(_bezel_cut(22.0, P.BEZEL_DEPTH, at=(0, 0, H - P.BEZEL_DEPTH / 2)))
    # rear (-X) cable slot through the top plate and the rear wall
    cut.append(_obround(outer_x, 9.0, wall + 2, at=(-outer_x / 4, 0, H - wall / 2), axis="x"))
    cut.append(_box(wall + 2, 10.0, 11.0, at=(-outer_x / 2 + wall / 2, 0, H - 5.5)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_sonar_turret_base() -> trimesh.Trimesh:
    """
    Bolts to the shared front mount. Cradles the continuous-rotation servo
    (shaft up), a shelf clamps the slip-ring stator concentric with the shaft,
    and two rear bosses take `sonar_encoder_gantry`. Local +X points toward the
    robot; the gantry leg sits rearward so it occludes only the rear of the
    HC-SR04's spin.
    """
    base_t = 4.0
    wall_h = P.CRSERVO_FLANGE_FROM_BASE
    wall = 3.0
    inner_w = P.CRSERVO_BODY_W + 0.6
    inner_l = P.CRSERVO_BODY_L + 0.6
    outer_w = max(inner_w + 2 * wall + 10.0, 40.0)
    leg_x = P.GANTRY_LEG_X                                   # gantry leg foot (rearward)
    plate_x0, plate_x1 = leg_x - 6.0, inner_l / 2 + 12.0

    base = _rbox(plate_x1 - plate_x0, outer_w, base_t,
                 at=((plate_x0 + plate_x1) / 2, 0, base_t / 2))
    walls = [
        _box(inner_l, wall, wall_h, at=(0, +inner_w / 2 + wall / 2, base_t + wall_h / 2)),
        _box(inner_l, wall, wall_h, at=(0, -inner_w / 2 - wall / 2, base_t + wall_h / 2)),
        _box(6.0, outer_w, wall_h, at=(+inner_l / 2 + 3.0, 0, base_t + wall_h / 2)),
        _box(6.0, outer_w, wall_h, at=(-inner_l / 2 - 3.0, 0, base_t + wall_h / 2)),
    ]
    # slip-ring / cradle lid: a plate across the cradle top with a bore for the ring
    lid_z = base_t + wall_h + 1.5
    lid = _box(inner_l + 12.0, outer_w, 3.0, at=(0, 0, lid_z))
    # two gantry bosses at the rear foot
    bosses = [_cyl(8.0, 10.0, at=(leg_x, s * 12.0, base_t + 5.0)) for s in (-1, 1)]
    body = _add([base, *walls, lid, *bosses])

    cut = []
    cut += _square_holes(P.FRONT_MOUNT_BOLT_SQUARE, P.FRONT_MOUNT_BOLT_SQUARE,
                         P.FRONT_MOUNT_BOLT_D, base_t + 4, at=(0, 0, base_t / 2))
    cut.append(_box(inner_l, inner_w, wall_h + 6, at=(0, 0, base_t + wall_h / 2 + 3)))  # servo pocket
    for s in (-1, 1):                                                                  # flange pilots
        cut.append(_cyl(P.CRSERVO_FLANGE_HOLE_D, wall_h + 8,
                        at=(s * P.CRSERVO_FLANGE_HOLE_PITCH / 2, 0, base_t + wall_h / 2)))
    cut.append(_cyl(P.SLIPRING_BODY_D + 0.8, 8.0, at=(0, 0, lid_z)))                   # slip-ring bore
    cut.append(_bezel_cut(P.SLIPRING_BODY_D + 0.8, P.BEZEL_DEPTH,                       # slip-ring bezel
                          at=(0, 0, lid_z + 1.5 - P.BEZEL_DEPTH / 2)))
    for s in (-1, 1):                                                                  # gantry M3
        cut.append(_cyl(P.FRONT_MOUNT_BOLT_D, 14.0, at=(leg_x, s * 12.0, base_t + 4.0)))
    # (bug fix) was `-plate_x0 * 0 + leg_x + 3` -- the plate_x0 term always
    # evaluated to zero (dead arithmetic, no geometry change); simplified to
    # what it already computed.
    cut.append(_box(8.0, 6.0, 10.0, at=(leg_x + 3, 0, base_t + wall_h - 4)))  # cable notch
    # base-plate underside lightening (clear rear + forward zones)
    cut.append(_box(26.0, 30.0, base_t - 1.5, at=(-40.0, 0, (base_t - 1.5) / 2 - 0.5)))
    cut.append(_box(10.0, 30.0, base_t - 1.5, at=(16.0, 0, (base_t - 1.5) / 2 - 0.5)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_sonar_turret_rotor() -> trimesh.Trimesh:
    """
    Presses onto the CR-servo horn, rides in the slip-ring rotor. A radial arm
    carries the HC-SR04 so the acoustic axis sits at SENSOR_PLANE_Z; a magnet
    pocket in the crown faces up at the AS5600 on the gantry. Local z = 0 is the
    horn interface.
    """
    hub_r = 11.0
    crown_z = P.ROTOR_TOP_Z - P.ROTOR_HUB_Z                     # magnet crown, local
    arm_z = P.SONAR_ARM_RISE                                    # HC-SR04 axis, local
    R = P.SONAR_ARM_RADIUS

    hub = _cyl(2 * hub_r, crown_z, at=(0, 0, crown_z / 2))
    ring_lip = _cyl(P.SLIPRING_FLANGE_D + 3.0, 4.0, at=(0, 0, 2.0))   # engages slip-ring rotor
    # radial arm out along +X to the sensor
    arm = _rbox(R + 10.0, 16.0, 10.0, at=((R + 10.0) / 2, 0, arm_z))
    head = _rbox(10.0, P.HCSR04_CAN_PITCH + P.HCSR04_CAN_D + 12.0,
                 P.SONAR_HEAD_H, at=(R + 3.0, 0, arm_z))
    body = _add([hub, ring_lip, arm, head])

    cut = []
    # I-beam the arm: a shallow pocket in each side face, web left in the middle
    for s in (-1, 1):
        cut.append(_box(R - 4.0, 4.0, 4.0, at=((R - 4.0) / 2 + 6.0, s * 6.0, arm_z)))
    # horn capture (single-arm) + centre screw
    cut.append(_box(5.2, 24.0, 2.6, at=(0, 0, 1.3)))
    cut.append(_cyl(5.5, 8.0, at=(0, 0, 4.0)))
    # magnet pocket in the crown, opening UP toward the gantry
    cut.append(_cyl(P.MAGNET_D, P.MAGNET_H + 0.3, at=(0, 0, crown_z - P.MAGNET_H / 2)))
    # transducer bores through the +X face of the head, axis along X
    rotY = trimesh.transformations.rotation_matrix(np.pi / 2, (0, 1, 0))
    for s in (-1, 1):
        cut.append(trimesh.creation.cylinder(
            radius=P.HCSR04_CAN_D / 2 + 0.25, height=14.0, sections=48,
            transform=T((R + 3.0, s * P.HCSR04_CAN_PITCH / 2, arm_z)) @ rotY))
    cut.append(_box(2.4, P.HCSR04_PCB_L + 1, P.HCSR04_PCB_W + 1, at=(R + 7.0, 0, arm_z)))
    cut.append(_box(6.0, 16.0, P.HCSR04_HEADER_H + 2,
                    at=(R + 9.0, 0, arm_z - P.HCSR04_CAN_D / 2 - 2.0)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_sonar_encoder_gantry() -> trimesh.Trimesh:
    """
    An L: a leg that bolts to the turret base's two rear bosses, and an arm that
    reaches over the spin axis holding the AS5600 board face-down at
    AS5600_MAGNET_GAP above the rotor crown magnet. Prints lying on its back, no
    supports. Local frame matches the base (z 0 = base underside, x -46 = leg).
    """
    leg_x = P.GANTRY_LEG_X
    top_z = P.GANTRY_Z - P.DECK_TOP_Z                # local: base underside = 0 (= assembly GANTRY_Z)
    arm_t = P.GANTRY_ARM_T
    leg = _rbox(16.0, 26.0, top_z, at=(leg_x, 0, top_z / 2))
    arm = _rbox(abs(leg_x) + 16.0, 26.0, arm_t, at=(leg_x / 2 + 8.0, 0, top_z - arm_t / 2))
    # two ribs ON TOP of the arm at its Y edges make it an open channel -- stiff
    # in bending, and entirely clear of the spinning rotor below (which was the
    # bug with the old downward centre web).
    rib_len = abs(leg_x) + 12.0
    ribs = [_box(rib_len, 3.0, 9.0, at=(leg_x / 2 + 8.0, s * 11.0, top_z + 4.5))
            for s in (-1, 1)]
    body = _add([leg, arm, *ribs])
    cut = []
    # C-channel the leg -- pocket opens through the -X (rear) face so it is
    # printable (no sealed void); 3 mm walls, 12 mm solid at each end for bolts.
    cut.append(_box(20.0, 20.0, top_z - 24.0, at=(leg_x - 5.0, 0, top_z / 2)))
    # lighten the arm top around the AS5600 recess (shallow -- keep it stiff)
    cut.append(_box(40.0, 16.0, 3.0, at=(leg_x / 2 + 16.0, 0, top_z - 1.5)))
    for s in (-1, 1):                                             # bolts to the base bosses
        cut.append(_cyl(P.FRONT_MOUNT_BOLT_D, 20.0, at=(leg_x, s * 12.0, 10.0)))
    # AS5600 board recess in the arm UNDERSIDE (chip faces down at the rotor magnet)
    cut.append(_cyl(P.AS5600_PCB_D + 0.6, 2.0, at=(0, 0, top_z - arm_t + 1.0)))
    for s in (-1, 1):
        cut.append(_cyl(P.AS5600_MOUNT_HOLE_D, arm_t + 2, at=(0, s * P.AS5600_MOUNT_PITCH / 2, top_z - arm_t / 2)))
    cut.append(_cyl(8.0, arm_t + 2, at=(0, 0, top_z - arm_t / 2)))  # field / wire clearance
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
        _box(P.BATT_L + 2.0, P.BATT_W + 1.5, P.BATT_H, at=(0, 0, wall + P.BATT_H / 2)),
        _box(L + 4, P.BATT_W - 14.0, H + 4, at=(0, 0, H / 2 + 6.0)),   # open top
    ]
    for s in (-1, 1):                                                  # zip-tie slots
        cut.append(_box(4.0, W + 4, H - wall, at=(s * (P.BATT_L / 2 - 4), 0, H / 2 + 1)))
    return _sub(body, cut)


def build_imu_bracket() -> trimesh.Trimesh:
    """
    (Change 35) Raises the MPU-6050 breakout IMU_BRACKET_H above the deck so it
    rides on a stiff pedestal, not on deck flex, with the gyro chip near the
    wheel-axle plane. The board lays FLAT on the top face (chip up), header
    hanging into a rear slot. 2x M2.5 self-tappers hold the board; 2x M3 through
    the base bolt to the deck (or VHB tape + the 2 tappers if the deck has no
    bosses there). Prints flat, no supports.
    """
    wall = P.IMU_BRACKET_WALL
    H = P.IMU_BRACKET_H
    L = P.IMU_PCB_L + 2 * wall
    W = P.IMU_PCB_W + 2 * wall
    body = _add([
        _rbox(L, W, wall, at=(0, 0, wall / 2)),                      # deck foot
        _box(wall, W, H, at=(-L / 2 + wall / 2, 0, H / 2)),          # rear post (-X)
        _box(wall, W, H, at=(+L / 2 - wall / 2, 0, H / 2)),          # front post (+X)
        _box(L, wall, wall, at=(0, +W / 2 - wall / 2, H - wall / 2)),  # +Y top ledge
        _box(L, wall, wall, at=(0, -W / 2 + wall / 2, H - wall / 2)),  # -Y top ledge
    ])
    cut = []
    # IMU board mount holes -- 2x M2.5, in the two top ledges (one per side)
    for sx in (-1, 1):
        cut.append(_cyl(P.IMU_MOUNT_HOLE_D, wall + 2,
                        at=(sx * P.IMU_HOLE_PITCH_X / 2, +W / 2 - wall / 2, H - wall / 2)))
    # deck bolts -- 2x M3 through the foot, on the long axis
    for sx in (-1, 1):
        cut.append(_cyl(3.4, wall + 2, at=(sx * (L / 2 - wall - 3.0), 0, wall / 2)))
    # rear header slot
    cut.append(_box(wall + 2, 14.0, H, at=(-L / 2 + wall / 2, 0, H / 2 + wall)))
    return _sub(body, cut)


PARTS = {
    "deck": build_deck,
    "lidar_mast": build_lidar_mast,
    "sonar_turret_base": build_sonar_turret_base,
    "sonar_turret_rotor": build_sonar_turret_rotor,
    "sonar_encoder_gantry": build_sonar_encoder_gantry,
    "battery_clip": build_battery_clip,
    "imu_bracket": build_imu_bracket,
}


def main() -> None:
    STL_DIR.mkdir(exist_ok=True)
    for name, fn in PARTS.items():
        m = fn()
        if not m.is_volume:
            m.fill_holes()
            m.remove_degenerate_faces()
        m.process(validate=True)
        out = STL_DIR / f"{name}.stl"
        m.export(out)
        bb = m.bounding_box.extents
        flag = "" if m.is_watertight else "  <-- NOT watertight, inspect!"
        print(f"{name:16s}  bbox {bb[0]:6.1f} x {bb[1]:6.1f} x {bb[2]:6.1f} mm   "
              f"vol {m.volume/1000:7.1f} cm^3{flag}")
    print(f"\nwrote {len(PARTS)} STLs to {STL_DIR}")


if __name__ == "__main__":
    main()
