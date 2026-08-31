"""
generate.py -- build every printable STL from hardware/params.py.

    pip install trimesh manifold3d numpy-stl
    python hardware/generate.py            # writes hardware/stl/*.stl

Each part is modelled in a PRINTABLE local frame (z = 0 is the build plate, the
part sits flat, no overhangs steeper than ~45 deg). The assembly transform that
places each part on the robot lives in hardware/verify_fit.py.

Parts:
    deck.stl            main plate: front sensor mount + Pi + L298N + battery bays
    lidar_mast.stl      raises the LD19 so its scan plane is at SENSOR_PLANE_Z
    servo_cradle.stl    holds the SG90 (shaft up) on the shared front mount
    ultrasonic_head.stl carries the HC-SR04 on the servo horn, axis at SENSOR_PLANE_Z
    battery_clip.stl    retains the 18650 holder + a coin well for mass ballast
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
    plate = _box(P.DECK_LEN_X, P.DECK_WID_Y, t, at=(0, 0, t / 2))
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
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_lidar_mast() -> trimesh.Trimesh:
    H = P.LIDAR_MAST_HEIGHT           # 22 mm: deck top -> LiDAR base
    outer_x = max(P.LIDAR_HOLE_SPAN_FWD + 16, 44.0)
    outer_y = max(P.LIDAR_HOLE_SPAN_LAT + 12, 58.0)
    wall = 4.0
    base = _box(outer_x, outer_y, wall, at=(0, 0, wall / 2))
    top = _box(outer_x, outer_y, wall, at=(0, 0, H - wall / 2))
    walls = [
        _box(wall, outer_y, H, at=(-outer_x / 2 + wall / 2, 0, H / 2)),   # rear (-X) wall
        _box(wall, outer_y, H, at=(+outer_x / 2 - wall / 2, 0, H / 2)),   # front (+X) wall
        _box(outer_x, wall, H, at=(0, +outer_y / 2 - wall / 2, H / 2)),   # +Y wall
        _box(outer_x, wall, H, at=(0, -outer_y / 2 + wall / 2, H / 2)),   # -Y wall
        _box(outer_x - 2 * wall, wall, H, at=(0, 11.0, H / 2)),            # anti-sag rib
    ]
    body = _add([base, top, *walls])

    cut = []
    # front sensor-mount bolts (into the deck)
    cut += _square_holes(P.FRONT_MOUNT_BOLT_SQUARE, P.FRONT_MOUNT_BOLT_SQUARE,
                         P.FRONT_MOUNT_BOLT_D, wall + 2, at=(0, 0, wall / 2))
    # LD19's 3 mounting holes in the top platform (robot frame, +X forward)
    for (hx, hy) in P.LIDAR_HOLES_XY:
        cut.append(_cyl(P.LIDAR_MOUNT_HOLE_D, wall + 2, at=(hx, hy, H - wall / 2)))
    # central clearance for the module's rotor boss / downward features
    cut.append(_cyl(22.0, wall + 2, at=(0, 0, H - wall / 2)))
    # rear (-X) cable slot through the top plate and the rear wall
    cut.append(_obround(outer_x, 9.0, wall + 2, at=(-outer_x / 4, 0, H - wall / 2), axis="x"))
    cut.append(_box(wall + 2, 10.0, 11.0, at=(-outer_x / 2 + wall / 2, 0, H - 5.5)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_servo_cradle() -> trimesh.Trimesh:
    base_t = 4.0
    wall_h = P.SERVO_FLANGE_FROM_BASE          # flange rests at base_t + wall_h
    inner_w = P.SERVO_BODY_W + 0.6
    inner_l = P.SERVO_BODY_L + 0.6
    wall = 3.0
    outer_l = P.SERVO_FLANGE_SPAN + 8.0
    outer_w = inner_w + 2 * wall + 6.0

    base = _box(max(outer_l, 50.0), max(outer_w, 40.0), base_t,
                at=(0, 0, base_t / 2))
    side_walls = [
        _box(inner_l, wall, wall_h, at=(0, +inner_w / 2 + wall / 2, base_t + wall_h / 2)),
        _box(inner_l, wall, wall_h, at=(0, -inner_w / 2 - wall / 2, base_t + wall_h / 2)),
    ]
    # end ledges that the SG90 flange screws down onto
    ledge = []
    for s in (-1, 1):
        ledge.append(_box(6.0, outer_w, wall_h,
                          at=(s * (inner_l / 2 + 3.0), 0, base_t + wall_h / 2)))
    body = _add([base, *side_walls, *ledge])

    cut = []
    cut += _square_holes(P.FRONT_MOUNT_BOLT_SQUARE, P.FRONT_MOUNT_BOLT_SQUARE,
                         P.FRONT_MOUNT_BOLT_D, base_t + 2, at=(0, 0, base_t / 2))
    # servo-body pocket (open top, open bottom is fine -- shaft points up)
    cut.append(_box(inner_l, inner_w, wall_h + 2, at=(0, 0, base_t + wall_h / 2 + 1)))
    # flange pilot holes (2, along X on the centreline)
    for s in (-1, 1):
        cut.append(_cyl(P.SERVO_FLANGE_HOLE_D, wall_h + 4,
                        at=(s * P.SERVO_FLANGE_HOLE_PITCH / 2, 0, base_t + wall_h / 2)))
    # cable notch in the -X end ledge
    cut.append(_box(8.0, 6.0, 8.0, at=(-(inner_l / 2 + 3.0), 0, base_t + wall_h - 4)))
    return _sub(body, cut)


# --------------------------------------------------------------------------- #
def build_ultrasonic_head() -> trimesh.Trimesh:
    """
    Clips to a single-arm SG90 horn; carries the HC-SR04 with its two transducer
    cans on the +X face, centreline at local z = ULTRASONIC_HEAD_RISE so that, on
    the assembled robot, the acoustic axis sits at SENSOR_PLANE_Z.
    """
    can_z = P.ULTRASONIC_HEAD_RISE
    face_x = 8.0                                        # block depth in X
    blk_y = P.HCSR04_CAN_PITCH + P.HCSR04_CAN_D + 12.0  # along Y
    blk_z = can_z + P.HCSR04_CAN_D / 2 + 5.0            # along Z (from horn face up)

    block = _box(face_x, blk_y, blk_z, at=(face_x / 2, 0, blk_z / 2))
    pad = _box(18.0, 18.0, 4.0, at=(face_x / 2, 0, 2.0))   # horn coupling pad
    body = _add([block, pad])

    cut = []
    # single-arm horn pocket + centre-screw hole + arm-tip screw hole
    cut.append(_box(5.2, 22.0, 2.4, at=(face_x / 2, 0, 1.2)))
    cut.append(_cyl(5.5, 10.0, at=(face_x / 2, 0, 5.0)))
    cut.append(_cyl(2.2, 10.0, at=(face_x / 2, 9.0, 5.0)))
    # two transducer bores through the +X face, axis along X
    rotY = trimesh.transformations.rotation_matrix(np.pi / 2, (0, 1, 0))
    for s in (-1, 1):
        cut.append(trimesh.creation.cylinder(
            radius=P.HCSR04_CAN_D / 2 + 0.25, height=face_x + 6, sections=48,
            transform=T((face_x / 2, s * P.HCSR04_CAN_PITCH / 2, can_z)) @ rotY))
    # PCB slot (board sits vertically against the back of the face) + header relief
    cut.append(_box(2.4, P.HCSR04_PCB_L + 1, P.HCSR04_PCB_W + 1,
                    at=(face_x - 1.0, 0, can_z)))
    cut.append(_box(6.0, 16.0, P.HCSR04_HEADER_H + 2,
                    at=(face_x + 1.0, 0, can_z - P.HCSR04_CAN_D / 2 - 2.0)))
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
    body = _box(L, W, H, at=(0, 0, H / 2))
    cut = [
        _box(P.BATT_L + 2.0, P.BATT_W + 1.5, P.BATT_H, at=(0, 0, wall + P.BATT_H / 2)),
        _box(L + 4, P.BATT_W - 14.0, H + 4, at=(0, 0, H / 2 + 6.0)),   # open top
    ]
    for s in (-1, 1):                                                  # zip-tie slots
        cut.append(_box(4.0, W + 4, H - wall, at=(s * (P.BATT_L / 2 - 4), 0, H / 2 + 1)))
    return _sub(body, cut)


PARTS = {
    "deck": build_deck,
    "lidar_mast": build_lidar_mast,
    "servo_cradle": build_servo_cradle,
    "ultrasonic_head": build_ultrasonic_head,
    "battery_clip": build_battery_clip,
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
