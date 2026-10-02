"""
footprint.py  --  the robot's plan-view outline, defined once for the robot and the simulator.

Every collision, goal and wall test -- on the robot (course.py, navigator.py) and in
the simulator (sim/rl/world2d.py) -- measures against this outline, so a contact
in one is a contact in the other.

Body frame: +X forward, +Y left, origin = driven-axle midpoint (the turn centre),
metres. The outline is a union of axis-aligned boxes, the two drive wheels, the
circle the caster sweeps as it swivels and, when the ultrasonic module is fitted,
the circle its spinning head sweeps. The head spins at ~1.25 rev/s, so anything
inside that circle at head height is struck within one revolution: the whole
circle is the contact footprint.

Each box and circle carries the height of its lowest point. A course cone is widest
at the floor, so a part meets a cone at the part's lowest point.

Every value mirrors hardware/params.py; hardware/verify_fit.py asserts they match
and that every printed part lies inside this outline.
"""

from __future__ import annotations

import math

# (centre_x, centre_y, half_x, half_y, z0): params.OUTLINE, in metres
BOXES = (
    (-0.0130, 0.0, 0.0490, 0.0580, 0.042),    # plate_mid
    (0.0930, 0.0, 0.0570, 0.0760, 0.042),     # plate_front
    (-0.0305, 0.0, 0.0675, 0.0580, 0.045),    # deck_rear
    (-0.0230, 0.0, 0.0610, 0.0310, 0.015),    # belly_frame
    (-0.0470, 0.0, 0.0430, 0.0229, 0.018),    # battery_tray
    (0.0718, 0.0, 0.0398, 0.0498, 0.015),     # cradle_floor
    (0.0718, 0.0, 0.0398, 0.0578, 0.031),     # cradle_ears
    (0.0285, 0.05190, 0.0105, 0.00680, 0.048),  # harness_plug
    (-0.0290, 0.0480, 0.0400, 0.0140, 0.022),   # motor_left
    (-0.0290, -0.0480, 0.0400, 0.0140, 0.022),  # motor_right
)
WHEEL_RADIUS = 0.033    # drive wheels, seen side-on, are discs of this radius touching the floor
WHEEL_LEFT = (0.0, 0.075, WHEEL_RADIUS, 0.013)    # params TRACK_WIDTH / 2, WHEEL_WIDTH / 2
WHEEL_RIGHT = (0.0, -0.075, WHEEL_RADIUS, 0.013)
WHEELS = (WHEEL_LEFT, WHEEL_RIGHT)

# every box in plan, wheels included: (centre_x, centre_y, half_x, half_y)
RECTS = tuple(b[:4] for b in BOXES) + WHEELS

# caster: the circle its fork sweeps about the swivel axis, down to the floor
CASTER = (0.130, 0.0, 0.016, 0.0)                 # (centre_x, centre_y, radius, z0)
# ultrasonic module: spin axis (params SPIN_AXIS_X), swept radius (params
# SONAR_SWEPT_R, a transducer can's front rim) and the head's lowest point
SONAR_AXIS_X = 0.088
SONAR_SWEPT_R = 0.04535
SONAR_HEAD_Z0 = 0.0842


def _is_sonar(sensor: str) -> bool:
    return sensor in ("sonar", "ultrasonic")


def circles_z(sensor: str) -> tuple:
    """(centre_x, centre_y, radius, z0) circles in the outline for this sensor."""
    head = ((SONAR_AXIS_X, 0.0, SONAR_SWEPT_R, SONAR_HEAD_Z0),) if _is_sonar(sensor) else ()
    return (CASTER,) + head


def circles(sensor: str) -> tuple:
    """(centre_x, centre_y, radius) circles in the outline for this sensor."""
    return tuple(c[:3] for c in circles_z(sensor))


def bounding_radius(sensor: str) -> float:
    """Distance from the turn centre to the farthest point of the outline."""
    r = max(math.hypot(abs(cx) + hx, abs(cy) + hy) for cx, cy, hx, hy in RECTS)
    for cx, cy, cr in circles(sensor):
        r = max(r, math.hypot(cx, cy) + cr)
    return r


def half_width(sensor: str) -> float:
    """Largest lateral (|Y|) extent of the outline."""
    w = max(abs(cy) + hy for _cx, cy, _hx, hy in RECTS)
    for _cx, cy, cr in circles(sensor):
        w = max(w, abs(cy) + cr)
    return w


def world_extent(x: float, y: float, yaw: float, sensor: str) -> tuple:
    """Axis-aligned world bounds (xmin, xmax, ymin, ymax) of the outline at pose (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    xmin = ymin = math.inf
    xmax = ymax = -math.inf
    for cx, cy, hx, hy in RECTS:
        wx = x + cx * c - cy * s
        wy = y + cx * s + cy * c
        ex = abs(hx * c) + abs(hy * s)
        ey = abs(hx * s) + abs(hy * c)
        xmin, xmax = min(xmin, wx - ex), max(xmax, wx + ex)
        ymin, ymax = min(ymin, wy - ey), max(ymax, wy + ey)
    for cx, cy, r in circles(sensor):
        wx = x + cx * c - cy * s
        wy = y + cx * s + cy * c
        xmin, xmax = min(xmin, wx - r), max(xmax, wx + r)
        ymin, ymax = min(ymin, wy - r), max(ymax, wy + r)
    return xmin, xmax, ymin, ymax


def inside_disc(x: float, y: float, yaw: float, sensor: str,
                gx: float, gy: float, gr: float) -> bool:
    """True when the whole outline lies inside the disc (gx, gy, gr)."""
    c, s = math.cos(yaw), math.sin(yaw)
    gr2 = gr * gr
    for cx, cy, hx, hy in RECTS:
        for dx, dy in ((cx + hx, cy + hy), (cx + hx, cy - hy),
                       (cx - hx, cy - hy), (cx - hx, cy + hy)):
            px = x + dx * c - dy * s
            py = y + dx * s + dy * c
            if (px - gx) ** 2 + (py - gy) ** 2 > gr2:
                return False
    for cx, cy, r in circles(sensor):
        px = x + cx * c - cy * s
        py = y + cx * s + cy * c
        if math.hypot(px - gx, py - gy) + r > gr:
            return False
    return True


def clearance_to_circle(bx: float, by: float, cr: float, sensor: str) -> float:
    """Signed clearance from the outline to a circle of radius cr centred at body-frame
    (bx, by); <= 0 means contact."""
    best = math.inf
    for rcx, rcy, rhx, rhy in RECTS:
        lx = abs(bx - rcx) - rhx
        ly = abs(by - rcy) - rhy
        inside = lx if lx > ly else ly
        if inside > 0.0:
            inside = 0.0
        d = math.hypot(lx if lx > 0.0 else 0.0, ly if ly > 0.0 else 0.0) + inside - cr
        if d < best:
            best = d
    for ccx, ccy, r in circles(sensor):
        d = math.hypot(bx - ccx, by - ccy) - r - cr
        if d < best:
            best = d
    return best
