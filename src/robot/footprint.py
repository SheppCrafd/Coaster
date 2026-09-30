"""
footprint.py  --  the robot's plan-view outline, defined once for the robot and the simulator.

Every collision, goal and wall test -- on the robot (course.py, navigator.py) and in
the simulator (sim/rl/world2d.py) -- measures against this outline, so a contact
in one is a contact in the other.

Body frame: +X forward, +Y left, origin = driven-axle midpoint (the turn centre),
metres. The outline is a union of axis-aligned rectangles plus, when the
ultrasonic module is fitted, the circle its spinning head sweeps. The head spins
at ~1.25 rev/s, so anything inside that circle at head height is struck within
one revolution, so the whole circle is the contact footprint.

Every value mirrors hardware/params.py; hardware/verify_fit.py asserts they match.
"""

from __future__ import annotations

import math

# (centre_x, centre_y, half_x, half_y)
DECK = (0.025, 0.0, 0.0925, 0.050)            # params DECK_CX, DECK_LEN_X / 2, DECK_WID_Y / 2
WHEEL_LEFT = (0.0, 0.075, 0.033, 0.013)       # params TRACK_WIDTH / 2, WHEEL_DIAMETER / 2, WHEEL_WIDTH / 2
WHEEL_RIGHT = (0.0, -0.075, 0.033, 0.013)
CASTER = (0.130, 0.0, 0.006, 0.006)           # params CASTER_X, CASTER_BALL_D / 2
RECTS = (DECK, WHEEL_LEFT, WHEEL_RIGHT, CASTER)

# ultrasonic module: spin axis (params FRONT_MOUNT_CENTER_X) and swept radius (params SONAR_SWEPT_R)
SONAR_AXIS_X = 0.088
SONAR_SWEPT_R = 0.0551

# Heights, for contact with the tapered cones (a cone is widest at the floor, so a
# part meets it at the part's lowest point). Metres above the floor.
DECK_Z0 = 0.041         # underside of the chassis plate the deck sits on: params CHASSIS_TOP_Z - 4 mm plate
CASTER_Z0 = 0.0         # the caster runs on the floor
WHEEL_RADIUS = 0.033    # drive wheels, seen side-on, are discs of this radius touching the floor
SONAR_HEAD_Z0 = 0.084   # lowest point of the swept head: params SENSOR_PLANE_Z - SONAR_HEAD_H / 2


def _is_sonar(sensor: str) -> bool:
    return sensor in ("sonar", "ultrasonic")


def circles(sensor: str) -> tuple:
    """(centre_x, centre_y, radius) circles that belong to the outline for this sensor."""
    return ((SONAR_AXIS_X, 0.0, SONAR_SWEPT_R),) if _is_sonar(sensor) else ()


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
