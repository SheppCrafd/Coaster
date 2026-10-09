"""
footprint.py  --  the robot's outline seen from above. It is defined once, for both the robot and the simulation.

Every test for a collision, for reaching the target, and for touching a wall measures
against this outline. That includes the robot's own code (course.py, navigator.py) and
the simulation (sim/rl/world2d.py). So if the robot touches something in one, it touches
it in the other too.

The coordinates are from the robot's point of view: +X is forward, +Y is left. The
origin is the middle of the driven axle, which is the point the robot turns around.
All distances are in metres. The outline is made of rectangles lined up with the
axes, the two drive wheels, the circle the caster wheel sweeps as it swivels, and,
when the ultrasonic module is fitted, the circle its spinning head sweeps. The head
turns about 1.25 times a second, so anything inside that circle at head height gets
hit within one turn. So the whole circle counts as part of the robot's outline.

Each rectangle and circle also has the height of its lowest point. A cone is widest
at the floor, so a part first meets a cone at that part's lowest point.

Every value here copies hardware/params.py. hardware/verify_fit.py checks that they match
and that every printed part lies inside this outline.
"""

from __future__ import annotations

import math

# Each rectangle is (centre_x, centre_y, half_x, half_y, z0). z0 is the height of its lowest point. This is params.OUTLINE, in metres.
BOXES = (
    (0.0260, 0.0000, 0.1040, 0.0490, 0.046),  # plate
    (-0.0745, 0.0000, 0.0375, 0.0920, 0.049),  # deck_shelf
    (0.0000, 0.0000, 0.0370, 0.0490, 0.049),  # deck_mid
    (0.0790, 0.0000, 0.0420, 0.0750, 0.049),  # deck_front
    (-0.0520, 0.0000, 0.0223, 0.0478, 0.023),  # battery_cage
    (0.0750, 0.0000, 0.0080, 0.0445, 0.012),  # ballast_tray
    (0.0615, 0.0519, 0.0105, 0.0068, 0.052),  # harness_plug
    (0.0235, 0.0370, 0.0415, 0.0165, 0.020),  # motor_left
    (0.0235, -0.0370, 0.0415, 0.0165, 0.020),  # motor_right
)
WHEEL_RADIUS = 0.035    # seen from the side, each drive wheel is a disc of this radius that touches the floor
WHEEL_LEFT = (0.0, 0.066, WHEEL_RADIUS, 0.0125)    # from params: TRACK_WIDTH / 2 and WHEEL_WIDTH / 2
WHEEL_RIGHT = (0.0, -0.066, WHEEL_RADIUS, 0.0125)
WHEELS = (WHEEL_LEFT, WHEEL_RIGHT)

# Every rectangle seen from above, wheels included: (centre_x, centre_y, half_x, half_y)
RECTS = tuple(b[:4] for b in BOXES) + WHEELS

# The caster: the circle its fork sweeps around the swivel axis, down to the floor
CASTER = (0.113, 0.0, 0.028, 0.0)                 # (centre_x, centre_y, radius, z0)
# The ultrasonic module: the spin axis (params SPIN_AXIS_X), the radius it sweeps
# (params SONAR_SWEPT_R, the front rim of a sound transducer), and the lowest point of the head
SONAR_AXIS_X = 0.088
SONAR_SWEPT_R = 0.04535
SONAR_HEAD_Z0 = 0.0842


def _is_sonar(sensor: str) -> bool:
    return sensor in ("sonar", "ultrasonic")


def circles_z(sensor: str) -> tuple:
    """The circles in the outline for this sensor, each as (centre_x, centre_y, radius, z0)."""
    head = ((SONAR_AXIS_X, 0.0, SONAR_SWEPT_R, SONAR_HEAD_Z0),) if _is_sonar(sensor) else ()
    return (CASTER,) + head


def circles(sensor: str) -> tuple:
    """The circles in the outline for this sensor, each as (centre_x, centre_y, radius)."""
    return tuple(c[:3] for c in circles_z(sensor))


def bounding_radius(sensor: str) -> float:
    """The distance from the turning centre to the farthest point of the outline."""
    r = max(math.hypot(abs(cx) + hx, abs(cy) + hy) for cx, cy, hx, hy in RECTS)
    for cx, cy, cr in circles(sensor):
        r = max(r, math.hypot(cx, cy) + cr)
    return r


def half_width(sensor: str) -> float:
    """The largest sideways (|Y|) reach of the outline."""
    w = max(abs(cy) + hy for _cx, cy, _hx, hy in RECTS)
    for _cx, cy, cr in circles(sensor):
        w = max(w, abs(cy) + cr)
    return w


def world_extent(x: float, y: float, yaw: float, sensor: str) -> tuple:
    """The smallest box, lined up with the room's axes, that holds the outline when the
    robot is at (x, y) facing yaw. It returns (xmin, xmax, ymin, ymax)."""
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
    """True when the whole outline lies inside the circle with centre (gx, gy) and radius gr."""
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
    """The gap between the outline and a circle of radius cr whose centre is at (bx, by)
    in the robot's own frame. A value of 0 or less means they touch."""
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
