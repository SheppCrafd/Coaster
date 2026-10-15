"""
footprint.py  --  the robot's outline seen from above. It is defined once, for both the robot and the simulation.

Every test for a collision, for reaching the target, and for touching a wall measures
against this outline. That includes the robot's own code (course.py, navigator.py) and
the simulation (sim/rl/world2d.py). So if the robot touches something in one, it touches
it in the other too.

The coordinates are from the robot's point of view: +X is forward, +Y is left. The
origin is the middle of the driven axle, which is the point the robot turns around.
All distances are in metres. The outline is made of the clear plate's real shape (a
polygon), rectangles lined up with the axes for the parts under the plate, the two drive
wheels, the circle the caster wheel sweeps as it swivels, and, when the ultrasonic module
is fitted, the circle its spinning head sweeps. The head turns about 1.25 times a second,
so anything inside that circle at head height gets hit within one turn. So the whole circle
counts as part of the robot's outline. Everything on top of the plate stays inside the
plate's shape, so the plate's shape covers it.

Each rectangle, polygon and circle also has the height of its lowest point. A cone is widest
at the floor, so a part first meets a cone at that part's lowest point.

Every value here copies hardware/params.py. hardware/verify_fit.py checks that they match
and that every printed part lies inside this outline.
"""

from __future__ import annotations

import math

# Each rectangle is (centre_x, centre_y, half_x, half_y, z0). z0 is the height of its lowest point. This is params.OUTLINE, in metres.
BOXES = (
    (-0.04460, 0.00000, 0.02230, 0.03980, 0.02350),  # undertray_cage
    (-0.03480, 0.04290, 0.00400, 0.00310, 0.04250),  # undertray_tab_left
    (-0.03480, -0.04290, 0.00400, 0.00310, 0.04250),  # undertray_tab_right
    (0.00285, 0.00000, 0.02515, 0.02810, 0.03750),  # undertray_mid
    (0.05830, 0.00000, 0.03230, 0.04450, 0.03820),  # undertray_front
    (-0.07145, 0.00000, 0.00455, 0.01160, 0.03090),  # switch_clip
    (0.04975, 0.00000, 0.02175, 0.02175, 0.01120),  # l298n
    (0.00300, 0.00000, 0.00775, 0.01050, 0.01940),  # gy521
    (0.02350, 0.03700, 0.04150, 0.01650, 0.02000),  # motor_left
    (0.02350, -0.03700, 0.04150, 0.01650, 0.02000),  # motor_right
)
# Each polygon is (points, z0): the points go round it counter-clockwise. This is params.OUTLINE_POLYS, in metres.
# The clear plate: its outline lies at most 0.1 mm outside the real plate, so the simulated robot is never smaller.
POLYS = (
    ((
        (0.13000, 0.00000), (0.13000, 0.00412), (0.12949, 0.01234), (0.12846, 0.02052), (0.12692, 0.02861),
        (0.12488, 0.03659), (0.12361, 0.04051), (0.12320, 0.04178), (0.12187, 0.04410), (0.12008, 0.04608),
        (0.11792, 0.04766), (0.11548, 0.04874), (0.11286, 0.04930), (0.11153, 0.04930), (-0.04200, 0.04930),
        (-0.04200, 0.06905), (-0.04200, 0.07016), (-0.04277, 0.07224), (-0.04422, 0.07393), (-0.04616, 0.07501),
        (-0.04836, 0.07534), (-0.05054, 0.07489), (-0.05242, 0.07372), (-0.05310, 0.07284), (-0.05577, 0.06939),
        (-0.06058, 0.06213), (-0.06486, 0.05454), (-0.06856, 0.04665), (-0.07168, 0.03852), (-0.07419, 0.03017),
        (-0.07609, 0.02167), (-0.07736, 0.01305), (-0.07800, 0.00436), (-0.07800, 0.00000), (-0.07800, -0.00436),
        (-0.07736, -0.01305), (-0.07609, -0.02167), (-0.07419, -0.03017), (-0.07168, -0.03852), (-0.06856, -0.04665),
        (-0.06486, -0.05454), (-0.06058, -0.06213), (-0.05577, -0.06939), (-0.05310, -0.07284), (-0.05242, -0.07372),
        (-0.05054, -0.07489), (-0.04836, -0.07534), (-0.04616, -0.07501), (-0.04422, -0.07393), (-0.04277, -0.07224),
        (-0.04200, -0.07016), (-0.04200, -0.06905), (-0.04200, -0.04930), (0.11153, -0.04930), (0.11286, -0.04930),
        (0.11548, -0.04874), (0.11792, -0.04766), (0.12008, -0.04608), (0.12187, -0.04410), (0.12320, -0.04178),
        (0.12361, -0.04051), (0.12488, -0.03659), (0.12692, -0.02861), (0.12846, -0.02052), (0.12949, -0.01234),
        (0.13000, -0.00412),
    ), 0.0460),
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
SONAR_AXIS_X = 0.0835
SONAR_SWEPT_R = 0.04518
SONAR_HEAD_Z0 = 0.0902


def _poly_edges(pts):
    """Each edge as (ax, ay, dx, dy, length squared), for poly_signed_dist."""
    out = []
    n = len(pts)
    for i in range(n):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % n]
        dx, dy = bx - ax, by - ay
        out.append((ax, ay, dx, dy, dx * dx + dy * dy))
    return tuple(out)


POLY_EDGES = tuple(_poly_edges(p) for p, _z0 in POLYS)
POLY_BOUNDS = tuple((min(x for x, _ in p), max(x for x, _ in p), min(y for _, y in p), max(y for _, y in p))
                    for p, _z0 in POLYS)


def poly_signed_dist(px: float, py: float, i: int) -> float:
    """The distance from the point (px, py) to the edge of polygon i: positive outside, negative inside."""
    best = math.inf
    inside = False
    for ax, ay, dx, dy, l2 in POLY_EDGES[i]:
        t = ((px - ax) * dx + (py - ay) * dy) / l2
        t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
        qx = ax + t * dx - px
        qy = ay + t * dy - py
        d = qx * qx + qy * qy
        if d < best:
            best = d
        if (ay > py) != (ay + dy > py) and px < ax + (py - ay) * dx / dy:
            inside = not inside
    d = math.sqrt(best)
    return -d if inside else d


def poly_bound_dist(px: float, py: float, i: int) -> float:
    """A quick lower bound for poly_signed_dist: the distance to the polygon's bounding box (0 inside it)."""
    x0, x1, y0, y1 = POLY_BOUNDS[i]
    lx = x0 - px if px < x0 else (px - x1 if px > x1 else 0.0)
    ly = y0 - py if py < y0 else (py - y1 if py > y1 else 0.0)
    return math.hypot(lx, ly)


def _is_sonar(sensor: str) -> bool:
    return sensor in ("sonar", "ultrasonic")


def circles_z(sensor: str) -> tuple:
    """The circles in the outline for this sensor, each as (centre_x, centre_y, radius, z0)."""
    head = ((SONAR_AXIS_X, 0.0, SONAR_SWEPT_R, SONAR_HEAD_Z0),) if _is_sonar(sensor) else ()
    return (CASTER,) + head


def circles(sensor: str) -> tuple:
    """The circles in the outline for this sensor, each as (centre_x, centre_y, radius)."""
    return tuple(c[:3] for c in circles_z(sensor))


def _corner_points():
    """Every corner of every rectangle, and every point of every polygon."""
    pts = []
    for cx, cy, hx, hy in RECTS:
        pts += [(cx + hx, cy + hy), (cx + hx, cy - hy), (cx - hx, cy - hy), (cx - hx, cy + hy)]
    for p, _z0 in POLYS:
        pts += list(p)
    return tuple(pts)


CORNERS = _corner_points()


def bounding_radius(sensor: str) -> float:
    """The distance from the turning centre to the farthest point of the outline."""
    r = max(math.hypot(x, y) for x, y in CORNERS)
    for cx, cy, cr in circles(sensor):
        r = max(r, math.hypot(cx, cy) + cr)
    return r


def half_width(sensor: str) -> float:
    """The largest sideways (|Y|) reach of the outline."""
    w = max(abs(y) for _x, y in CORNERS)
    for _cx, cy, cr in circles(sensor):
        w = max(w, abs(cy) + cr)
    return w


def world_extent(x: float, y: float, yaw: float, sensor: str) -> tuple:
    """The smallest box, lined up with the room's axes, that holds the outline when the
    robot is at (x, y) facing yaw. It returns (xmin, xmax, ymin, ymax)."""
    c, s = math.cos(yaw), math.sin(yaw)
    xmin = ymin = math.inf
    xmax = ymax = -math.inf
    for px, py in CORNERS:
        wx = x + px * c - py * s
        wy = y + px * s + py * c
        xmin, xmax = min(xmin, wx), max(xmax, wx)
        ymin, ymax = min(ymin, wy), max(ymax, wy)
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
    for dx, dy in CORNERS:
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
    for i in range(len(POLYS)):
        if poly_bound_dist(bx, by, i) - cr < best:
            d = poly_signed_dist(bx, by, i) - cr
            if d < best:
                best = d
    for ccx, ccy, r in circles(sensor):
        d = math.hypot(bx - ccx, by - ccy) - r - cr
        if d < best:
            best = d
    return best
