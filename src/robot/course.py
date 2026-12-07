"""
course.py  --  the fixed numbers of the course, shared by the robot and the simulation.

These numbers came from  sim/render_course_map.py --hero  (seed 0), rounded to whole
inches so the course is easy to build. To redraw the map:

    python sim/render_course_map.py --hero --out docs/course_map.png

The coordinates: (0, 0) is the start-end corner on the low-Y side. +X runs along the
length of the course, towards the target. +Y runs across the width. All distances are
in metres.

The robot starts without knowing where it is. Its own position counter begins at
(0, 0, 0). Then localize.py compares the first scan with the stored map to find where
the robot really is in this frame. For debugging, run_trial.py --spawn X,Y,HEADING_DEG
gives the robot a known start position instead.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

try:
    import footprint
except ImportError:                   # when imported as part of the src.robot package
    from . import footprint

COURSE_LEN_X = 6.096        # 20 ft, the long side
COURSE_WID_Y = 3.6576       # 12 ft
OOB_MARGIN_M = 0.10

GOAL_XY = (5.842, 1.8288)   # fixed: the far end, centred across the width (length - 0.25, width / 2)
GOAL_RADIUS_M = 0.4572      # the target circle is 3 ft across
ROBOT_RADIUS_M = 0.16       # a circle around the whole robot, for path planning and for keeping the start spot clear
# The robot's exact outline (the clear plate, drive wheels, caster, and the circle swept by the
# ultrasonic head, if fitted) is in footprint.py, which the simulation shares.
EPISODE_TIMEOUT_S = 120.0    # a run that has not succeeded by then counts as a time out (same as sim/rl/world2d.EP_LEN_S)
HOLD_S = 10.0                # the whole robot must stay inside the target circle this long to succeed

# 14 identical printed cones. Each is 4 in (0.1016 m) across at the base, 9 in (0.2286 m)
# tall, and narrows to 30 mm across at the top (see CONE_* in hardware/params.py). They are
# sized so one cone prints in a single piece on a 250 mm print bed.
# Each pair is the (x, y) of a cone's centre, in metres. The map and the sizes in feet and
# inches are in docs/course_map.png and docs/procedure.md#the-course
CONES_XY = [
    (4.724, 3.048), (3.277, 3.099), (4.978, 0.457), (5.004, 1.956),
    (0.508, 0.711), (3.658, 1.499), (4.039, 2.261), (1.092, 2.489),
    (5.385, 1.397), (2.464, 2.972), (4.597, 1.067), (2.159, 0.787),
    (1.600, 0.508), (1.956, 2.337),
]
CONE_RADIUS_M = 0.0508      # radius at the base: the part the robot could hit (used to keep a safe gap when planning)
CONE_HEIGHT_M = 0.2286     # 9 in: the cone body. Since 2026-12-06 a rolled cardboard tube in the top makes them 12 in for the
                           # tilted ultrasonic beam; the body (and its width at the LiDAR's 10 cm scan plane) is unchanged.
                           # Nothing in the sim models the tube: its sonar model does not use height.

def match_beam_half_deg(sensor: str) -> float:
    """How wide a beam, in degrees to each side, the position-finding step assumes for
    each sensor. It matches what each sensor reports: the HC-SR04 sees a cone of about
    14 degrees to each side. For the LiDAR we use 4 degrees, because
    lidar_ld19.sample() returns the nearest reading within +/-4 degrees of the direction."""
    return 14.0 if sensor in ("sonar", "ultrasonic") else 4.0

# An example start spot from the build plan. It is NOT the only allowed spot. Any point
# in the open area at least 0.2 m from every cone and from the target is allowed. The run
# sheet gives a start spot for each run, so the start is controlled and recorded.
# Fixed simulator reference: 4 ft 6 in along X and 10 ft 10 in along Y, so the
# position can be marked directly with a tape measure. Values are x, y, heading in degrees.
EXAMPLE_SPAWN = (1.3716, 3.3020, 0.0)


@dataclass(frozen=True)
class CourseSpec:
    """Everything that changes between fixed, buildable courses."""

    name: str
    length_m: float
    width_m: float
    goal_xy: tuple[float, float]
    goal_radius_m: float
    cones_xy: tuple[tuple[float, float], ...]
    cone_radius_m: float
    cone_height_m: float
    spawn: tuple[float, float, float]

    def goal_dist(self, x: float, y: float) -> float:
        return math.hypot(x - self.goal_xy[0], y - self.goal_xy[1])

    def in_goal(self, x: float, y: float, yaw: float, sensor: str) -> bool:
        return footprint.inside_disc(x, y, yaw, sensor, *self.goal_xy, self.goal_radius_m)

    def out_of_bounds(self, x: float, y: float, yaw: float, sensor: str) -> bool:
        xmin, xmax, ymin, ymax = footprint.world_extent(x, y, yaw, sensor)
        return xmin <= 0.0 or xmax >= self.length_m or ymin <= 0.0 or ymax >= self.width_m


STANDARD_COURSE = CourseSpec(
    "hero", COURSE_LEN_X, COURSE_WID_Y, GOAL_XY, GOAL_RADIUS_M, tuple(CONES_XY),
    CONE_RADIUS_M, CONE_HEIGHT_M, EXAMPLE_SPAWN,
)

# A compact practice arena: 10 by 6 ft, seven ordinary printed cones, and the same
# 3-ft target circle.  The deliberately irregular zig-zag blocks the direct line from
# the marked start, yet leaves a safe winding route for the whole robot.
MINI_COURSE_LEN_X = 3.048
MINI_COURSE_WID_Y = 1.8288
MINI_GOAL_XY = (2.794, 0.9144)
MINI_CONES_XY = (
    (0.66, 0.41), (1.09, 1.37), (1.37, 0.73), (1.71, 1.43),
    (2.06, 0.38), (2.36, 1.31), (2.57, 0.34),
)
# The marked start for data collection: the axle 17 in (0.432 m) from the start-end wall and
# 10 in from the TOP wall (62 in = 1.575 m from the bottom wall), facing the goal end. Chosen
# 2026-12-03 by an exhaustive search of the third of the course farthest from the goal: every square
# inch scored by how far the true spot beats the best wrong place for BOTH sensors; the best four
# tried at every 5 degrees of heading (this one: right and sure at 72/72 headings for both); then full
# driving runs (15 per sensor, all cleared; closest pass 3.7 cm LiDAR, 9.1 cm ultrasonic).
MINI_HERO_SPAWN = (0.432, 1.575, 0.0)
MINI_COURSE = CourseSpec(
    "mini", MINI_COURSE_LEN_X, MINI_COURSE_WID_Y, MINI_GOAL_XY, GOAL_RADIUS_M,
    MINI_CONES_XY, CONE_RADIUS_M, CONE_HEIGHT_M,
    MINI_HERO_SPAWN,
)


def get_course(name: str = "hero") -> CourseSpec:
    if name in ("hero", "standard"):
        return STANDARD_COURSE
    if name == "mini":
        return MINI_COURSE
    raise ValueError(f"unknown fixed course: {name!r}")


def goal_dist(x: float, y: float) -> float:
    return math.hypot(x - GOAL_XY[0], y - GOAL_XY[1])


def in_goal(x: float, y: float, yaw: float, sensor: str) -> bool:
    """True if the whole robot outline is inside the target circle. The simulation's
    World.in_goal calls the same footprint.inside_disc function."""
    return footprint.inside_disc(x, y, yaw, sensor, GOAL_XY[0], GOAL_XY[1], GOAL_RADIUS_M)


def out_of_bounds(x: float, y: float, yaw: float, sensor: str) -> bool:
    """True if the robot outline touches the taped edge of the arena, where the real
    wall stands. The simulation's World.out_of_bounds uses the same footprint.world_extent."""
    xmin, xmax, ymin, ymax = footprint.world_extent(x, y, yaw, sensor)
    return xmin <= 0.0 or xmax >= COURSE_LEN_X or ymin <= 0.0 or ymax >= COURSE_WID_Y
