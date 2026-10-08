"""
course.py  --  the course's fixed numbers, shared by the robot and the simulator.

Generated once by  sim/render_course_map.py --hero  (seed 0) and rounded to whole
inches for building. Regenerate the build spec and diagram with:

    python sim/render_course_map.py --hero --out docs/course_map.png

Frame: origin (0,0) at the start-end / low-Y corner. +X down the course length
(toward the goal), +Y across the width. Metres.

The robot starts with no known pose: odometry begins at (0,0,0) and the startup
scan match (localize.py) finds the robot's pose in this frame. run_trial.py's
--spawn X,Y,HEADING_DEG seeds a known pose instead, for debugging.
"""

from __future__ import annotations

import math

try:
    import footprint
except ImportError:                   # imported as part of the src.robot package
    from . import footprint

COURSE_LEN_X = 6.096        # 20 ft, nav axis
COURSE_WID_Y = 3.6576       # 12 ft
OOB_MARGIN_M = 0.10

GOAL_XY = (5.842, 1.8288)   # fixed: far end, centred laterally  (== length - 0.25, width / 2)
GOAL_RADIUS_M = 0.4572      # 3 ft diameter
ROBOT_RADIUS_M = 0.16       # bounding circle (course-generator reachability / spawn clearance)
# The robot's outline (deck, drive wheels, caster, and the ultrasonic head's swept
# circle when fitted) is defined in footprint.py, shared with the simulator.
EPISODE_TIMEOUT_S = 80.0    # a run that hasn't cleared by then is a timeout -- == sim/rl/world2d.EP_LEN_S
HOLD_S = 10.0                # whole chassis inside the goal disc, held this long = success

# 14 identical printed cones -- 4 in (0.1016 m) across at the base, 9 in (0.2286 m)
# tall, tapering to 30 mm at the top (hardware/params.py CONE_*). Sized to print in
# one piece on a 250 mm bed.
# (x, y) centres, metres. Diagram + feet-inches spec: docs/course_map.png / docs/procedure.md#the-course
CONES_XY = [
    (4.724, 3.048), (3.277, 3.099), (4.978, 0.457), (5.004, 1.956),
    (0.508, 0.711), (3.658, 1.499), (4.039, 2.261), (1.092, 2.489),
    (5.385, 1.397), (2.464, 2.972), (4.597, 1.067), (2.159, 0.787),
    (1.600, 0.508), (1.956, 2.337),
]
CONE_RADIUS_M = 0.0508      # base radius: what the robot can bump (planner clearance)
CONE_HEIGHT_M = 0.2286

def match_beam_half_deg(sensor: str) -> float:
    """Beam half-width the localiser models, matching what each sensor reports:
    the HC-SR04's ~14 deg cone, and for the LiDAR a 4 deg fan, because
    lidar_ld19.sample() returns the nearest return within +/-4 deg of the bearing."""
    return 14.0 if sensor in ("sonar", "ultrasonic") else 4.0

# Example spawn from the build spec -- NOT the only legal one. Any point in the
# open area >= 0.2 m clear of a cone or the goal works; the run-order sheet
# assigns one per run so the start pose is a controlled, recorded quantity.
EXAMPLE_SPAWN = (1.35, 3.28, 0.0)    # x, y, heading_deg


def goal_dist(x: float, y: float) -> float:
    return math.hypot(x - GOAL_XY[0], y - GOAL_XY[1])


def in_goal(x: float, y: float, yaw: float, sensor: str) -> bool:
    """Whole robot outline inside the goal disc. The simulator's World.in_goal
    calls the same footprint.inside_disc."""
    return footprint.inside_disc(x, y, yaw, sensor, GOAL_XY[0], GOAL_XY[1], GOAL_RADIUS_M)


def out_of_bounds(x: float, y: float, yaw: float, sensor: str) -> bool:
    """Robot outline touching the taped perimeter, where the real wall stands.
    The simulator's World.out_of_bounds uses the same footprint.world_extent."""
    xmin, xmax, ymin, ymax = footprint.world_extent(x, y, yaw, sensor)
    return xmin <= 0.0 or xmax >= COURSE_LEN_X or ymin <= 0.0 or ymax >= COURSE_WID_Y
