"""
course.py  --  the HERO course, frozen numbers for the real robot.

Generated once by  sim/render_course_map.py --hero  (seed 0), the same generator
the RL policy trained against.  Regenerate the tape-measure build spec + the
diagram with:

    python sim/render_course_map.py --hero --out docs/course_map.png

Frame: origin (0,0) at the SPAWN-end / lateral-min corner. +X down the course
length (the nav axis, toward the goal), +Y across the width. Metres.

The policy needs the robot's pose in THIS frame -- put the robot on a marked
spawn point and pass --spawn X,Y,HEADING_DEG to run_trial; policy_runner then
dead-reckons from there by integrating the (v, omega) it commands (the robot has
no wheel encoders -- this is the same open-loop odometry the sim trains on).
"""

from __future__ import annotations

import math

COURSE_LEN_X = 6.096        # 20 ft, nav axis
COURSE_WID_Y = 3.6576       # 12 ft
OOB_MARGIN_M = 0.10

GOAL_XY = (5.842, 1.8288)   # fixed: far end, centred laterally  (== length - 0.25, width / 2)
GOAL_RADIUS_M = 0.4572      # 3 ft diameter
ROBOT_RADIUS_M = 0.16       # bounding circle (course-generator reachability / spawn clearance)
# Overall chassis half-extents = the WHEEL outer corners (deck 165x100 mm + wheels
# 66 dia x 26 wide on a 150x150 track/wheelbase, from hardware/params.py).
# MUST match sim/rl/world2d.ROBOT_HALF_L / ROBOT_HALF_W.
ROBOT_HALF_L = 0.150 / 2 + 0.066 / 2   # 0.108  fore-aft (wheel reach)
ROBOT_HALF_W = 0.150 / 2 + 0.026 / 2   # 0.088  lateral (wheel outer face)
HOLD_S = 10.0                # whole chassis inside the goal disc, held this long = success

# 14 identical traffic cones -- 4 in (0.1016 m) base diameter, 9 in (0.2286 m) tall.
# Shrunk 2026-09-11 from the original 10in/18in build (still archived in git
# history) to fit the user's <5in-wide/<240mm-tall constraint and print in one
# piece on a 250mm bed. Both sizes are inside the sim's trained DR range
# (course_generator.py CONE_SIZE_RANGE_M: 19-152mm radius, 76-610mm height), so
# no retrain was needed -- just a re-freeze of the hero course at the new size
# (`sim/render_course_map.py --hero`, seed 0).
# (x, y) centres, metres. Diagram + feet-inches spec: docs/course_map.png / docs/course.md
CONES_XY = [
    (4.724, 3.048), (3.277, 3.099), (4.978, 0.457), (5.004, 1.956),
    (0.508, 0.711), (3.658, 1.499), (4.039, 2.261), (1.092, 2.489),
    (5.385, 1.397), (2.464, 2.972), (4.597, 1.067), (2.159, 0.787),
    (1.600, 0.508), (1.956, 2.337),
]
CONE_RADIUS_M = 0.0508
CONE_HEIGHT_M = 0.2286

# Example spawn from the build spec -- NOT the only legal one. Any point in the
# open area >= 0.2 m clear of a cone or the goal works; the run-order sheet
# assigns one per run so the start pose is a controlled, recorded quantity.
EXAMPLE_SPAWN = (1.35, 3.28, 0.0)    # x, y, heading_deg


def goal_dist(x: float, y: float) -> float:
    return math.hypot(x - GOAL_XY[0], y - GOAL_XY[1])


def in_goal(x: float, y: float, yaw: float = 0.0) -> bool:
    """Whole chassis rectangle inside the goal disc -- byte-for-byte world2d.World.in_goal
    (all four corners within GOAL_RADIUS_M of the goal centre)."""
    import math as _m
    c, s = _m.cos(yaw), _m.sin(yaw)
    gx, gy, gr2 = GOAL_XY[0], GOAL_XY[1], GOAL_RADIUS_M * GOAL_RADIUS_M
    for dx, dy in ((ROBOT_HALF_L, ROBOT_HALF_W), (ROBOT_HALF_L, -ROBOT_HALF_W),
                   (-ROBOT_HALF_L, -ROBOT_HALF_W), (-ROBOT_HALF_L, ROBOT_HALF_W)):
        px = x + dx * c - dy * s
        py = y + dx * s + dy * c
        if (px - gx) ** 2 + (py - gy) ** 2 > gr2:
            return False
    return True


def out_of_bounds(x: float, y: float, yaw: float = 0.0) -> bool:
    """The chassis footprint touching a perimeter wall -- matches
    sim/rl/world2d.World.out_of_bounds (AABB of the wheel-corner extents vs the
    taped rectangle; the real wall is at the tape, no setback)."""
    import math as _m
    c, s = _m.cos(yaw), _m.sin(yaw)
    ext_x = abs(ROBOT_HALF_L * c) + abs(ROBOT_HALF_W * s)
    ext_y = abs(ROBOT_HALF_L * s) + abs(ROBOT_HALF_W * c)
    return (x - ext_x <= 0.0 or x + ext_x >= COURSE_LEN_X
            or y - ext_y <= 0.0 or y + ext_y >= COURSE_WID_Y)
