"""
obs_spec.py  --  shared course numbers and the tools that sort scan readings into direction bins.

Two things live here. The robot and the simulation both import them, so there is one copy
of each:

  * The fixed numbers of the course that the position-finding step uses: the room size
    (COURSE_LEN_X, COURSE_WID_Y), the target (GOAL_XY), the 14 cone centres (CONES_XY), and
    the longest distance (BEAM_MAX_M).
  * build_obs() and its helpers. They sort the spinning beam's readings into direction bins, to
    make a rolling picture of the distances around the robot. This was the input to an older
    controller that learned by itself, which we no longer use (see ITERATION_HISTORY.md).
    sim/rl/env.py still builds it on each step, but the current program (perception, then
    localize, then navigator) does not read it.

The robot is put down anywhere in the arena, facing any direction, and is not told where it
is. Its own position counter starts at (0, 0, 0). What the scan builder records:

    * A lasting picture of the distances around the robot, sorted into direction bins
      (N_BINS bins, in the robot's own counting frame). This is the LD19's real output,
      not slowed down. The simulation feeds in one swept reading per step, and this
      collects them. Each bin also has a third value, an EDGE SCORE: how sharply the bin's
      distance differs from the bins next to it. Cones are small, separate obstacles. A beam
      that grazes one sees a short, sharp dip against the open room or the far wall behind it.
      Walls are long and flat in any small area, so neighbouring bins change smoothly. The
      score is worked out only from distances already in the scan, so it is the same
      in the simulation and on the robot.
    * Its own estimate of its position in that counting frame. The frame drifts but is
      consistent with itself. It makes no claim to be true, and starts at (0, 0, 0) at power-on.
    * Its own commanded and estimated movement.
    * The target's position in the ROOM frame (a fixed, known number).
    * The 14 fixed cone centres in the ROOM frame (fixed, known numbers). They are the only
      thing that settles which end of the room is which, since the room looks the same after
      a half-turn (180 degrees).

Layout (OBS_DIM = 15 + 28 + 3 + 3*N_BINS = 238):
    [0]        direction / 180               the current reading from the spinning beam
    [1]        distance / BEAM_MAX_M
    [2]        valid   (1.0 = there is an echo, 0.0 = none)
    [3,4]      cos(dyaw), sin(dyaw)          the same as [7,8]; kept so the layout does not change
    [5,6]      ox / COURSE_LEN_X,            the robot's own estimated POSITION, as a fraction of the room
               oy / COURSE_WID_Y            (in the robot's counting frame; it starts at (0, 0) at power-on, not knowing where it is)
    [7,8]      cos(oyaw), sin(oyaw)          the robot's own estimated heading (in the counting frame; it starts at 0
                                            at power-on). The real robot is never told its heading: the
                                            start-up SpinLocalizer sets this position and
                                            TrackingLocalizer corrects it on every step. A person
                                            never supplies a heading.
    [9,10]     v_est, omega_est             the measured speed of the body (wheel speed and gyro turn rate)
    [11,12]    prev_v, prev_omega           the robot's own last command
    [13,14]    GOAL_X / COURSE_LEN_X,        the centre of the target circle, in the ROOM frame, as a fraction of the room
               GOAL_Y / COURSE_WID_Y
    [15..42]   14 x (cone_x / COURSE_LEN_X,  the 14 fixed cone centres, in the ROOM frame,
               cone_y / COURSE_WID_Y)        as fractions of the room (a constant map)
    [43..45]   goal_dist / diag,            the target as seen from the robot: its distance and its
               cos(gbear), sin(gbear)        direction in the robot's own frame, from the
                                            position set by the position-finding step
    [46..237]  N_BINS x (distance / BEAM_MAX_M, age / AGE_CAP, edge_score)
                                             the rolling picture of the distances. Bin b covers
                                             directions from [-pi + b*step, ...) in the counting
                                             frame. On each step every bin gets 1 older (up to
                                             AGE_CAP), and the live reading replaces the value in
                                             its bin with age 0 and a new edge_score
                                             (0 = smooth, like a wall,
                                             1 = sharp and separate, like a cone).
"""

from __future__ import annotations

import math

BEAM_MAX_M = 12.0            # the LD19's rated range: the longest distance, and the "no echo" level
N_BINS = 64                  # the number of direction bins in the scan (5.625 degrees each), in the robot's counting frame
AGE_CAP = 60                 # a bin older than this many steps counts as completely out of date (about 1.5 sweeps)
OBS_DIM = 15 + 28 + 3 + 3 * N_BINS  # 15 basic + 28 cone numbers + 3 for the target's direction and distance + 192 scan = 238
# How much closer than its neighbours a bin must read to score as fully cone-like
# (1.0), in units of a fraction of BEAM_MAX_M. A typical cone (about 0.05 to 0.1 m
# radius) against the open room or the far wall gives a much bigger jump than this at
# ordinary distances.
EDGE_SCALE = 0.06

_BIN_W = 2.0 * math.pi / N_BINS

# Kept for code that still makes a point map (the viewers). It is NOT part of the input values.
MAP_MERGE_M = 0.12
MAP_MAX = 600
_CELL = MAP_MERGE_M

# How far in front of the driven (rear) axle the scan starts. These are the usual values. They
# MUST match the fixed values of lidar_fwd_offset_m and sonar_fwd_offset_m in
# sim/domain_randomization.py, so there is no gap between the simulation and the robot.
# For reference only: build_obs sorts by direction, not by where the scan starts.
LIDAR_FWD_M = 0.0835
SONAR_FWD_M = 0.0835
SONAR_ARM_M = 0.0400

# The room and the target are FIXED and known (the standard course, which does not change).
# They MUST match COURSE_LEN_X, COURSE_WID_Y and GOAL_XY in src/robot/course.py, and the
# standard layout in world2d. env.py checks this when it is imported.
COURSE_LEN_X = 6.096
COURSE_WID_Y = 3.6576
GOAL_XY = (5.842, 1.8288)
_GOAL_ROOM = (GOAL_XY[0] / COURSE_LEN_X, GOAL_XY[1] / COURSE_WID_Y)   # (~0.958, 0.5)
_COURSE_DIAG = math.hypot(COURSE_LEN_X, COURSE_WID_Y)                 # about 7.11 m: the diagonal, used to scale the distance to the target

# The 14 cones of the standard course: FIXED, measured, taped down, and never moved. They are
# stored in room coordinates, as fractions of the room. On the real robot these are exactly the
# same numbers, so the input values are identical and the gap between the simulation and the
# robot stays zero. They MUST match CONES_XY in src/robot/course.py.
CONES_XY = (
    (4.724, 3.048), (3.277, 3.099), (4.978, 0.457), (5.004, 1.956),
    (0.508, 0.711), (3.658, 1.499), (4.039, 2.261), (1.092, 2.489),
    (5.385, 1.397), (2.464, 2.972), (4.597, 1.067), (2.159, 0.787),
    (1.600, 0.508), (1.956, 2.337),
)
_CONES_ROOM = tuple(v for cx, cy in CONES_XY
                    for v in (cx / COURSE_LEN_X, cy / COURSE_WID_Y))   # 28 numbers


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# --------------------------------------------------------------------------- #
# The rolling scan. The caller owns it: make one for each run (like new_map).
# --------------------------------------------------------------------------- #
def new_scan() -> list[list[float]]:
    """A fresh scan: N_BINS bins, each [scaled distance, scaled age, edge_score]. All start as
    "out of date, nothing seen". The edge_score starts at 0, so there is no cue until a real
    reading arrives."""
    return [[1.0, 1.0, 0.0] for _ in range(N_BINS)]


# --------------------------------------------------------------------------- #
# The point map. It is kept ONLY so that the viewers (which draw in the true frame) and old code
# that calls new_map() keep working. It is NOT part of the input values any more.
# --------------------------------------------------------------------------- #
class ObstacleMap:
    __slots__ = ("_g", "n")

    def __init__(self) -> None:
        self._g: dict[tuple[int, int], list[list[float]]] = {}
        self.n = 0

    def add(self, x: float, y: float) -> None:
        cx, cy = int(math.floor(x / _CELL)), int(math.floor(y / _CELL))
        m2 = MAP_MERGE_M * MAP_MERGE_M
        g = self._g
        for gx in (cx - 1, cx, cx + 1):
            for gy in (cy - 1, cy, cy + 1):
                cell = g.get((gx, gy))
                if not cell:
                    continue
                for p in cell:
                    if (p[0] - x) ** 2 + (p[1] - y) ** 2 < m2:
                        p[0] = 0.5 * (p[0] + x)
                        p[1] = 0.5 * (p[1] + y)
                        return
        if self.n >= MAP_MAX:
            return
        g.setdefault((cx, cy), []).append([x, y])
        self.n += 1

    def points(self) -> list[list[float]]:
        return [p for cell in self._g.values() for p in cell]


def new_map() -> ObstacleMap:
    return ObstacleMap()


# --------------------------------------------------------------------------- #
def build_obs(b_deg: float, r_cm: float,
              x: float, y: float, yaw: float,
              v_est: float, w_est: float,
              prev, scan: list[list[float]]) -> list[float]:
    """Builds one list of OBS_DIM numbers. It CHANGES `scan` in place: it ages every bin by one
    step, and writes this step's live reading and edge score into its direction bin.

    b_deg, r_cm  -- the raw sensor reading (the sensor's physics happen before this)
    x, y, yaw    -- the robot's own estimated position. x and y start at (0, 0) at power-on
                    (it does not know where it is). yaw is set from the heading a person
                    supplied at power-on, so it is an absolute-heading estimate.
    v_est, w_est -- the estimated speed of the body (from the robot's own commands)
    prev         -- (prev_v_norm, prev_omega_norm), the last action, each between -1 and 1
    scan         -- the rolling scan (new_scan()); N_BINS bins of [scaled distance, scaled age, edge_score]
    """
    r_cm = min(r_cm, BEAM_MAX_M * 100.0)
    b_n = b_deg / 180.0
    r_n = r_cm / (BEAM_MAX_M * 100.0)
    valid = 0.0 if r_cm >= BEAM_MAX_M * 100.0 - 0.1 else 1.0

    # Make every bin one step older, then write the live reading into its direction bin (in the robot's counting frame)
    inv_cap = 1.0 / AGE_CAP
    for b in scan:
        a = b[1] + inv_cap
        b[1] = a if a < 1.0 else 1.0
    if valid:
        wb = _wrap(yaw + math.radians(b_deg))
        idx = int((wb + math.pi) / _BIN_W)
        if idx >= N_BINS:
            idx = N_BINS - 1
        # The edge score comes from the most recently known distances in the bins right
        # next to this one (whatever is in the lasting scan now; it may be slightly out of
        # date part-way through a sweep, which is fine because this is only a rough clue).
        # A bin that reads clearly CLOSER than both neighbours stands alone, so it looks like a
        # cone. A bin level with its neighbours is part of one continuous surface, so it looks
        # like a wall. The sums are fixed, use no true positions, and are identical in the
        # simulation and on the robot.
        left = scan[idx - 1][0]
        right = scan[(idx + 1) % N_BINS][0]
        neighbor_avg = 0.5 * (left + right)
        edge = (neighbor_avg - r_n) / EDGE_SCALE
        edge = 0.0 if edge < 0.0 else (1.0 if edge > 1.0 else edge)
        scan[idx][0] = r_n
        scan[idx][1] = 0.0
        scan[idx][2] = edge

    dyaw = _wrap(yaw)                       # yaw is the robot's own heading estimate (set by the position-finding step)
    # THE TARGET AS THE ROBOT SEES IT. The input values were missing this. It comes from the SAME
    # (x, y, yaw) estimate and the fixed known GOAL_XY: how far away the target is, and in which
    # direction, IN THE ROBOT'S OWN FRAME. The sums are identical in the simulation and on the
    # robot (both use the position set by the position-finding step), so the gap between them stays zero.
    _gdx = GOAL_XY[0] - x
    _gdy = GOAL_XY[1] - y
    _gdist = math.hypot(_gdx, _gdy)
    _gbear = _wrap(math.atan2(_gdy, _gdx) - yaw)
    obs = [b_n, r_n, valid,
           math.cos(dyaw), math.sin(dyaw),
           x / COURSE_LEN_X, y / COURSE_WID_Y,
           math.cos(yaw), math.sin(yaw),
           v_est, w_est,
           prev[0], prev[1],
           _GOAL_ROOM[0], _GOAL_ROOM[1],
           *_CONES_ROOM,
           min(_gdist / _COURSE_DIAG, 1.0), math.cos(_gbear), math.sin(_gbear)]  # the target's distance and direction
    for rng_n, age_n, edge_n in scan:
        obs.append(rng_n)
        obs.append(age_n)
        obs.append(edge_n)
    return obs
