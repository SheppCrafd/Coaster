"""
obs_spec.py  --  the ONE definition of the policy's observation vector.

Imported by BOTH the training env (sim/rl/env.py) and the on-robot runner
(policy_runner.py), so the numbers the network sees are built by the exact same
code in simulation and on hardware -- there is no second copy to drift.

DESIGN: the robot is plopped ANYWHERE in the arena, any rotation, and hits go with
NO known start pose (policy_runner dead-reckons from (0,0,0)). It has to localise
itself in the room from geometry alone. What it gets --

    * a persistent BINNED RANGE SCAN of its own spinning beam (N_BINS bearing
      bins in the odometry-world frame; the LD19's real output, un-throttled --
      the sim feeds one swept sample per step and this accumulates it), with a
      3rd per-bin channel -- an EDGE SCORE (Change 24) -- how sharply this bin's
      range differs from its immediate neighbours. Cones are small, isolated
      obstacles: a beam grazing one sees a short, sharp dip against the open
      room / far wall behind it. Walls are long and locally flat: consecutive
      bins vary smoothly. This is a deterministic function of range values
      ALREADY in the scan -- no ground truth, no privilege, identical on sim and
      hardware -- that hands the scan encoder a sharper "wall vs. cone" cue than
      it would have to rediscover on its own after 2 stride-2 downsamples blur
      fine local detail away.
    * its own dead-reckoned pose in that odom frame          (a self-consistent
      drifting frame, NOT a truth claim -- starts at (0,0,0) at power-on)
    * its own commanded / dead-reckoned motion
    * the goal's location in the ROOM frame                  (fixed known constant)
    * the 14 fixed cone centres in the ROOM frame            (fixed known constant --
      the only thing that breaks the room's ~180 deg symmetry)

The network's job: use the edge score to tell which scan bins are cone hits, match
those against the known cone map (sim/rl/net.py LandmarkAttn cross-attention),
and from that estimate the (constant per run) transform between its odom frame
and the room frame, then drive the goal-in-room into its own frame and navigate
there past the cones. A small privileged aux head (training only, never
exported) predicts that transform to bootstrap it -- the real-to-sim gap stays
ZERO. (Change 23's power-on compass fix was tried and REVERTED -- see
docs/iteration-history.md, Change 24 -- in favour of this wall/cone-aware scan
feature, which needs no deploy-workflow change at all.)

Layout (OBS_DIM = 15 + 28 + 3 + 3*N_BINS = 238):
    [0]        bearing / 180                 current spinning-beam sample
    [1]        range   / BEAM_MAX_M
    [2]        valid   (1.0 = echo, 0.0 = none)
    [3,4]      cos(dyaw), sin(dyaw)          == [7,8], kept for obs-shape stability
    [5,6]      ox / COURSE_LEN_X,            onboard-odometry POSITION, ROOM-normalised
               oy / COURSE_WID_Y            (odom frame, seeded (0,0) at power-on -- blind)
    [7,8]      cos(oyaw), sin(oyaw)          onboard-odometry heading (odom frame, seeded 0 at
                                            power-on). Deploy is fully blind: the startup
                                            SpinLocalizer seeds this pose and TrackingLocalizer
                                            corrects it every step. No human heading input.
    [9,10]     v_est, omega_est             measured body velocity (encoder speed + gyro rate)
    [11,12]    prev_v, prev_omega           own last command
    [13,14]    GOAL_X / COURSE_LEN_X,        the goal disc centre, ROOM frame, normalised
               GOAL_Y / COURSE_WID_Y
    [15..42]   14 x (cone_x / COURSE_LEN_X,  the 14 fixed cone centres, ROOM frame,
               cone_y / COURSE_WID_Y)        normalised -- a constant map
    [43..45]   goal_dist / diag,            (Change 33) egocentric polar goal: distance to the
               cos(gbear), sin(gbear)        goal and its bearing in the body frame, from the
                                            localiser-seeded pose
    [46..237]  N_BINS x (range / BEAM_MAX_M, age / AGE_CAP, edge_score)
                                             the rolling range scan. Bin b covers
                                             odom-world bearing [-pi + b*step, ...);
                                             each step every bin ages by 1 (clamped
                                             AGE_CAP) and the live sample overwrites
                                             its bin with age 0 and a fresh edge_score
                                             (Change 24: 0 = smooth/wall-like,
                                             1 = sharply isolated/cone-like).
"""

from __future__ import annotations

import math

BEAM_MAX_M = 12.0            # LD19 rated range -- the obs range ceiling / "no echo" level
N_BINS = 64                  # range-scan bearing bins (5.625 deg each), odom-world frame
AGE_CAP = 60                 # a bin older than this many steps reads fully stale (~1.5 sweeps)
OBS_DIM = 15 + 28 + 3 + 3 * N_BINS  # 15 base + 28 cone consts + 3 polar-goal (Ch33) + 192 scan = 238
# (Change 24) how much closer than its neighbours a bin must read to score as
# fully cone-like (1.0), normalised range units (fraction of BEAM_MAX_M). A
# typical cone (~0.05-0.1 m radius) against open room / far wall gives a much
# bigger jump than this at ordinary approach ranges.
EDGE_SCALE = 0.06

_BIN_W = 2.0 * math.pi / N_BINS

# kept for callers that still allocate a point map (env viewers); NOT in the obs
MAP_MERGE_M = 0.12
MAP_MAX = 600
_CELL = MAP_MERGE_M

# scan origin ahead of robot centre -- NOMINAL (hardware/FIT_REPORT.md). Not used
# by build_obs any more (the scan bins by bearing only), but env viewers +
# policy_runner still import them for the true-frame map they draw.
LIDAR_FWD_M = 0.055
SONAR_FWD_M = 0.034
SONAR_ARM_M = 0.055

# The room + goal are FIXED and known (frozen hero build). MUST match
# src/robot/course.{COURSE_LEN_X, COURSE_WID_Y, GOAL_XY} and world2d/hero_layout
# -- env.py asserts this at import.
COURSE_LEN_X = 6.096
COURSE_WID_Y = 3.6576
GOAL_XY = (5.842, 1.8288)
_GOAL_ROOM = (GOAL_XY[0] / COURSE_LEN_X, GOAL_XY[1] / COURSE_WID_Y)   # (~0.958, 0.5)
_COURSE_DIAG = math.hypot(COURSE_LEN_X, COURSE_WID_Y)                 # ~7.11 m -- goal-dist normaliser

# The 14 hero cones -- FIXED, measured + taped, never moved. Given to the policy in
# ROOM coords, normalised. On the real robot these are the same literals, so the
# obs is byte-identical (RTSG stays zero). MUST match src/robot/course.CONES_XY.
CONES_XY = (
    (4.699, 2.997), (3.277, 3.048), (4.928, 0.533), (4.953, 1.956),
    (0.584, 0.787), (3.658, 1.499), (4.013, 2.261), (1.143, 2.438),
    (5.334, 1.422), (2.489, 2.921), (4.547, 1.092), (2.184, 0.838),
    (1.626, 0.584), (1.981, 2.311),
)
_CONES_ROOM = tuple(v for cx, cy in CONES_XY
                    for v in (cx / COURSE_LEN_X, cy / COURSE_WID_Y))   # 28 constants


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# --------------------------------------------------------------------------- #
# rolling range scan -- caller-owned state, one per episode / run (like new_map)
# --------------------------------------------------------------------------- #
def new_scan() -> list[list[float]]:
    """A fresh range scan: N_BINS x [range_norm, age_norm, edge_score], all
    "stale / nothing" (edge_score 0 -- no cue until a real sample lands)."""
    return [[1.0, 1.0, 0.0] for _ in range(N_BINS)]


# --------------------------------------------------------------------------- #
# point map -- kept ONLY so env viewers (true-frame draw) and old callers that
# do new_map() keep working. NOT part of the observation any more.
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
    """One observation vector (list of OBS_DIM floats). Mutates `scan` in place:
    ages every bin and writes this step's live sample + edge score into its
    bearing bin.

    b_deg, r_cm  -- the raw sensor sample (sensor physics happen upstream)
    x, y, yaw    -- the onboard dead-reckoned pose. x,y seeded (0,0) at power-on
                    (position blind). yaw seeded to the human-supplied power-on
                    ABSOLUTE heading (Change 28) -> yaw is an absolute-heading estimate.
    v_est, w_est -- dead-reckoned body velocity (from the robot's own commands)
    prev         -- (prev_v_norm, prev_omega_norm), the last action, each in [-1, 1]
    scan         -- the rolling range scan (new_scan()); N_BINS x [range_norm, age_norm, edge_score]
    """
    r_cm = min(r_cm, BEAM_MAX_M * 100.0)
    b_n = b_deg / 180.0
    r_n = r_cm / (BEAM_MAX_M * 100.0)
    valid = 0.0 if r_cm >= BEAM_MAX_M * 100.0 - 0.1 else 1.0

    # age every bin, then stamp the live sample into its odom-world bearing bin
    inv_cap = 1.0 / AGE_CAP
    for b in scan:
        a = b[1] + inv_cap
        b[1] = a if a < 1.0 else 1.0
    if valid:
        wb = _wrap(yaw + math.radians(b_deg))
        idx = int((wb + math.pi) / _BIN_W)
        if idx >= N_BINS:
            idx = N_BINS - 1
        # (Change 24) edge score from this bin's IMMEDIATE neighbours' most
        # recently known ranges (whatever is currently in the persistent scan --
        # possibly a little stale mid-sweep, which is fine, this is a coarse
        # cue): a bin reading notably CLOSER than both neighbours is isolated
        # -> cone-like; a bin flush with its neighbours is part of a continuous
        # surface -> wall-like. Deterministic, no ground truth, identical math
        # on sim and hardware.
        left = scan[idx - 1][0]
        right = scan[(idx + 1) % N_BINS][0]
        neighbor_avg = 0.5 * (left + right)
        edge = (neighbor_avg - r_n) / EDGE_SCALE
        edge = 0.0 if edge < 0.0 else (1.0 if edge > 1.0 else edge)
        scan[idx][0] = r_n
        scan[idx][1] = 0.0
        scan[idx][2] = edge

    dyaw = _wrap(yaw)                       # yaw = onboard heading estimate (localiser-seeded odom)
    # (Change 33) EGOCENTRIC POLAR GOAL -- the reference-nav ingredient the obs
    # lacked. From the SAME (x,y,yaw) estimate + the fixed known GOAL_XY: how far
    # and which way the goal is IN THE ROBOT'S OWN FRAME. Identical math on sim
    # and robot (both feed the localiser-seeded odom pose) -> RTSG stays zero.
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
           min(_gdist / _COURSE_DIAG, 1.0), math.cos(_gbear), math.sin(_gbear)]  # (Ch33) polar goal
    for rng_n, age_n, edge_n in scan:
        obs.append(rng_n)
        obs.append(age_n)
        obs.append(edge_n)
    return obs
