"""
navigator.py  --  the ONE deterministic path-follower, shared sim-eval + robot.

The learned network is a SLAM front end: from the spinning single-beam scan +
the known room/cone map it estimates the robot's pose (net `loc` head -> the
room<->odom transform, exported as an ONNX output).  End-to-end learned
*navigation* on top of that would not converge (9 PPO runs + BC + DAgger, all
<=46%, all collapse) -- sparse-reward obstacle nav where one cone-clip ends the
episode is a known-hard RL problem.  So the last-mile path-following is classical:
A* on the KNOWN 14-cone map + pure-pursuit.

Nothing here is privileged or sim-only.  It reads:
  * the pose the net estimated (corrected onboard odom)
  * course.CONES_XY / GOAL_XY / dims -- fixed, measured, taped constants
`sim/rl/eval.py` and `src/robot/policy_runner.py` both call Navigator.action(x,y,yaw)
with the SAME net output -> the number the robot computes == the number sim
scores.  Real-to-sim gap ZERO.

Returns (v_norm, w_norm) in [-1, 1]^2 -- byte-identical format to the old ONNX
`action` output, so the (v,w) -> motor mapping downstream is unchanged.
"""
from __future__ import annotations

import heapq
import math

try:                          # flat import (sim/rl/eval.py adds src/robot to sys.path)
    import course
except ImportError:            # package import (src.robot.policy_runner)
    from . import course

_CELL = 0.07
_INFLATE = max(course.ROBOT_HALF_L, course.ROBOT_HALF_W) + course.CONE_RADIUS_M + 0.045
_LOOKAHEAD = 0.30
_V_CAP = 0.80
_W_GAIN = 1.9
_V_MAX = 0.30            # must match src/robot/policy_runner.V_MAX / world2d.V_MAX
_REPLAN_EVERY = 15       # A* path is static; replan only to recover from drift
_SPEED_CAP_FLOOR = 0.85  # the localisation-health governor never slows below this fraction
                         # (gentle: it only bites on a real localisation collapse -- see
                         # localize.speed_cap_from_conf; a harder 0.55 cost timeouts for no gain)

# --- beam-reactive layer (drift-immune: reads the real beam, not the map) ----- #
_BEAM_MAX_M = 12.0       # obs_spec.BEAM_MAX_M -- "no echo" level
_REACT_BINS = 36                       # body-frame min-clearance histogram, 10 deg each
_REACT_AGE = 60                        # a bin older than this many steps is stale (the goal
                                       #   approach crawls, so bins refresh slower -- keep them)
_REACT_FWD_ARC = math.radians(30.0)    # "ahead" half-arc for the speed brake -- narrow:
                                       #   the A* path already routes 0.41 m clear of every
                                       #   KNOWN cone, so this layer is a last-resort contact
                                       #   guard for the pose-drift case, not a co-pilot.
_REACT_SLOW_D = 0.26                   # start easing v below this forward clearance (m)
_REACT_STOP_D = 0.13                   # v -> 0 / back off below this (m)
_REACT_SIDE_D = 0.30                   # steer-away trigger for an obstacle off to one side (m)
_REACT_STEER_K = 0.9                   # steer-away gain
_WALL_MARGIN = 0.11                   # A* keeps the body this far off every perimeter wall
                                       #   (~one body half-width). Wider bands (0.15, 0.30) were
                                       #   measured: they cut the wall-walk OOB but squeeze the
                                       #   cone corridor enough to raise collisions more -- net
                                       #   worse. Drift is the real problem, not wall margin.

_XMAX, _YMAX = course.COURSE_LEN_X, course.COURSE_WID_Y
_GX, _GY = course.GOAL_XY
_NB = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class _Grid:
    """Coarse occupancy of the fixed cone map + a _WALL_MARGIN perimeter band. Built once."""
    __slots__ = ("nx", "ny", "blocked")

    def __init__(self) -> None:
        self.nx = max(2, int(_XMAX / _CELL) + 1)
        self.ny = max(2, int(_YMAX / _CELL) + 1)
        self.blocked = bytearray(self.nx * self.ny)
        rad = course.CONE_RADIUS_M + _INFLATE
        r2 = rad * rad
        for cx, cy in course.CONES_XY:
            i0 = max(0, int((cx - rad) / _CELL)); i1 = min(self.nx - 1, int((cx + rad) / _CELL))
            j0 = max(0, int((cy - rad) / _CELL)); j1 = min(self.ny - 1, int((cy + rad) / _CELL))
            for i in range(i0, i1 + 1):
                gx = (i + 0.5) * _CELL
                for j in range(j0, j1 + 1):
                    gy = (j + 0.5) * _CELL
                    if (gx - cx) ** 2 + (gy - cy) ** 2 <= r2:
                        self.blocked[j * self.nx + i] = 1
        # N/S/W get the full margin (drift-into-wall = OOB there). The EAST wall gets
        # only a body-half band: the goal sits 0.25 m off it, so a wide east band
        # would wall the goal off and pull the carrot short of the parking disc.
        wb = max(1, int(round(_WALL_MARGIN / _CELL)))
        eb = max(1, int(round((course.ROBOT_HALF_W + 0.02) / _CELL)))
        for i in range(self.nx):
            for j in range(self.ny):
                if i < wb or i >= self.nx - eb or j < wb or j >= self.ny - wb:
                    self.blocked[j * self.nx + i] = 1

    def cell(self, x, y):
        return (min(self.nx - 1, max(0, int(x / _CELL))),
                min(self.ny - 1, max(0, int(y / _CELL))))

    def free(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.blocked[j * self.nx + i]

    def xy(self, i, j):
        return (i + 0.5) * _CELL, (j + 0.5) * _CELL


_GRID = _Grid()


def _nearest_free(g, c):
    ci, cj = c
    for rad in range(1, 14):
        for di in range(-rad, rad + 1):
            for dj in range(-rad, rad + 1):
                if g.free(ci + di, cj + dj):
                    return (ci + di, cj + dj)
    return None


def _astar(g, s, t):
    if not g.free(*s):
        s = _nearest_free(g, s)
    if not g.free(*t):
        t = _nearest_free(g, t)
    if s is None or t is None:
        return None
    openq = [(0.0, s)]
    came = {s: None}
    gsc = {s: 0.0}
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == t:
            path = []
            while cur is not None:
                path.append(g.xy(*cur))
                cur = came[cur]
            return path[::-1]
        ci, cj = cur
        for di, dj, cost in _NB:
            ni, nj = ci + di, cj + dj
            if not g.free(ni, nj):
                continue
            if di and dj and (not g.free(ci + di, cj) or not g.free(ci, cj + dj)):
                continue
            ng = gsc[cur] + cost
            if ng < gsc.get((ni, nj), 1e18):
                gsc[(ni, nj)] = ng
                came[(ni, nj)] = cur
                heapq.heappush(openq, (ng + math.hypot(ni - t[0], nj - t[1]), (ni, nj)))
    return None


class Navigator:
    """One per run. new_episode() to reset; action(x, y, yaw, beam=(b_deg, r_cm))
    -> (v_norm, w_norm).

    `want_relocalize` is kept as an always-False attribute (with a no-op
    relocalize_done()) purely so the existing callers don't need branching: a
    mid-traverse SpinLocalizer re-solve was measured NET-NEGATIVE -- spinning in
    place away from a corner gives the scan-matcher a partial, ambiguous sweep and
    it resolves to the wrong room end ~3/4 of the time (odom_err jumped to >5 m).
    Drift is handled instead by the _WALL_MARGIN band + the beam-reactive layer."""

    def __init__(self):
        self._path = None
        self._since = 0
        self._clr = [_BEAM_MAX_M] * _REACT_BINS      # body-frame min clearance per bearing bin
        self._age = [10 ** 6] * _REACT_BINS
        self.want_relocalize = False
        self._relocalized = False

    def new_episode(self):
        self._path = None
        self._since = 0
        self._clr = [_BEAM_MAX_M] * _REACT_BINS
        self._age = [10 ** 6] * _REACT_BINS
        self.want_relocalize = False
        self._relocalized = False

    def relocalize_done(self):
        self.want_relocalize = False
        self._relocalized = True

    def _feed_beam(self, b_deg, r_cm):
        for i in range(_REACT_BINS):
            self._age[i] += 1
            if self._age[i] > _REACT_AGE:
                self._clr[i] = _BEAM_MAX_M
        r_m = min(r_cm / 100.0, _BEAM_MAX_M)
        if r_m >= _BEAM_MAX_M - 0.05:
            return
        idx = int((_wrap(math.radians(b_deg)) + math.pi) / (2.0 * math.pi) * _REACT_BINS) % _REACT_BINS
        self._clr[idx] = r_m
        self._age[idx] = 0

    def _arc_min(self, lo, hi):
        """min clearance over body-bearing [lo, hi] rad."""
        best = _BEAM_MAX_M
        for i in range(_REACT_BINS):
            br = -math.pi + (i + 0.5) * (2.0 * math.pi / _REACT_BINS)
            if lo <= br <= hi and self._age[i] <= _REACT_AGE:
                best = min(best, self._clr[i])
        return best

    def action(self, x, y, yaw, beam=None, speed_cap=1.0):
        """speed_cap in [_SPEED_CAP_FLOOR, 1.0] -- the caller passes a value derived
        from the tracker's localisation health (`TrackingLocalizer.conf`): when the
        pose estimate is shaky the robot creeps, which buys the bounded scan-match
        time to re-lock before a drift walks the path-follower into a cone. It only
        ever *reduces* speed, so the safety floor (A* + beam guard) is untouched;
        speed_cap = 1.0 is exactly the prior behaviour."""
        if beam is not None:
            self._feed_beam(beam[0], beam[1])

        self._since -= 1
        if self._path is None or self._since <= 0:
            self._path = _astar(_GRID, _GRID.cell(x, y), _GRID.cell(_GX, _GY)) or [(_GX, _GY)]
            self._since = _REPLAN_EVERY


        dg = math.hypot(_GX - x, _GY - y)
        carrot = (_GX, _GY)
        if dg >= _LOOKAHEAD:
            for px, py in self._path:
                if math.hypot(px - x, py - y) >= _LOOKAHEAD:
                    carrot = (px, py)
                    break

        err = _wrap(math.atan2(carrot[1] - y, carrot[0] - x) - yaw)
        w_norm = max(-1.0, min(1.0, _W_GAIN * err))
        align = max(0.0, math.cos(err)) ** 1.5
        v = _V_MAX * _V_CAP * (0.22 + 0.78 * align)
        if dg < 0.55:
            v *= max(0.12, dg / 0.55)
        v *= max(_SPEED_CAP_FLOOR, min(1.0, speed_cap))     # localisation-health governor

        # --- beam-reactive override (real geometry -> immune to pose drift) --- #
        d_ahead = self._arc_min(-_REACT_FWD_ARC, _REACT_FWD_ARC)
        if d_ahead < _REACT_SLOW_D:
            v *= max(0.0, (d_ahead - _REACT_STOP_D) / (_REACT_SLOW_D - _REACT_STOP_D))
        d_left = self._arc_min(math.radians(10.0), math.radians(80.0))
        d_right = self._arc_min(math.radians(-80.0), math.radians(-10.0))
        if v > 0.0 and min(d_left, d_right) < _REACT_SIDE_D:
            w_norm += _REACT_STEER_K * (1.0 if d_right < d_left else -1.0) \
                * (1.0 - min(d_left, d_right) / _REACT_SIDE_D)
            w_norm = max(-1.0, min(1.0, w_norm))
        if d_ahead < _REACT_STOP_D:
            v = 0.0
            w_norm = 1.0 if d_left >= d_right else -1.0        # pivot toward the clearer side

        v_norm = max(-1.0, min(1.0, (v / _V_MAX) * 2.0 - 1.0))
        return float(v_norm), float(w_norm)


# --------------------------------------------------------------------------- #
def pose_for_nav(ox: float, oy: float, oyaw: float, loc) -> tuple[float, float, float]:
    """The pose the Navigator plans from.

    The onboard odom (startup SpinLocalizer seed + IMU/encoder dead-reckon) is
    accurate to ~0.1-0.3 m over a traverse for POSITION and the heading AXIS --
    classical scan-matching gets those. What it can't get is the room's ~180 deg
    fore/aft SIGN (~15% of plops resolve flipped). The learned net's `loc[4]` is
    a sign CLASSIFIER trained to ~0.98 accuracy against `cos(dyaw) >= 0` -- so
    when the net says the seed is flipped, rotate the whole odom frame 180 deg
    about the room centre. That is the net's SLAM contribution; the rest is
    classical. Identical math in sim/rl/eval.py and here -> RTSG zero.
    `loc[4]` is a raw logit -> flipped iff it is negative (sigmoid < 0.5)."""
    if float(loc[4]) < 0.0:
        return (course.COURSE_LEN_X - ox, course.COURSE_WID_Y - oy, _wrap(oyaw + math.pi))
    return ox, oy, oyaw


# kept for callers that still import the old name
def pose_from_loc(ox, oy, oyaw, loc):
    return pose_for_nav(ox, oy, oyaw, loc)
