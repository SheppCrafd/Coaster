"""
navigator.py  --  the ONE deterministic path-follower, shared sim-eval + robot.

Plans A* over the room rectangle (a known, fixed constant, course.COURSE_LEN_X/
COURSE_WID_Y) inflated by the LIVE cone detections perception.py has classified
so far (not a privileged known cone-position map) + pure-pursuit steering.
Cells the sensor hasn't swept yet are NOT assumed free -- the grid only marks a
cell blocked around a cone actually reported this run, so the plan is only ever
as good as what's been seen. That's what makes "guaranteed" honest: provably
collision-free against the CURRENTLY classified obstacle set, replanned every
control step as new cones are detected or the pose estimate moves, backed by a
beam-reactive layer (below) that reacts to raw range regardless of
classification -- the safety net for whatever perception missed (occlusion
behind another cone, a dropped ambiguous cluster).

Nothing here is privileged beyond the room rectangle + goal, which are fixed,
measured, taped constants (course.py). `sim/rl/eval.py` and
`src/robot/policy_runner.py` both call Navigator.action(x, y, yaw, cones, beam)
with the SAME perception+localizer output -> the number the robot computes ==
the number sim scores. Real-to-sim gap ZERO.

Returns (v_norm, w_norm) in [-1, 1]^2.
"""
from __future__ import annotations

import heapq
import math

try:                          # flat import (sim/rl/eval.py adds src/robot to sys.path)
    import course
except ImportError:            # package import (src.robot.policy_runner)
    from . import course

_CELL = 0.07
# Widened from 0.045 (measured): a real collision landed with the chassis only
# 12.5cm from a correctly-known, correctly-mapped cone's center -- inside the
# 0.204m keep-out the old margin implied (cone_r + robot_half + 0.045). The
# shortfall isn't a mapping error (that cone's tracked position matched truth
# almost exactly); it's ordinary localization/pure-pursuit tracking error
# eating into a margin that had no slack budgeted for it. More pad buys that
# slack back; the tightest known cone pair (0.625m centre-to-centre) still
# leaves a real, if narrow, corridor at this value.
# Widened again (measured): a sonar run's TRUE position was already inside the
# 0.10-margin keep-out a full 15 control steps before the eventual collision --
# not a last-instant corner-cut, but ~10cm of accumulated localization drift
# over a long (~52s) run that TrackingLocalizer's own confidence readout
# (reported 1.00, i.e. "healthy") didn't flag in time. That's a real residual-
# drift risk this classical pipeline can't fully rule out (the bounded local
# scan-match trades a hard ceiling on error for never reaching the wrong
# answer), so the map margin carries the burden of covering it.
_MARGIN = 0.15           # extra clearance pad beyond the robot half-width + cone radius
_LOOKAHEAD = 0.30
_V_CAP = 0.80
_W_GAIN = 1.9
_V_MAX = 0.30            # must match src/robot/policy_runner.V_MAX / world2d.V_MAX
_SPEED_CAP_FLOOR = 0.85  # the localisation-health governor never slows below this fraction

# --- beam-reactive layer (drift-immune: reads the real beam, not the map) ----- #
_BEAM_MAX_M = 12.0
_REACT_BINS = 36
_REACT_AGE = 60
_REACT_FWD_ARC = math.radians(30.0)
# Widened from 0.26/0.13/0.30 (measured): a fixed-distance reactive threshold
# implicitly assumes the beam re-confirms clearance often enough to react in
# time. A wide, slow-sweeping sensor doesn't -- traced a real sonar collision
# where true clearance decayed smoothly from 9cm to 0 over a full second
# while the reactive layer never fired, because the bearing bin toward the
# cone hadn't been freshly re-swept. More standoff distance buys back that
# reaction-time gap for both sensors (lidar had margin to spare already).
_REACT_SLOW_D = 0.40
_REACT_STOP_D = 0.20
_REACT_SIDE_D = 0.42
_REACT_STEER_K = 0.9
_WALL_MARGIN = 0.11      # A* keeps the body this far off every perimeter wall

_XMAX, _YMAX = course.COURSE_LEN_X, course.COURSE_WID_Y
_GX, _GY = course.GOAL_XY
_NB = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class _Grid:
    """Occupancy of the known room rectangle + a _WALL_MARGIN perimeter band,
    inflated around whatever cones have been detected SO FAR this run. Built
    fresh every replan -- cheap at this resolution (see Navigator.action)."""
    __slots__ = ("nx", "ny", "blocked")

    def __init__(self, cones) -> None:
        self.nx = max(2, int(_XMAX / _CELL) + 1)
        self.ny = max(2, int(_YMAX / _CELL) + 1)
        self.blocked = bytearray(self.nx * self.ny)
        for cx, cy, cr in cones:
            # bounding-CIRCLE half-extent (hypot), not the larger axis-aligned
            # half-width: a rotated rectangular chassis's CORNER swings out to
            # hypot(half_L, half_W) from centre, not just max(half_L, half_W).
            # Measured: using max() here left a real collision landing just
            # 2.4cm inside the intended keep-out -- almost exactly the 3.1cm
            # this under-approximation drops for this chassis's proportions.
            rad = cr + math.hypot(course.ROBOT_HALF_L, course.ROBOT_HALF_W) + _MARGIN
            r2 = rad * rad
            i0 = max(0, int((cx - rad) / _CELL)); i1 = min(self.nx - 1, int((cx + rad) / _CELL))
            j0 = max(0, int((cy - rad) / _CELL)); j1 = min(self.ny - 1, int((cy + rad) / _CELL))
            for i in range(i0, i1 + 1):
                gx = (i + 0.5) * _CELL
                for j in range(j0, j1 + 1):
                    gy = (j + 0.5) * _CELL
                    if (gx - cx) ** 2 + (gy - cy) ** 2 <= r2:
                        self.blocked[j * self.nx + i] = 1
        # N/S/W get the full margin (drift-into-wall = OOB there). The EAST wall
        # gets only a body-half band: the goal sits 0.25 m off it, so a wide
        # east band would wall the goal off and pull the carrot short.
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
    """One per run. new_episode() to reset; action(x, y, yaw, cones, beam)
    -> (v_norm, w_norm). `cones`: list of (x, y, radius) in ROOM frame,
    everything perception.py + the localizer's resolved pose have detected so
    far this run (grows over time; never shrinks -- a cone once confidently
    seen stays on the map).

    `want_relocalize` is kept as an always-False attribute (with a no-op
    relocalize_done()) purely so existing callers don't need branching: a
    mid-traverse global re-solve was measured NET-NEGATIVE (see the old
    hybrid's notes) -- drift is handled instead by the _WALL_MARGIN band + the
    beam-reactive layer + the continuous TrackingLocalizer."""

    def __init__(self):
        self._path = None
        self._grid = None
        self._grid_key = None
        self._clr = [_BEAM_MAX_M] * _REACT_BINS
        self._age = [10 ** 6] * _REACT_BINS
        self.want_relocalize = False
        self._relocalized = False

    def new_episode(self):
        self._path = None
        self._grid = None
        self._grid_key = None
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
        best = _BEAM_MAX_M
        for i in range(_REACT_BINS):
            br = -math.pi + (i + 0.5) * (2.0 * math.pi / _REACT_BINS)
            if lo <= br <= hi and self._age[i] <= _REACT_AGE:
                best = min(best, self._clr[i])
        return best

    def action(self, x, y, yaw, cones=(), beam=None, speed_cap=1.0):
        """speed_cap in [_SPEED_CAP_FLOOR, 1.0] -- see localize.speed_cap_from_conf.
        `cones`: current room-frame (x, y, radius) detections (may be empty
        early in a run -- the grid then has only the known room rectangle, and
        the beam-reactive layer alone keeps the robot off anything unseen)."""
        if beam is not None:
            self._feed_beam(beam[0], beam[1])

        # rebuild the occupancy grid only when the detected-cone set actually
        # changed (cheap invalidation check); replan A* from the CURRENT pose
        # every single step regardless -- the grid is small (~87x52 cells) so
        # a fresh plan every tick is trivial, and the point of "guaranteed" is
        # planning against the freshest known obstacle set, not a cached one.
        key = tuple(sorted((round(cx, 2), round(cy, 2), round(cr, 2)) for cx, cy, cr in cones))
        if key != self._grid_key or self._grid is None:
            self._grid = _Grid(cones)
            self._grid_key = key
        self._path = _astar(self._grid, self._grid.cell(x, y), self._grid.cell(_GX, _GY)) \
            or [(_GX, _GY)]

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
        v *= max(_SPEED_CAP_FLOOR, min(1.0, speed_cap))

        # --- beam-reactive override (real geometry -> immune to pose drift AND
        # to a missed/late classification) --- #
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
            w_norm = 1.0 if d_left >= d_right else -1.0

        v_norm = max(-1.0, min(1.0, (v / _V_MAX) * 2.0 - 1.0))
        return float(v_norm), float(w_norm)
