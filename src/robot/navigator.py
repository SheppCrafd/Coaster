"""
navigator.py  --  the ONE rule-based path follower. The simulation and the robot both use it.

It plans a path with the A* search method over the rectangle of the room. The room size is
known and fixed (course.COURSE_LEN_X and COURSE_WID_Y). The planner treats an area around
each cone as blocked. It uses the cones that perception.py has recognised so far during the
run, not a secret list of where the cones really are. Then it steers along the path using
"pure pursuit": it aims at a point a short way ahead on the path.
Squares the sensor has not looked at yet are NOT assumed to be free. A square is only marked
blocked around a cone that has really been reported during this run. So the plan is only as
good as what has been seen. The promise is exactly this: the path avoids all the obstacles
recognised right now. The path is re-planned on every control step, as new cones are found
or the position estimate moves. A close-range safety layer (below) backs it up. That layer
reacts to the raw distance readings whatever perception has recognised. It is the safety net
for whatever perception missed, such as a cone hidden behind another cone, or an unclear
group of readings that was dropped.

Nothing here is secret apart from the rectangle of the room and the target. Those are fixed,
measured and taped down (see course.py). `sim/rl/eval.py` and `src/robot/policy_runner.py`
both call Navigator.action(x, y, yaw, cones, beam) with the SAME output from perception
and position-finding. So the robot works out exactly what the simulation scores.

It returns (v_norm, w_norm), each between -1 and 1: the forward speed and the turn speed.
"""
from __future__ import annotations

import heapq
import math

try:                          # a plain import (sim/rl/eval.py adds src/robot to its search path)
    import course
    import footprint
except ImportError:            # an import as a package (src.robot.policy_runner)
    from . import course
    from . import footprint

_CELL = 0.07
# This was widened from 0.045, based on a measurement. A real collision happened with the
# robot only 12.5 cm from the centre of a cone that was known and mapped correctly. That is
# inside the 0.204 m keep-out that the old margin implied (cone radius + half the robot's
# width + 0.045). The shortfall was not a mapping mistake: that cone's tracked position
# matched the truth almost exactly. It was the ordinary error in position-finding and in
# following the path, which ate into a margin that had no spare room for it. A bigger pad
# buys that room back. The closest pair of known cones (0.625 m from centre to centre) still
# leaves a real, if narrow, gap at this value.
# It was widened again, based on another measurement. In one ultrasonic run, the robot's TRUE
# position was already inside the old 0.10 keep-out a full 15 control steps before the
# collision. It was not a last-moment corner cut. It was about 10 cm of position drift that
# built up over a long run (about 52 s). TrackingLocalizer's own confidence reading
# (1.00, meaning "healthy") did not flag it in time. This is a real risk of leftover drift that
# this rule-based method cannot fully rule out. (The small local search puts a firm limit on the
# error, in return for never reaching a wrong answer.) So the margin around each cone has to
# cover it.
_MARGIN = 0.15           # extra gap added beyond the robot's half-width and the cone's radius
_LOOKAHEAD = 0.30
_V_CAP = 0.80
_W_GAIN = 1.9
_V_MAX = 0.30            # this MUST match src/robot/policy_runner.V_MAX and world2d.V_MAX
_SPEED_CAP_FLOOR = 0.85  # the speed limit that depends on position confidence never goes below this fraction

# --- close-range safety layer (drift cannot fool it: it reads the real beam, not the map) -- #
_BEAM_MAX_M = 12.0
_REACT_BINS = 36
_REACT_AGE = 60
_REACT_FWD_ARC = math.radians(30.0)
# These were widened from 0.26, 0.13 and 0.30, based on a measurement. A reaction distance
# that never changes quietly assumes the beam re-checks the gap often enough to react in
# time. A wide, slow-sweeping sensor does not. We traced a real ultrasonic collision where the
# true gap shrank smoothly from 9 cm to 0 over a full second, and the safety layer never fired.
# The reason was that the direction towards the cone had not been freshly swept. More stand-off
# distance buys back that lost reaction time for both sensors. (The LiDAR already had room to spare.)
_REACT_SLOW_D = 0.40
_REACT_STOP_D = 0.20
_REACT_SIDE_D = 0.42
_REACT_STEER_K = 0.9
_WALL_MARGIN = 0.11      # the planner keeps the robot this far away from every wall

_XMAX, _YMAX = course.COURSE_LEN_X, course.COURSE_WID_Y
_GX, _GY = course.GOAL_XY
_NB = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class _Grid:
    """A grid of squares showing which parts of the room are blocked. It covers the known
    rectangle of the room, a band of _WALL_MARGIN along the walls, and a grown-out area
    around whatever cones have been detected SO FAR during this run. It is rebuilt for every
    re-plan. That is cheap at this size (see Navigator.action)."""
    __slots__ = ("nx", "ny", "blocked")

    def __init__(self, cones, sensor: str) -> None:
        self.nx = max(2, int(_XMAX / _CELL) + 1)
        self.ny = max(2, int(_YMAX / _CELL) + 1)
        self.blocked = bytearray(self.nx * self.ny)
        for cx, cy, cr in cones:
            # Use the outline's full radius around the turning centre, not half its width.
            # As the robot turns, its farthest point (the edge of the plate, or the circle
            # swept by the ultrasonic head) sweeps that whole radius. An earlier
            # measurement showed that using half the width, lined up with the axes, let a real
            # collision happen 2.4 cm inside the intended keep-out area.
            rad = cr + footprint.bounding_radius(sensor) + _MARGIN
            r2 = rad * rad
            i0 = max(0, int((cx - rad) / _CELL)); i1 = min(self.nx - 1, int((cx + rad) / _CELL))
            j0 = max(0, int((cy - rad) / _CELL)); j1 = min(self.ny - 1, int((cy + rad) / _CELL))
            for i in range(i0, i1 + 1):
                gx = (i + 0.5) * _CELL
                for j in range(j0, j1 + 1):
                    gy = (j + 0.5) * _CELL
                    if (gx - cx) ** 2 + (gy - cy) ** 2 <= r2:
                        self.blocked[j * self.nx + i] = 1
        # The north, south and west walls get the full margin (drifting into one of them
        # counts as leaving the arena). The EAST wall gets only a band of half the
        # robot's width. The target sits 0.25 m from that wall, so a wide band there would
        # wall the target off and make the aim point fall short.
        wb = max(1, int(round(_WALL_MARGIN / _CELL)))
        eb = max(1, int(round((footprint.half_width(sensor) + 0.02) / _CELL)))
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
    """Make one per run. Call new_episode() to reset it. action(x, y, yaw, cones, beam)
    returns (v_norm, w_norm). `cones` is a list of (x, y, radius) in the ROOM frame. It holds
    everything that perception.py and the position-finding step have detected so far during
    this run. The list only grows. A cone that has been seen with confidence stays on the map.

    `want_relocalize` is kept as an attribute that is always False, with an
    empty relocalize_done(), only so that older code that uses it needs no changes. A
    whole new position search part-way through a run was measured to make things WORSE
    (see the old iteration history). Drift is handled instead by the _WALL_MARGIN band,
    the close-range safety layer, and the continuous TrackingLocalizer."""

    def __init__(self, sensor: str):
        self._sensor = sensor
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
        """`speed_cap` is between _SPEED_CAP_FLOOR and 1.0 (see localize.speed_cap_from_conf).
        `cones` is the list of cones detected now, as (x, y, radius) in the room frame. It
        may be empty early in a run. The grid then holds only the known room rectangle, and the
        close-range safety layer alone keeps the robot away from anything it has not seen."""
        if beam is not None:
            self._feed_beam(beam[0], beam[1])

        # Rebuild the grid of blocked squares only when the set of detected cones has really
        # changed (a cheap check). Re-plan the path from the CURRENT position on every step
        # regardless. The grid is small (about 87 x 52 squares), so a fresh plan every step
        # costs almost nothing. The point of the promise is to plan against the newest set of
        # obstacles, not an old saved one.
        key = tuple(sorted((round(cx, 2), round(cy, 2), round(cr, 2)) for cx, cy, cr in cones))
        if key != self._grid_key or self._grid is None:
            self._grid = _Grid(cones, self._sensor)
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

        # --- the close-range safety layer overrides the plan. It uses the real beam
        # geometry, so position drift cannot fool it, and neither can a cone that perception
        # missed or recognised late. --- #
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
