"""
expert.py  --  a PRIVILEGED scripted navigator, for behaviour-cloning warm-start.

A* on a coarse occupancy grid of the KNOWN static cone map (+ walls), then
pure-pursuit along the path. Deterministic, never gets stuck in a local minimum
(unlike a potential field -- which timed out 82% here). Given the TRUE robot
pose it returns a (v_norm, w_norm) action in [-1,1]^2.

TRAINING ONLY. Reads privileged state (world.x/y/yaw, world._cones_s, bounds)
the policy never sees. Its ONLY use is to generate imitation targets so the
policy starts competent before PPO -- the LeRobot / HIL-SERL pattern for tasks
PPO can't discover from scratch. Never exported, never on the robot.
"""
from __future__ import annotations

import heapq
import math

from world2d import V_MAX, W_MAX, ROBOT_HALF_L, ROBOT_HALF_W

_CELL = 0.07
_INFLATE = max(ROBOT_HALF_L, ROBOT_HALF_W) + 0.16     # cone_r added per-cone below (margin)
_LOOKAHEAD = 0.30                                     # pure-pursuit carrot distance (m)
_V_CAP = 0.78                                         # fraction of V_MAX
_W_GAIN = 1.9                                         # heading-error -> omega (was 2.2; less overshoot)


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class _Grid:
    __slots__ = ("nx", "ny", "blocked", "x0", "y0")

    def __init__(self, world):
        xmin, xmax, ymin, ymax = world.bounds
        self.x0, self.y0 = xmin, ymin
        self.nx = max(2, int((xmax - xmin) / _CELL) + 1)
        self.ny = max(2, int((ymax - ymin) / _CELL) + 1)
        self.blocked = bytearray(self.nx * self.ny)
        for cx, cy, cr, _ in (world._cones_s or []):
            rad = cr + _INFLATE
            i0 = max(0, int((cx - rad - xmin) / _CELL)); i1 = min(self.nx - 1, int((cx + rad - xmin) / _CELL))
            j0 = max(0, int((cy - rad - ymin) / _CELL)); j1 = min(self.ny - 1, int((cy + rad - ymin) / _CELL))
            r2 = rad * rad
            for i in range(i0, i1 + 1):
                gx = xmin + (i + 0.5) * _CELL
                for j in range(j0, j1 + 1):
                    gy = ymin + (j + 0.5) * _CELL
                    if (gx - cx) ** 2 + (gy - cy) ** 2 <= r2:
                        self.blocked[j * self.nx + i] = 1
        # a 1-cell wall margin
        for i in range(self.nx):
            self.blocked[i] = 1; self.blocked[(self.ny - 1) * self.nx + i] = 1
        for j in range(self.ny):
            self.blocked[j * self.nx] = 1; self.blocked[j * self.nx + self.nx - 1] = 1

    def cell(self, x, y):
        i = min(self.nx - 1, max(0, int((x - self.x0) / _CELL)))
        j = min(self.ny - 1, max(0, int((y - self.y0) / _CELL)))
        return i, j

    def free(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny and not self.blocked[j * self.nx + i]

    def world_xy(self, i, j):
        return self.x0 + (i + 0.5) * _CELL, self.y0 + (j + 0.5) * _CELL


_NB = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
       (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))


def _astar(g: _Grid, s, t):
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
                path.append(g.world_xy(*cur))
                cur = came[cur]
            return path[::-1]
        ci, cj = cur
        for di, dj, cost in _NB:
            ni, nj = ci + di, cj + dj
            if not g.free(ni, nj):
                continue
            if di and dj and (not g.free(ci + di, cj) or not g.free(ci, cj + dj)):
                continue                                   # no corner-cutting
            ng = gsc[cur] + cost
            if ng < gsc.get((ni, nj), 1e18):
                gsc[(ni, nj)] = ng
                came[(ni, nj)] = cur
                h = math.hypot(ni - t[0], nj - t[1])
                heapq.heappush(openq, (ng + h, (ni, nj)))
    return None


def _nearest_free(g, c):
    ci, cj = c
    for rad in range(1, 12):
        for di in range(-rad, rad + 1):
            for dj in range(-rad, rad + 1):
                if g.free(ci + di, cj + dj):
                    return (ci + di, cj + dj)
    return None


class ExpertPlanner:
    """One per env -- caches the A* path (the map is static per episode).

    replan_every: A* replan cadence in calls. 4 keeps BC collection fast; pass 1
    for the tightest drift-off-path recovery (BC data quality > collection speed).
    """

    def __init__(self, replan_every: int = 4):
        self._grid = None
        self._path = None
        self._layout_id = None
        self._replan_every = max(1, int(replan_every))

    def new_episode(self):
        self._path = None
        self._since = 0

    def _ensure(self, world, sx, sy):
        lid = id(world.layout)
        if lid != self._layout_id or self._grid is None:
            self._grid = _Grid(world)          # cone footprints per layout (cone size varies by curric)
            self._layout_id = lid
            self._path = None
        # re-plan from the current cell every few steps (drift-off-path recovery,
        # while keeping BC collection fast -- A* replan each call is the cost).
        self._since = getattr(self, "_since", 0) - 1
        if self._path is None or self._since <= 0:
            g = self._grid
            self._path = _astar(g, g.cell(sx, sy),
                                g.cell(world.goal_x, world.goal_y)) or \
                [(world.goal_x, world.goal_y)]
            self._since = self._replan_every

    def action(self, world, pose=None) -> tuple[float, float]:
        """pose = (x, y, yaw) to pure-pursuit FROM. Default = the true world pose
        (privileged, for standalone eval / the ceiling). For behaviour cloning,
        pass the SAME dead-reckoned localiser-seeded pose the policy observes
        (world.ox/oy/oyaw) so the imitation target is consistent with the obs --
        cloning true-pose actions onto drifting-pose observations is why the
        Session-2 BC converged on MSE but cleared 0%. A* still routes on the known
        static cone map; only the tracking frame changes."""
        x, y, yaw = (world.x, world.y, world.yaw) if pose is None else pose
        self._ensure(world, x, y)
        gx, gy = world.goal_x, world.goal_y
        dg = math.hypot(gx - x, gy - y)

        # carrot: first path point at least _LOOKAHEAD ahead of the robot
        carrot = (gx, gy)
        for px, py in self._path:
            if math.hypot(px - x, py - y) >= _LOOKAHEAD:
                carrot = (px, py)
                break
        if dg < _LOOKAHEAD:
            carrot = (gx, gy)

        err = _wrap(math.atan2(carrot[1] - y, carrot[0] - x) - yaw)
        w_norm = max(-1.0, min(1.0, _W_GAIN * err))
        align = max(0.0, math.cos(err)) ** 1.5
        # ease off speed on a hard turn (don't arc wide into a cone); park near goal
        v = V_MAX * _V_CAP * (0.22 + 0.78 * align)
        if dg < 0.55:
            v *= max(0.12, dg / 0.55)
        v_norm = max(-1.0, min(1.0, (v / V_MAX) * 2.0 - 1.0))
        return float(v_norm), float(w_norm)


_SHARED = ExpertPlanner()


def expert_action(world) -> tuple[float, float]:
    """Convenience: a process-wide planner (fine for single-env scripts). For a
    VecEnv give each env its own ExpertPlanner()."""
    return _SHARED.action(world)
