"""
obs_spec.py  --  the ONE definition of the policy's observation vector.

Imported by BOTH the training env (sim/rl/env.py) and the on-robot runner
(policy_runner.py), so the 84 numbers the network sees are constructed by the
exact same code in simulation and on hardware -- there is no second copy to
drift. Nothing sim-specific lives here: it takes plain pose + reading numbers.

Layout (84):
    [0]      bearing / 180                     current spinning-beam sample
    [1]      range   / BEAM_MAX_M
    [2]      valid   (1.0 = echo, 0.0 = none)
    [3..6]   x, y, cos(yaw), sin(yaw)          ONBOARD dead-reckoned pose
    [7..9]   vx, vy(=0), omega                 body velocity estimate
    [10,11]  prev_v, prev_omega                own last command
    [12..83] (x_body, y_body, present) x 24    the 24 obstacle points nearest the
                                               robot, taken from a map that keeps
                                               EVERY point measured this episode
                                               (see ObstacleMap), each re-expressed
                                               in the current dead-reckoned body frame

The obstacle map is persistent: a measured point stays until the episode resets.
A fresh reading within MAP_MERGE_M of a known point updates that point in place
instead of adding a duplicate (a re-measurement -- rare in practice).
"""

from __future__ import annotations

import math

BEAM_MAX_M = 12.0            # LD19 rated range -- the obs range ceiling / "no echo" level
CLOUD_PTS = 24               # obs slots: the 24 map points nearest the robot
OBS_DIM = 12 + 3 * CLOUD_PTS  # 84

MAP_MERGE_M = 0.12          # a new hit this close to a known point == the same point
MAP_MAX = 600              # hard cap on distinct remembered points (an episode rarely nears it)
_CELL = MAP_MERGE_M         # spatial-hash cell size

# scan origin ahead of robot centre. NOMINAL values (hardware/FIT_REPORT.md); the
# sim spans a DR band around them but feeds build_obs these same nominal numbers,
# so sim and robot carry the identical small offset error.
LIDAR_FWD_M = 0.055
SONAR_FWD_M = 0.034
SONAR_ARM_M = 0.055          # HC-SR04 head radius from the turret spin axis


class ObstacleMap:
    """Every obstacle point the beam has measured this episode, in the onboard
    dead-reckoning frame, kept from reset to reset. Spatially hashed so add() and
    nearest() stay cheap as the map fills. A hit within MAP_MERGE_M of a known
    point nudges that point instead of adding a new one."""

    __slots__ = ("_g", "n", "_cache")

    def __init__(self) -> None:
        self._g: dict[tuple[int, int], list[list[float]]] = {}
        self.n = 0
        self._cache = None            # (qx, qy, k, result) -- reused while the robot barely moved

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
                    dx = p[0] - x
                    dy = p[1] - y
                    if dx * dx + dy * dy < m2:
                        p[0] = 0.5 * (p[0] + x)      # re-measured: nudge toward the new read
                        p[1] = 0.5 * (p[1] + y)
                        return                       # set unchanged -> keep the nearest() cache
        if self.n >= MAP_MAX:
            return
        g.setdefault((cx, cy), []).append([x, y])
        self.n += 1
        self._cache = None                           # a new point may enter any nearest() top-k

    def points(self) -> list[list[float]]:
        return [p for cell in self._g.values() for p in cell]

    def nearest(self, x: float, y: float, k: int) -> list[list[float]]:
        if self.n <= k:
            return self.points()
        c = self._cache
        if c is not None and c[2] == k:
            dx = c[0] - x
            dy = c[1] - y
            if dx * dx + dy * dy < (0.5 * _CELL) ** 2:   # robot barely moved -> reuse
                return c[3]
        cx, cy = int(math.floor(x / _CELL)), int(math.floor(y / _CELL))
        g = self._g
        cands: list[list[float]] = []
        ring = 0
        extra = 0
        while extra < 2 and ring < 4096:
            if ring == 0:
                cells = [(cx, cy)]
            else:
                cells = []
                for i in range(-ring, ring + 1):
                    cells.append((cx + i, cy - ring))
                    cells.append((cx + i, cy + ring))
                for j in range(-ring + 1, ring):
                    cells.append((cx - ring, cy + j))
                    cells.append((cx + ring, cy + j))
            for c in cells:
                cell = g.get(c)
                if cell:
                    cands.extend(cell)
            ring += 1
            if len(cands) >= k:
                extra += 1                          # sweep two rings past first fill, then stop
        cands.sort(key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2)
        res = cands[:k]
        self._cache = (x, y, k, res)
        return res


def new_map() -> ObstacleMap:
    """A fresh episode map -- call once per episode / run."""
    return ObstacleMap()


def build_obs(b_deg: float, r_cm: float,
              x: float, y: float, yaw: float,
              v_est: float, w_est: float,
              prev, omap: ObstacleMap,
              fwd_offset_m: float, arm_m: float) -> list[float]:
    """One observation vector (list of 84 floats). Also records this step's hit in
    `omap` (persistent, dead-reckoning frame).

    b_deg, r_cm  -- the raw sensor sample (sensor physics happen upstream)
    x, y, yaw    -- the onboard dead-reckoned pose
    prev         -- (prev_v_norm, prev_omega_norm), the last action, each in [-1, 1]
    omap         -- the episode obstacle map (ObstacleMap)
    fwd_offset_m -- scan origin ahead of robot centre
    arm_m        -- spinning-sonar head radius (0 for LiDAR)
    """
    r_cm = min(r_cm, BEAM_MAX_M * 100.0)
    r_m = r_cm / 100.0
    b_n = b_deg / 180.0
    r_n = r_cm / (BEAM_MAX_M * 100.0)
    valid = 0.0 if r_cm >= BEAM_MAX_M * 100.0 - 0.1 else 1.0

    wa = yaw + math.radians(b_deg)
    if valid:
        sx = x + fwd_offset_m * math.cos(yaw) + arm_m * math.cos(wa)
        sy = y + fwd_offset_m * math.sin(yaw) + arm_m * math.sin(wa)
        omap.add(sx + r_m * math.cos(wa), sy + r_m * math.sin(wa))

    c, s = math.cos(yaw), math.sin(yaw)
    obs = [b_n, r_n, valid, x, y, c, s, v_est, 0.0, w_est, prev[0], prev[1]]
    pts = omap.nearest(x, y, CLOUD_PTS)
    for hx, hy in pts:
        dx, dy = hx - x, hy - y
        obs.append((dx * c + dy * s) / BEAM_MAX_M)     # body +x (forward)
        obs.append((-dx * s + dy * c) / BEAM_MAX_M)    # body +y (left)
        obs.append(1.0)
    obs.extend([0.0] * (3 * (CLOUD_PTS - len(pts))))    # pad empty slots
    return obs
