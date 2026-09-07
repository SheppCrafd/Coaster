"""
reactive_expert.py  --  a POSE-ROBUST scripted navigator for behaviour cloning.

The A* + pure-pursuit ExpertPlanner clears 100% on the TRUE pose but 0% on the
localiser-seeded drifting pose -- pure-pursuit follows a precise waypoint path,
so a 0.3 m pose error walks it into a cone. Precise absolute SLAM from a spinning
single beam in this near-symmetric room is not learnable (locP floors ~0.25 over
5 runs).

This planner needs only a ROUGH pose: a goal BEARING (good ~90% of the time from
the localiser axis) + a local polar clearance histogram (VFH-style). It picks the
freest heading nearest the goal bearing and eases speed by forward clearance. A
0.3 m pose error barely moves the histogram, so the "go through the gap toward
the goal" decision is stable -- exactly the behaviour a policy CAN clone and run
from its own imprecise pose estimate.

TRAINING ONLY. Reads world._cones_s / bounds (privileged full-map clearance) but
emits actions from a rough pose; the policy clones them from its own sparse beam
obs. Never exported, never on the robot.
"""
from __future__ import annotations

import math

from world2d import V_MAX, W_MAX


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _ray_clear(x, y, ang, cones, xmin, xmax, ymin, ymax, cap=1.8):
    """Distance from (x,y) along `ang` to the nearest cone circle or wall, capped."""
    c, s = math.cos(ang), math.sin(ang)
    # walls
    d = cap
    if c > 1e-6:
        d = min(d, (xmax - x) / c)
    elif c < -1e-6:
        d = min(d, (xmin - x) / c)
    if s > 1e-6:
        d = min(d, (ymax - y) / s)
    elif s < -1e-6:
        d = min(d, (ymin - y) / s)
    # cones (circle intersection along the ray)
    for cx, cy, cr, _ in (cones or []):
        ox, oy = x - cx, y - cy
        b = ox * c + oy * s
        cc = ox * ox + oy * oy - (cr + 0.11) ** 2      # + robot half-width margin
        disc = b * b - cc
        if disc > 0.0:
            t = -b - math.sqrt(disc)
            if 0.0 < t < d:
                d = t
    return max(0.0, d)


class ReactivePlanner:
    """One per env; stateless bar a tiny anti-oscillation memory."""

    def __init__(self):
        self._last_h = 0.0

    def new_episode(self):
        self._last_h = 0.0

    def action(self, world, pose=None) -> tuple[float, float]:
        x, y, yaw = (world.x, world.y, world.yaw) if pose is None else pose
        gx, gy = world.goal_x, world.goal_y
        xmin, xmax, ymin, ymax = world.bounds
        cones = getattr(world, "_cones_s", None)

        dg = math.hypot(gx - x, gy - y)
        goal_brg = _wrap(math.atan2(gy - y, gx - x) - yaw)     # body frame

        if dg < 0.45:                                          # home in on the goal
            w_norm = max(-1.0, min(1.0, 2.4 * goal_brg))
            v = V_MAX * 0.5 * max(0.15, min(1.0, dg / 0.45)) * max(0.1, math.cos(goal_brg))
            return max(-1.0, min(1.0, (v / V_MAX) * 2.0 - 1.0)), w_norm

        # polar clearance histogram: candidate body-frame headings, pick the freest
        # one nearest the goal bearing (VFH). Bias toward the previous choice to
        # damp oscillation.
        best_h, best_score = 0.0, -1e18
        n = 41
        for i in range(n):
            th = -1.4 + 2.8 * i / (n - 1)                      # +-80 deg from forward
            clr = _ray_clear(x, y, yaw + th, cones, xmin, xmax, ymin, ymax, cap=1.8)
            score = (min(clr, 1.6)
                     - 1.15 * abs(_wrap(th - goal_brg))        # want it aimed at the goal
                     - 0.25 * abs(_wrap(th - self._last_h)))    # want it stable
            if clr < 0.28:
                score -= 6.0                                   # never pick a blocked heading
            if score > best_score:
                best_score, best_h = score, th
        self._last_h = best_h

        clr_ahead = _ray_clear(x, y, yaw, cones, xmin, xmax, ymin, ymax, cap=1.0)
        w_norm = max(-1.0, min(1.0, 1.9 * best_h))
        align = max(0.0, math.cos(best_h))
        v = V_MAX * 0.72 * min(1.0, clr_ahead / 0.6) * (0.28 + 0.72 * align)
        v_norm = max(-1.0, min(1.0, (v / V_MAX) * 2.0 - 1.0))
        return float(v_norm), float(w_norm)
