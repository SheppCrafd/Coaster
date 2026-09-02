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
    [12..83] (x_body, y_body, present) x 24    rolling local obstacle cloud,
                                               each hit re-expressed in the CURRENT
                                               dead-reckoned body frame (scan deskew)
"""

from __future__ import annotations

import math
from collections import deque

BEAM_MAX_M = 12.0            # LD19 rated range -- the obs range ceiling / "no echo" level
CLOUD_PTS = 24               # rolling local obstacle cloud depth
OBS_DIM = 12 + 3 * CLOUD_PTS  # 84

# scan origin ahead of robot centre. NOMINAL values (hardware/FIT_REPORT.md); the
# sim spans a DR band around them and passes its per-episode draw in explicitly.
LIDAR_FWD_M = 0.055
SONAR_FWD_M = 0.034
SONAR_ARM_M = 0.055          # HC-SR04 head radius from the turret spin axis


def new_cloud() -> deque:
    """A fresh rolling cloud -- call once per episode / run."""
    return deque(maxlen=CLOUD_PTS)


def build_obs(b_deg: float, r_cm: float,
              x: float, y: float, yaw: float,
              v_est: float, w_est: float,
              prev, cloud: deque,
              fwd_offset_m: float, arm_m: float) -> list[float]:
    """One observation vector (list of 84 floats). Also pushes this step's hit
    into `cloud` (a deque of world-frame (x, y) points in the dead-reckoning frame).

    b_deg, r_cm  -- the raw sensor sample (sensor physics happen upstream)
    x, y, yaw    -- the onboard dead-reckoned pose
    prev         -- (prev_v_norm, prev_omega_norm), the last action, each in [-1, 1]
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
        cloud.append((sx + r_m * math.cos(wa), sy + r_m * math.sin(wa)))

    c, s = math.cos(yaw), math.sin(yaw)
    obs = [b_n, r_n, valid, x, y, c, s, v_est, 0.0, w_est, prev[0], prev[1]]
    for hx, hy in cloud:
        dx, dy = hx - x, hy - y
        obs.append((dx * c + dy * s) / BEAM_MAX_M)     # body +x (forward)
        obs.append((-dx * s + dy * c) / BEAM_MAX_M)    # body +y (left)
        obs.append(1.0)
    obs.extend([0.0] * (3 * (CLOUD_PTS - len(cloud))))  # pad empty slots
    return obs
