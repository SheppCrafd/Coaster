"""
env.py  --  Gymnasium environment for the streaming obstacle-avoidance policy.

One step = 1 / ctrl_hz seconds (~50 Hz). Every step the policy gets TWO sensor
numbers -- the current beam bearing and its range -- plus its own last command
(autoregressive; identical in sim and on the robot, so it adds no sim-to-real
gap). It outputs (v, omega). The recurrent policy has to integrate the sweeping
beam over time into a sense of what's around it.

Per episode a fresh domain-randomisation config (sim/domain_randomization.py) is
sampled and mapped onto the robot dynamics + sensor model, so the policy trains
across the whole spread of real-robot behaviour.
"""

from __future__ import annotations

import random
import sys
from collections import deque
from pathlib import Path

import numpy as np
import gymnasium as gym
from gymnasium import spaces

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # sim/
import domain_randomization as dr                              # noqa: E402
from world2d import World, Dynamics, SensorModel, V_MAX, W_MAX, BEAM_MAX_M, \
    FINISH_X, START_XY                                          # noqa: E402

OBS_DIM = 5           # [bearing_norm, range_norm, prev_v, prev_w, range_valid]
ACT_DIM = 2           # [v in 0..1, omega in -1..1]
MAX_STEPS = 2000      # 40 s at 50 Hz
GOAL_X = FINISH_X


class AvoidEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, sensor: str = "lidar", pinned: bool = False, seed: int | None = None):
        super().__init__()
        assert sensor in ("lidar", "sonar")
        self.sensor = sensor
        self.pinned = pinned
        self.rng = random.Random(seed)
        self.np_random_seed = seed
        self.observation_space = spaces.Box(-5.0, 5.0, (OBS_DIM,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (ACT_DIM,), np.float32)
        self.world: World | None = None
        self._n = 0
        self._act_buf: deque = deque()
        self._prev = np.zeros(ACT_DIM, np.float32)
        self._start_dist = 1.0

    # -- DR config -> robot -------------------------------------------- #
    def _configure(self) -> None:
        ep = self.rng.randrange(1 << 30)
        r = self.rng
        cfg = dr.PINNED if self.pinned else dr.sample(seed=ep, run_idx=ep % 10,
                                                      n_runs=10, build_seed=ep // 10)
        son = self.sensor == "sonar"
        z = self.pinned                              # pinned -> no fuzz

        dyn = Dynamics(
            wheel_base=0.15 * (1.0 if z else r.uniform(0.94, 1.06)),
            motor_gain=cfg.motor_gain,
            motor_tau=0.10 if z else 0.08 + 0.08 * r.random(),
            heading_bias=np.deg2rad(cfg.heading_bias_deg_per_s),
            friction_slip=0.0 if z else max(0.0, (1.0 - cfg.floor_friction) * 0.35),
            ctrl_hz=50.0 if z else (r.uniform(40.0, 50.0) if son else r.uniform(47.0, 50.0)),
            ctrl_hz_jitter=0.0 if z else 0.10,
            act_delay_steps=max(1, round(cfg.control_latency_ms / 1000.0 * (44 if son else 49))),
            latency_spike_prob=0.0 if z else cfg.latency_tail_prob,
            gain_sag=0.0 if z else cfg.drift_battery,
        )
        common = dict(
            bearing_bias_deg=0.0 if z else r.gauss(0, 1.2),          # mount tolerance
            range_bias_m=0.0 if z else r.gauss(0, 0.008),
            freeze_prob=0.0 if z else r.uniform(0.0, 0.03),
            jitter_still_deg=0.1 if z else r.uniform(0.1, 0.5),
            jitter_moving_deg=0.1 if z else r.uniform(0.8, 2.5),
        )
        if son:
            sen = SensorModel(kind="sonar",
                              sweep_dps=cfg.sonar_spin_hz * 360.0,
                              range_noise_m=0.0 if z else 0.010,
                              range_quant_m=0.0 if z else 0.003,
                              dropout=0.0 if z else 0.02,
                              phantom_prob=0.0 if z else cfg.sonar_multipath_prob,
                              specular_dropout=cfg.sonar_specular_dropout,
                              absorb_dropout=cfg.sonar_absorb_dropout,
                              jitter_v_ref=0.2, **common)
        else:
            sen = SensorModel(kind="lidar",
                              sweep_dps=450.0,
                              range_noise_m=cfg.lidar_range_noise_m,
                              range_quant_m=0.0 if z else 0.015,      # LD19 ~15 mm resolution
                              dropout=cfg.lidar_dropout_frac,
                              dark_dropout=cfg.lidar_dark_dropout,
                              jitter_v_ref=0.2, **common)

        self.world = World(
            dyn=dyn, sen=sen, rng=random.Random(ep ^ 0x9E3779B9),
            course_jitter_m=cfg.obstacle_pos_noise_m,
            course_yaw_jitter_deg=cfg.obstacle_yaw_noise_deg,
            course_size_jitter=0.0 if z else 0.20,
            n_clutter=0 if z else r.randint(4, 14),
            ep_len_s=MAX_STEPS / dyn.ctrl_hz,
        )
        self._act_buf = deque([np.zeros(ACT_DIM, np.float32)] * dyn.act_delay_steps,
                              maxlen=max(1, dyn.act_delay_steps))

    # -- observation ------------------------------------------------- #
    def _obs(self) -> np.ndarray:
        b_deg, r_cm = self.world.beam_reading()
        r_m = r_cm / 100.0
        valid = 0.0 if r_m >= BEAM_MAX_M - 1e-3 else 1.0
        return np.array([
            b_deg / 180.0,
            min(r_m, BEAM_MAX_M) / BEAM_MAX_M,
            self._prev[0],
            self._prev[1],
            valid,
        ], np.float32)

    # -- gym API --------------------------------------------------- #
    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng.seed(seed)
        self._configure()
        self.world.reset()
        self._n = 0
        self._prev[:] = 0.0
        self._dist_to_goal = GOAL_X - self.world.x
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        self._act_buf.append(a.copy())
        da = self._act_buf[0]                              # delayed command actually applied
        v_cmd = (da[0] * 0.5 + 0.5) * V_MAX
        w_cmd = da[1] * W_MAX
        self.world.step(v_cmd, w_cmd)
        self._prev[:] = a
        self._n += 1

        clear = self.world.min_clearance_m()
        dist = GOAL_X - self.world.x
        r = 3.0 * (self._dist_to_goal - dist)             # + for progress toward the far edge
        self._dist_to_goal = dist
        if clear < 0.15:
            r -= 2.0 * (0.15 - clear)                     # get-away-from-obstacles shaping
        r -= 0.01                                         # time cost
        r -= 0.02 * abs(a[1])                             # discourage thrashing the yaw

        terminated = False
        truncated = False
        info = {}
        if self.world.collided():
            r -= 12.0
            terminated = True
            info["outcome"] = "collision"
        elif self.world.finished():
            r += 12.0
            terminated = True
            info["outcome"] = "cleared"
        elif self._n >= MAX_STEPS:
            truncated = True
            info["outcome"] = "timeout"
        info["min_clearance_cm"] = clear * 100.0
        info["t_s"] = self.world.t
        return self._obs(), float(r), terminated, truncated, info


def make_env(sensor: str, pinned: bool = False, seed: int | None = None):
    return AvoidEnv(sensor=sensor, pinned=pinned, seed=seed)
