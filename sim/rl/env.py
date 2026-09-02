"""
env.py  --  Gymnasium environment for the streaming obstacle-avoidance policy.

One step = 1 / ctrl_hz seconds (~50 Hz). The observation is a straight port of
the original lekiwi_isaacsim cone-nav policy obs -- sensor + proprioception, no
privileged goal/cone state:

    [ bearing/180 , range/BEAM_MAX , valid ,          # the spinning beam (2 numbers + a flag)
      x , y , cos(yaw) , sin(yaw) ,                    # base_pose_2d  (wheel odometry)
      vx , vy , omega ,                                # base_velocity_2d
      prev_v , prev_omega ]                            # own last command (autoregressive)

Action is (v, omega). The goal is ALWAYS the fixed disc at the far +x end of the
course, so with its own pose the policy can learn "head down-course, around the
cones" without ever being told where the goal is.

Reward + terminations are the original's, term for term (weights 1.0 / 100 / 5 /
0.01): potential-based approach shaping, a one-shot success bonus once the whole
footprint is inside the goal disc and HELD 0.5 s, a per-step cone-contact
penalty, an action-smoothness penalty; fail on cone contact or leaving the
footprint, succeed on the held goal, else time out at 30 s.

Per episode a fresh domain-randomisation config (sim/domain_randomization.py) is
sampled onto the robot dynamics + sensor model, and a fresh course seed is drawn,
so the policy trains across the whole spread of real-robot behaviour and the
whole course seed space.
"""

from __future__ import annotations

import math
import random
import sys
from collections import deque
from pathlib import Path

import numpy as np
import gymnasium as gym
from gymnasium import spaces

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))   # sim/
import domain_randomization as dr                              # noqa: E402
from world2d import (World, Dynamics, SensorModel,             # noqa: E402
                     V_MAX, W_MAX, BEAM_MAX_M, EP_LEN_S, HOLD_S,
                     LIDAR_BEAM_HALFWIDTH_DEG)

OBS_DIM = 12
ACT_DIM = 2                       # [v in 0..1 after remap, omega in -1..1]
HARD_STEP_CAP = int(EP_LEN_S * 50 * 1.5)   # safety only; real end is world.t >= EP_LEN_S

# reward weights -- identical to the original env_cfg_base.RewardsCfg
W_APPROACH = 1.0
W_SUCCESS = 100.0
W_COLLISION = 5.0
W_SMOOTH = 0.01


class AvoidEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, sensor: str = "lidar", pinned: bool = False,
                 seed: int | None = None, course_mode: str = "random"):
        super().__init__()
        assert sensor in ("lidar", "sonar")
        assert course_mode in ("random", "heldout", "hero")
        self.sensor = sensor
        self.pinned = pinned
        self.course_mode = course_mode
        self.rng = random.Random(seed)
        self.observation_space = spaces.Box(-10.0, 10.0, (OBS_DIM,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (ACT_DIM,), np.float32)
        self.world: World | None = None
        self._n = 0
        self._act_buf: deque = deque()
        self._prev = np.zeros(ACT_DIM, np.float32)
        self._prev_gd = 0.0
        self._hold_req = 25
        self._success_fired = False

    # -- DR config -> robot ------------------------------------------ #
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
                              sweep_wobble=0.0 if z else cfg.sonar_spin_wobble,
                              beam_half_deg=14.0 if z else cfg.sonar_half_angle_deg,
                              bearing_read_err_deg=0.0 if z else cfg.encoder_angle_err_deg,
                              range_scale=1.0 if z else cfg.sos_temp_scale,
                              range_noise_m=0.0 if z else 0.010,
                              range_quant_m=0.0 if z else 0.003,
                              dropout=0.0 if z else 0.02,
                              ring_min_cm=0.0 if z else cfg.sonar_ring_min_cm,
                              phantom_prob=0.0 if z else cfg.sonar_multipath_prob,
                              specular_dropout=cfg.sonar_specular_dropout,
                              jitter_v_ref=0.2, **common)
        else:
            sen = SensorModel(kind="lidar",
                              sweep_dps=450.0,
                              beam_half_deg=LIDAR_BEAM_HALFWIDTH_DEG,
                              range_noise_m=cfg.lidar_range_noise_m,
                              range_quant_m=0.0 if z else 0.015,      # LD19 ~15 mm resolution
                              dropout=cfg.lidar_dropout_frac,
                              misread_prob=0.0 if z else cfg.lidar_misread_prob,
                              dark_dropout=cfg.lidar_dark_dropout,
                              jitter_v_ref=0.2, **common)

        self.world = World(
            dyn=dyn, sen=sen, rng=random.Random(ep ^ 0x9E3779B9),
            course_mode=self.course_mode,
            spawn_pos_jitter_m=0.0 if z else 0.03,
            spawn_yaw_jitter_deg=0.0 if z else 3.0,
            cone_pos_jitter_m=0.0 if z else cfg.obstacle_pos_noise_m,
            n_clutter=0 if z else r.randint(6, 16),      # == lekiwi randomize_surroundings_clutter
            ep_len_s=EP_LEN_S,
        )
        self._hold_req = max(1, round(HOLD_S * dyn.ctrl_hz))
        self._act_buf = deque([np.zeros(ACT_DIM, np.float32)] * dyn.act_delay_steps,
                              maxlen=max(1, dyn.act_delay_steps))

    # -- observation ---------------------------------------------- #
    def _obs(self) -> np.ndarray:
        w = self.world
        b_deg, r_cm = w.beam_reading()
        r_m = r_cm / 100.0
        valid = 0.0 if r_m >= BEAM_MAX_M - 1e-3 else 1.0
        return np.array([
            b_deg / 180.0,
            min(r_m, BEAM_MAX_M) / BEAM_MAX_M,
            valid,
            w.x, w.y, math.cos(w.yaw), math.sin(w.yaw),
            w.v, 0.0, w.w,                              # vx, vy(=0 unicycle), omega
            self._prev[0], self._prev[1],
        ], np.float32)

    # -- gym API ------------------------------------------------ #
    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng.seed(seed)
        self._configure()
        self.world.reset()
        self._n = 0
        self._prev[:] = 0.0
        self._prev_gd = self.world.goal_dist()
        self._success_fired = False
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        self._act_buf.append(a.copy())
        da = self._act_buf[0]                              # delayed command actually applied
        v_cmd = (da[0] * 0.5 + 0.5) * V_MAX
        w_cmd = da[1] * W_MAX
        self.world.step(v_cmd, w_cmd)
        self._n += 1

        # ---- reward: the original's four terms, weights 1.0 / 100 / 5 / 0.01 ----
        gd = self.world.goal_dist()
        r = W_APPROACH * (self._prev_gd - gd)                       # potential-based approach shaping
        self._prev_gd = gd
        r -= W_SMOOTH * float(np.sum((a - self._prev) ** 2))        # action smoothness
        if self.world.collided():
            r -= W_COLLISION                                        # per-step cone-contact penalty
        if not self._success_fired and self.world.hold_steps == self._hold_req:
            r += W_SUCCESS                                          # one-shot success bonus
            self._success_fired = True
        self._prev[:] = a

        # ---- terminations: cone contact / out of bounds / held goal / timeout ----
        terminated = truncated = False
        info = {}
        if self.world.collided():
            terminated = True
            info["outcome"] = "collision"
        elif self.world.out_of_bounds():
            terminated = True
            info["outcome"] = "out_of_bounds"
        elif self.world.succeeded(self._hold_req):
            terminated = True
            info["outcome"] = "cleared"
        elif self.world.t >= EP_LEN_S or self._n >= HARD_STEP_CAP:
            truncated = True
            info["outcome"] = "timeout"

        info["min_clearance_cm"] = self.world.min_clearance_m() * 100.0
        info["goal_dist_m"] = gd
        info["t_s"] = self.world.t
        return self._obs(), float(r), terminated, truncated, info


def make_env(sensor: str, pinned: bool = False, seed: int | None = None,
             course_mode: str = "random"):
    return AvoidEnv(sensor=sensor, pinned=pinned, seed=seed, course_mode=course_mode)
