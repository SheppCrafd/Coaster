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
from course_generator import (CourseGeneratorCfg, CourseLayout,   # noqa: E402
                              ConeSpec, validate_layout)
from world2d import (World, Dynamics, SensorModel, hero_layout,   # noqa: E402
                     V_MAX, W_MAX, BEAM_MAX_M, EP_LEN_S, HOLD_S,
                     LIDAR_BEAM_HALFWIDTH_DEG, WHEEL_BASE_M,
                     LIDAR_STREAM_SWEEP_DPS)

ACT_DIM = 2                       # [v in 0..1 after remap, omega in -1..1]
BEAM_HIST = 6                     # past single-beam samples kept in the obs (the real LD19
                                 # holds a ~0.3 s cloud -> this is robot-available). MUST match
                                 # src/robot/policy_runner.BEAM_HIST
OBS_DIM = 12 + 3 * BEAM_HIST      # 12 base + (bearing, range, valid) x BEAM_HIST = 30
HARD_STEP_CAP = int(EP_LEN_S * 50 * 1.5)   # safety only; real end is world.t >= EP_LEN_S

# reward weights. Base three terms are the original env_cfg_base.RewardsCfg; the
# last two were added to get off the "freeze and time out" equilibrium that
# capped the first 4M-step run near 9% success (see docs/training.md).
W_APPROACH = 1.0        # potential-based approach shaping
W_SUCCESS = 100.0       # one-shot, on the held goal
W_COLLISION = 2.5       # per-step cone contact (was 5.0 -- dominated the approach signal)
W_SMOOTH = 0.01         # action-delta penalty
W_TIME = 0.010         # per-step; ~-14 over a full 30 s timeout -> moving beats idling
W_CLOSE = 8.0          # one-shot at any non-success episode end: fraction of the start
                       #   distance actually closed -- a goal gradient that survives a timeout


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
        self._cur_progress = 1.0        # 1.0 == full course; train.py lowers it early (curriculum)

    # -- training-only difficulty ramp --------------------------------- #
    def set_curriculum(self, progress: float) -> None:
        """progress in [0,1], global training progress. Two levers, both off by 1.0:
          * spawn -- starts as a ring hugging the goal, facing it (so the +100 is
            actually reachable and there's an early learning signal), opens up to
            anywhere / any heading by 1.0
          * cone size -- small early, straddles the real 1.0x build by 1.0
        eval never calls this (course_mode 'hero' uses the canonical spawn)."""
        self._cur_progress = float(np.clip(progress, 0.0, 1.0))

    def _hero_sized_layout(self, r: random.Random) -> CourseLayout:
        """The course is ALWAYS the hero layout -- same 14 cone positions, same
        footprint, same goal. The only per-episode variation is one cone SIZE,
        uniform across all 14 cones. Spawn pose stays fully randomised (the task's
        pre-registered given). Curriculum widens the size range with progress.
        Re-validated for reachability; falls back to the canonical hero course."""
        base = hero_layout()
        base_r = base.cones[0].radius
        base_h = base.cones[0].height
        cfg = CourseGeneratorCfg()
        wm = cfg.robot_radius_m + cfg.robot_clearance_margin_m
        p = self._cur_progress
        if self.pinned:
            lo = hi = 1.0
        else:
            lo, hi = 0.62 + 0.23 * p, 0.75 + 0.45 * p   # p0:[.62,.75]  p1:[.85,1.20]
        gx, gy, grad = base.goal_x, base.goal_y, base.goal_radius_m
        diag = math.hypot(base.length_m, base.width_m)
        # spawn ring around the goal: small & down-course (approach side) at p=0 so
        # "drive at the goal" doesn't just run off the far wall; opens to the whole
        # course / any bearing / any heading by p=1.
        d_lo = grad + wm
        d_max = d_lo + 0.6 + p * diag                              # a little approach runway even at p=0
        bearing_spread = math.radians(40) + (math.pi - math.radians(40)) * p
        head_spread = math.radians(30) + (math.pi - math.radians(30)) * p

        for _ in range(16):
            scale = 1.0 if self.pinned else r.uniform(lo, hi)
            rad, hgt = base_r * scale, base_h * scale
            if self.pinned:
                sx, sy, sh = base.spawn_x, base.spawn_y, base.spawn_heading_rad
            else:
                d = r.uniform(d_lo, d_max)
                ba = math.pi + r.uniform(-bearing_spread, bearing_spread)   # pi => down-course
                sx = min(max(gx + d * math.cos(ba), wm), base.length_m - wm)
                sy = min(max(gy + d * math.sin(ba), wm), base.width_m - wm)
                sh = math.atan2(gy - sy, gx - sx) + r.uniform(-head_spread, head_spread)
            cand = CourseLayout(
                seed=base.seed, width_m=base.width_m, length_m=base.length_m,
                cones=[ConeSpec(c.x, c.y, rad, hgt, "cone") for c in base.cones],
                goal_x=base.goal_x, goal_y=base.goal_y, goal_radius_m=base.goal_radius_m,
                spawn_x=sx, spawn_y=sy, spawn_heading_rad=sh)
            if validate_layout(cand, cfg)[0]:
                return cand
            hi = max(lo, hi * 0.9)                    # cones too fat to leave a path -> shrink, retry
        return base                                  # give up: canonical hero

    # -- DR config -> robot ------------------------------------------ #
    def _configure(self) -> None:
        ep = self.rng.randrange(1 << 30)
        r = self.rng
        cfg = dr.PINNED if self.pinned else dr.sample(seed=ep, run_idx=ep % 10,
                                                      n_runs=10, build_seed=ep // 10)
        son = self.sensor == "sonar"
        z = self.pinned                              # pinned -> no fuzz

        dyn = Dynamics(
            wheel_base=WHEEL_BASE_M * (1.0 if z else r.uniform(0.94, 1.06)),
            motor_gain=cfg.motor_gain,
            motor_tau=0.12 if z else 0.08 + 0.08 * r.random(),   # z: nominal, == MOTOR_TAU_ODO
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
            jitter_still_deg=0.1 if z else r.uniform(0.1, 0.5),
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
                              # one live ping per step, no rolling buffer -> misses more
                              freeze_prob=0.0 if z else r.uniform(0.0, 0.03),
                              jitter_moving_deg=0.1 if z else r.uniform(0.8, 2.5),
                              ring_min_cm=0.0 if z else cfg.sonar_ring_min_cm,
                              phantom_prob=0.0 if z else cfg.sonar_multipath_prob,
                              specular_dropout=cfg.sonar_specular_dropout,
                              jitter_v_ref=0.2, **common)
        else:
            sen = SensorModel(kind="lidar",
                              sweep_dps=LIDAR_STREAM_SWEEP_DPS,
                              beam_half_deg=LIDAR_BEAM_HALFWIDTH_DEG,
                              range_noise_m=cfg.lidar_range_noise_m,
                              range_quant_m=0.0 if z else 0.015,      # LD19 ~15 mm resolution
                              dropout=cfg.lidar_dropout_frac,          # LD19 baseline no-return rate (~2%)
                              # matte plastic cones aren't glossy -> multipath-short is rare
                              misread_prob=0.0 if z else r.uniform(0.0, 0.012),
                              # ...and they aren't a *dark* target: only a little grazing loss off
                              # the curved face. cfg.lidar_dark_dropout (0.10-0.55) is for genuine
                              # low-reflectivity obstacles -- the 14-cone course has none.
                              dark_dropout=0.0 if z else r.uniform(0.0, 0.06),
                              # LD19 sample() keeps a 0.3 s rolling cloud -> the virtual beam
                              # rarely goes fully stale
                              freeze_prob=0.0 if z else r.uniform(0.0, 0.012),
                              jitter_moving_deg=0.1 if z else r.uniform(0.3, 1.3),
                              jitter_v_ref=0.2, **common)

        # physical walls behind the taped footprint: unknown venue, so each side
        # independently has a wall (set back 0..setback m) or is open. Open venue
        # (no walls anywhere) is a common draw. PINNED = fully open.
        wp = 0.0 if z else getattr(cfg, "venue_wall_prob", 0.0)
        sb = 0.0 if z else getattr(cfg, "venue_wall_setback_m", 0.0)
        wall_setback = {k: (r.uniform(0.0, sb) if r.random() < wp else None)
                        for k in ("xmin", "xmax", "ymin", "ymax")}

        # training ("random" mode) -> ALWAYS the hero layout, only per-episode cone
        # size varies. "hero"/"heldout" eval modes keep their own course source.
        fixed_layout = self._hero_sized_layout(r) if self.course_mode == "random" else None

        self.world = World(
            dyn=dyn, sen=sen, rng=random.Random(ep ^ 0x9E3779B9),
            course_mode=self.course_mode,
            fixed_layout=fixed_layout,
            spawn_pos_jitter_m=0.0 if z else 0.03,
            spawn_yaw_jitter_deg=0.0 if z else 3.0,
            cone_pos_jitter_m=0.0 if z else cfg.obstacle_pos_noise_m,
            n_clutter=0 if z else r.randint(6, 16),      # == lekiwi randomize_surroundings_clutter
            wall_setback=wall_setback,
            ep_len_s=EP_LEN_S,
        )
        self._hold_req = max(1, round(HOLD_S * dyn.ctrl_hz))
        self._act_buf = deque([np.zeros(ACT_DIM, np.float32)] * dyn.act_delay_steps,
                              maxlen=max(1, dyn.act_delay_steps))

    # -- observation ---------------------------------------------- #
    def _obs(self) -> np.ndarray:
        w = self.world
        b_deg, r_cm = w.beam_reading()          # one live sweep sample (has RNG side effects)
        r_m = r_cm / 100.0
        valid = 0.0 if r_m >= BEAM_MAX_M - 1e-3 else 1.0
        b_n = b_deg / 180.0
        r_n = min(r_m, BEAM_MAX_M) / BEAM_MAX_M
        o = np.array([
            b_n, r_n, valid,
            # pose + velocity are the ONBOARD ODOMETRY estimate (drifts from truth),
            # exactly what src/robot/policy_runner feeds the net -- not the true pose
            w.ox, w.oy, math.cos(w.oyaw), math.sin(w.oyaw),
            w.ov, 0.0, w.ow,                            # vx, vy(=0 unicycle), omega
            self._prev[0], self._prev[1],
            *[u for s in self._beam_hist for u in s],   # BEAM_HIST prior samples, oldest first
        ], np.float32)
        self._beam_hist.append((b_n, r_n, valid))
        return o

    # -- gym API ------------------------------------------------ #
    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng.seed(seed)
        self._configure()
        self.world.reset()
        self._n = 0
        self._prev[:] = 0.0
        self._prev_gd = self._init_gd = self.world.goal_dist()
        self._success_fired = False
        self._beam_hist = deque([(0.0, 0.0, 0.0)] * BEAM_HIST, maxlen=BEAM_HIST)
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        self._act_buf.append(a.copy())
        da = self._act_buf[0]                              # delayed command actually applied
        v_cmd = (da[0] * 0.5 + 0.5) * V_MAX
        w_cmd = da[1] * W_MAX
        self.world.step(v_cmd, w_cmd)
        self._n += 1

        # ---- reward ----
        gd = self.world.goal_dist()
        r = W_APPROACH * (self._prev_gd - gd)                       # potential-based approach shaping
        self._prev_gd = gd
        r -= W_SMOOTH * float(np.sum((a - self._prev) ** 2))        # action smoothness
        r -= W_TIME                                                 # idling is not free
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

        # one-shot terminal shaping on any non-success end: reward the fraction of the
        # start distance actually closed, so a near miss still points the gradient home
        if (terminated or truncated) and info["outcome"] != "cleared":
            r += W_CLOSE * max(0.0, min(1.0, 1.0 - gd / max(self._init_gd, 1e-6)))

        info["min_clearance_cm"] = self.world.min_clearance_m() * 100.0
        info["goal_dist_m"] = gd
        info["t_s"] = self.world.t
        return self._obs(), float(r), terminated, truncated, info


def make_env(sensor: str, pinned: bool = False, seed: int | None = None,
             course_mode: str = "random"):
    return AvoidEnv(sensor=sensor, pinned=pinned, seed=seed, course_mode=course_mode)
