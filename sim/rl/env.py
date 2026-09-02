"""
env.py  --  Gymnasium environment for the streaming obstacle-avoidance policy.

One step = one control-loop iteration (~50 Hz nominal; the true per-step dt is
the real elapsed time, jittered per DR, and odometry integrates that SAME dt --
policy_runner measures it with perf_counter, so there is no sim/real time-base
gap). The 84-number observation is built by the ONE shared function
src/robot/obs_spec.build_obs -- sensor + proprioception, no privileged goal/cone
state:

    [ bearing/180 , range/BEAM_MAX_M , valid ,        # current spinning-beam sample
      x , y , cos(yaw) , sin(yaw) ,                    # ONBOARD dead-reckoned pose
      vx , vy(=0) , omega ,                            # body velocity estimate
      prev_v , prev_omega ,                            # own last command
      (x_body, y_body, present) x 24 ]                 # rolling local obstacle cloud

Action is (v, omega). The goal is ALWAYS the fixed disc at the far +x end; the
policy never gets a goal vector -- it localises off the walls + odometry.

Reward = exactly three rules (see W_* below): potential-based approach shaping,
a one-shot bonus for holding the whole chassis in the goal disc (SUCCESS), and
episode-end on any contact (FAILURE). No time or collision penalty term. Time
out at 30 s.

Per episode a fresh domain-randomisation config (sim/domain_randomization.py) is
sampled onto the robot dynamics + sensor model; the course is always the hero
layout with only the (curriculum-widened) cone size varying and a fully random
spawn.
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

_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_ROOT / "sim"))
sys.path.insert(0, str(_ROOT / "src" / "robot"))              # shared obs_spec
import domain_randomization as dr                              # noqa: E402
from course_generator import (CourseGeneratorCfg, CourseLayout,   # noqa: E402
                              ConeSpec, validate_layout)
from world2d import (World, Dynamics, SensorModel, hero_layout,   # noqa: E402
                     V_MAX, W_MAX, BEAM_MAX_M, EP_LEN_S, HOLD_S, DT_NOM,
                     LIDAR_BEAM_HALFWIDTH_DEG, WHEEL_BASE_M,
                     LIDAR_STREAM_SWEEP_DPS)
# the observation vector is defined ONCE, in the on-robot code, and imported here
# so sim and hardware build it with literally the same function.
import obs_spec                                                # noqa: E402
from obs_spec import build_obs, new_cloud, OBS_DIM, CLOUD_PTS   # noqa: E402

assert obs_spec.BEAM_MAX_M == BEAM_MAX_M, "obs_spec vs world2d BEAM_MAX_M mismatch"

ACT_DIM = 2                       # [v in 0..1 after remap, omega in -1..1]
HARD_STEP_CAP = int(EP_LEN_S * 50 * 1.5)   # safety only; real end is world.t >= EP_LEN_S

# Reward -- three rules, nothing else (the policy never sees reward, sim or robot;
# this only steers training):
#   1. a small reward every step it gets CLOSER to the end zone
#      (potential-based: W_APPROACH * (prev_dist - dist) -- +ve toward, -ve away,
#       telescopes so circling nets ~0 and can't be farmed)
#   2. a BIG one-shot reward for holding the whole footprint in the goal zone
#      -> that episode is a SUCCESS, and restarts
#   3. touching anything -- a cone, clutter, or (via leaving the taped area) a wall
#      -> that episode is a FAILURE, and restarts. No explicit penalty: ending the
#      episode forfeits all the future approach reward and the +100, which is cost
#      enough, and lets a graze near the goal still count as "mostly made it".
W_APPROACH = 4.0
W_SUCCESS = 100.0
W_SMOOTH = 0.01        # tiny action-delta regulariser -- keeps the real motors from thrashing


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
        self._cloud: deque = deque(maxlen=CLOUD_PTS)          # odometry frame -- goes in the obs
        self._cloud_true: deque = deque(maxlen=CLOUD_PTS)     # true world frame -- viewers only
        self._prev = np.zeros(ACT_DIM, np.float32)
        self._prev_gd = 0.0
        self._hold_req = 25
        self._success_fired = False
        self._cur_progress = 1.0        # 1.0 == full course; train.py lowers it early (curriculum)

    # -- training-only difficulty ramp --------------------------------- #
    def set_curriculum(self, progress: float) -> None:
        """progress in [0,1], global training progress. The ONLY lever is cone size:
        near-nub early, widening to straddle the real 1.0x build by 1.0. Spawn stays
        fully randomised every episode (position anywhere in the footprint, heading
        any direction -- the task's pre-registered given, and what the real run-order
        sheet does) and the goal is never in the obs. eval never calls this."""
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
            # cone SIZE is the whole curriculum: near-nub early -> a WIDE spread by p=1
            # (0.55x-1.60x the real 10in hero cone -> 5.5-16 cm base). Spawn untouched.
            lo, hi = 0.30 + 0.25 * p, 0.55 + 1.05 * p   # p0:[.30,.55]  p1:[.55,1.60]

        for _ in range(16):
            scale = 1.0 if self.pinned else r.uniform(lo, hi)
            rad, hgt = base_r * scale, base_h * scale
            if self.pinned:
                sx, sy, sh = base.spawn_x, base.spawn_y, base.spawn_heading_rad
            else:
                # fully random spawn -- anywhere in the footprint, any heading. Same
                # every episode regardless of curriculum; matches the real run-order
                # sheet, and keeps train == deploy so the sim-to-real gap stays honest.
                sx = r.uniform(wm, base.length_m - wm)
                sy = r.uniform(wm, base.width_m - wm)
                sh = r.uniform(-math.pi, math.pi)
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
            motor_tau=0.12 if z else 0.10 + 0.05 * r.random(),   # [0.10,0.15]; odometry assumes 0.12
            heading_bias=np.deg2rad(cfg.heading_bias_deg_per_s),
            friction_slip=0.0 if z else max(0.0, (1.0 - cfg.floor_friction) * 0.35),
            ctrl_hz=50.0 if z else (r.uniform(40.0, 50.0) if son else r.uniform(47.0, 50.0)),
            ctrl_hz_jitter=0.0 if z else 0.10,
            act_delay_steps=max(1, round(cfg.control_latency_ms / 1000.0 * (44 if son else 49))),
            latency_spike_prob=0.0 if z else cfg.latency_tail_prob,
            gain_sag=0.0 if z else cfg.drift_battery,
            motor_deadband=0.0 if z else cfg.motor_deadband,
            turn_stiction=0.0 if z else cfg.turn_stiction_radps,
            turn_scrub=0.0 if z else cfg.turn_scrub_s_per_rad,
        )
        common = dict(
            bearing_bias_deg=0.0 if z else r.gauss(0, 1.2),          # mount tolerance
            range_bias_m=0.0 if z else r.gauss(0, 0.008),
            jitter_still_deg=0.1 if z else r.uniform(0.1, 0.5),
        )
        if son:
            sen = SensorModel(kind="sonar",
                              sweep_dps=cfg.sonar_spin_hz * 360.0,
                              max_range_m=4.0,               # HC-SR04 reliable ceiling (== sensors.py 395 cm reject)
                              fwd_offset_m=0.034 if z else cfg.sonar_fwd_offset_m,
                              arm_m=0.055 if z else cfg.sonar_arm_m,
                              sweep_wobble=0.0 if z else cfg.sonar_spin_wobble,
                              beam_half_deg=14.0 if z else cfg.sonar_half_angle_deg,
                              bearing_read_err_deg=0.0 if z else cfg.encoder_angle_err_deg,
                              range_scale=1.0 if z else cfg.sos_temp_scale,
                              range_noise_m=0.0 if z else 0.010,
                              range_quant_m=0.0 if z else 0.003,
                              dropout=0.0 if z else 0.02,
                              jitter_moving_deg=0.1 if z else r.uniform(0.8, 2.5),
                              ring_min_cm=0.0 if z else cfg.sonar_ring_min_cm,
                              phantom_prob=0.0 if z else cfg.sonar_multipath_prob,
                              jitter_v_ref=0.2, **common)
        else:
            sen = SensorModel(kind="lidar",
                              sweep_dps=LIDAR_STREAM_SWEEP_DPS,
                              max_range_m=12.0,              # LD19 rated range
                              fwd_offset_m=0.055 if z else cfg.lidar_fwd_offset_m,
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
                              jitter_moving_deg=0.1 if z else r.uniform(0.3, 1.3),
                              jitter_v_ref=0.2, **common)

        # The arena is a sealed 12x20 ft box built from coroplast: a wall on all
        # FOUR sides, right at the taped boundary (a few mm of build slop, no gap,
        # never an opening). The beam terminates at the wall the policy localises
        # against.
        sb = getattr(cfg, "venue_wall_setback_m", 0.03)
        wall_setback = {k: (0.0 if z else r.uniform(0.0, sb))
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
            n_clutter=0,                                  # sealed coroplast arena: only cones inside
            wall_setback=wall_setback,
            ep_len_s=EP_LEN_S,
        )
        # hold counter is in loop iterations; both sim and policy_runner tick their
        # loop at the SAME nominal rate, so this is a fixed count, not ctrl_hz-scaled
        self._hold_req = max(1, round(HOLD_S / DT_NOM))
        self._act_buf = deque([np.zeros(ACT_DIM, np.float32)] * dyn.act_delay_steps,
                              maxlen=max(1, dyn.act_delay_steps))

    # -- observation ---------------------------------------------- #
    def _obs(self) -> np.ndarray:
        w = self.world
        b_deg, r_cm = w.beam_reading()          # one live sweep sample (has RNG side effects)
        # SAME builder the robot runs -- src/robot/obs_spec.build_obs. Pose/vel are
        # the ONBOARD dead-reckoned estimate (w.ox/oy/oyaw), never the true pose. And
        # the scan-origin offsets are the NOMINAL obs_spec constants, not this
        # episode's true (DR'd) mounting -- the robot only knows the nominal number,
        # so the sim must project the cloud with the same small offset error.
        if w.sen.kind == "sonar":
            fwd_off, arm = obs_spec.SONAR_FWD_M, obs_spec.SONAR_ARM_M
        else:
            fwd_off, arm = obs_spec.LIDAR_FWD_M, 0.0
        obs = build_obs(b_deg, r_cm, w.ox, w.oy, w.oyaw, w.ov, w.ow, self._prev,
                        self._cloud, fwd_off, arm)
        # parallel TRUE-world-frame cloud, for the viewers only (never in the obs):
        # the hit re-derived from the true scan origin + true heading, appended on
        # exactly the condition build_obs uses so the two deques stay index-aligned.
        r_cm_c = min(r_cm, BEAM_MAX_M * 100.0)
        if r_cm_c < BEAM_MAX_M * 100.0 - 0.1:
            r_m = r_cm_c / 100.0
            wa = w.yaw + math.radians(b_deg)
            sox, soy = w._scan_origin(b_deg)
            self._cloud_true.append((sox + r_m * math.cos(wa), soy + r_m * math.sin(wa)))
        return np.asarray(obs, dtype=np.float32)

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
        self._cloud = deque(maxlen=CLOUD_PTS)      # rolling obstacle cloud, odometry frame (obs)
        self._cloud_true = deque(maxlen=CLOUD_PTS)  # same hits, true world frame (viewers)
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        self._act_buf.append(a.copy())
        da = self._act_buf[0]                              # delayed command actually applied
        v_cmd = (da[0] * 0.5 + 0.5) * V_MAX
        w_cmd = da[1] * W_MAX
        self.world.step(v_cmd, w_cmd)
        self._n += 1

        # ---- reward: (1) closer to the end zone, (2) BIG on holding the goal ----
        gd = self.world.goal_dist()
        r = W_APPROACH * (self._prev_gd - gd)                       # + toward the goal, - away
        self._prev_gd = gd
        r -= W_SMOOTH * float(np.sum((a - self._prev) ** 2))        # anti-thrash regulariser
        if not self._success_fired and self.world.hold_steps >= self._hold_req:
            r += W_SUCCESS                                          # (2) BIG -- footprint held in the zone
            self._success_fired = True
        self._prev[:] = a

        # ---- outcomes: hit anything = FAILURE, held goal = SUCCESS, 30 s = timeout;
        #      all of them restart the episode ----
        terminated = truncated = False
        info = {}
        if self.world.collided():                                  # (3) cone or clutter contact
            terminated = True
            info["outcome"] = "collision"
        elif self.world.out_of_bounds():                           # (3) left the taped area / into a wall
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
