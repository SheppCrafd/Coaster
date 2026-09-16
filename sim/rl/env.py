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

Reward (see W_* below): potential-based approach shaping (always kept -- it
telescopes to net progress toward the goal, a closed loop nets ~0), a one-shot
+100 for holding the whole chassis in the goal disc (SUCCESS), a one-shot -10 on
any contact (cone or wall), a small per-step time cost so a 30 s timeout (~ -15)
is worse than a clean crash, and a small ratcheted bonus for racking up
consecutive in-goal-disc steps toward the hold. Actually reaching the goal
dominates every other outcome by ~100.

Per episode a fresh domain-randomisation config (sim/domain_randomization.py) is
sampled onto the robot dynamics + sensor model; the course is always the hero
layout. The curriculum widens two things together with training progress: the
cone size, and the spawn band -- a goal-centred patch that grows linearly to the
whole footprint by progress 1.0. At 1.0 (i.e. eval / deploy, which never touch
the curriculum) spawn is fully random, exactly as before.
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
from obs_spec import build_obs, new_map, new_scan, OBS_DIM     # noqa: E402
from localize import SpinLocalizer, SPIN_SECONDS               # noqa: E402  (shared sim+robot)

assert obs_spec.BEAM_MAX_M == BEAM_MAX_M, "obs_spec vs world2d BEAM_MAX_M mismatch"
_hl = hero_layout()
assert (abs(obs_spec.GOAL_XY[0] - _hl.goal_x) < 1e-3
        and abs(obs_spec.GOAL_XY[1] - _hl.goal_y) < 1e-3
        and abs(obs_spec.COURSE_LEN_X - _hl.length_m) < 1e-3
        and abs(obs_spec.COURSE_WID_Y - _hl.width_m) < 1e-3), \
    "obs_spec goal/course constants vs hero_layout mismatch"
assert len(obs_spec.CONES_XY) == len(_hl.cones) and all(
    abs(obs_spec.CONES_XY[i][0] - _hl.cones[i].x) < 2e-3
    and abs(obs_spec.CONES_XY[i][1] - _hl.cones[i].y) < 2e-3
    for i in range(len(_hl.cones))), "obs_spec.CONES_XY vs hero_layout cones mismatch"

ACT_DIM = 2                       # [v in 0..1 after remap, omega in -1..1]
HARD_STEP_CAP = int(EP_LEN_S * 50 * 1.5)   # safety only; real end is world.t >= EP_LEN_S

# Reward (the policy never sees it, sim or robot -- this only steers training).
#   1. approach shaping, potential-based (gamma=1 form):
#        W_APPROACH * (prev_gd - gd)      -- +ve toward the goal
#      ALWAYS kept. Over an episode it telescopes EXACTLY to W_APPROACH*(gd0-gd_T)
#      = net progress toward the goal: bounded by W_APPROACH*gd0, a closed loop
#      nets 0 (can't be farmed by circling), and it's dominated by an actual
#      success by ~W_SUCCESS. NO refund on any ending -- an earlier refund-on-
#      collision made GAE propagate the terminal -shape_sum spike back onto the
#      approach steps, teaching the policy that approaching the goal is a trap;
#      it collapsed to stalling. Don't reintroduce it.
#   2. W_SUCCESS: one-shot, the step the whole footprint has been held in the
#      goal disc -> SUCCESS, episode restarts.
#   3. W_COLLIDE: one-shot -10 the step the chassis rectangle touches anything
#      solid -- a cone or a perimeter wall -> FAILURE, episode restarts.
#   4. W_TIME: a small per-step cost so a full 30 s timeout (~ -30 with W_TIME
#      below) is WORSE than a clean crash -- otherwise, once the task is hard, the
#      policy learns to just stall for 30 s. With it, going for the goal is the
#      only positive-return strategy.
#   5. W_INGOAL: a RATCHET bonus toward the hold requirement -- W_INGOAL for every
#      step the consecutive-in-goal count (world.hold_steps) reaches a NEW episode
#      max. The policies were learning near-perfect obstacle avoidance but then
#      refusing to COMMIT to entering + holding the goal (90%+ timeout); this gives
#      dense signal along the "rack up hold_steps" axis to the sparse +W_SUCCESS.
#      Because only new-max steps pay, it caps at hold_req*W_INGOAL per episode
#      (<< W_SUCCESS) and oscillating in/out of the disc can't farm it.
#   6. W_ENTER: one-shot bonus the first step the footprint is inside the goal
#      disc this episode. As the spawn band widens the policy kept LOSING the
#      "go to the goal" behaviour (peak SR ~13% early -> ~0 / 95%+ timeout by the
#      time spawns spread). This is a bounded breadcrumb -- "touching the goal is
#      worth something even if you don't hold it" -- one-shot, so it can't be
#      farmed and is still dwarfed by W_SUCCESS.
#   7. W_SMOOTH: tiny action-delta regulariser (never positive); skipped on
#      step 1 (no previous command to be smooth against).
W_APPROACH = 6.0      # Ch14: going toward the goal must outweigh non-committal wandering (still telescopes -> non-farmable)
                       # (R18e note: tried doubling to 12.0 -- FAILS the crash-at-goal / timeout non-farmability
                       # checks in check_reward.py; the safe ceiling given W_COLLIDE=10, W_SUCCESS=100 is only
                       # ~6.4, i.e. already maxed out at 6.0. Reverted -- see R18e for the actual lever tried.
W_SUCCESS = 100.0
W_COLLIDE = 14.0       # (Change 31: 10->25, Change 32: 25->14) one-shot cone/wall contact cost.
                       #   25 (R28) over-suppressed: col 24% but the policy BALKED -- to 55%+,
                       #   success declining. 14 = a crash hurts but isn't terrifying; paired
                       #   with Ch32's freed final approach + closing pull. Still < W_SUCCESS.
                       #   (check_reward test (b)/(c) use the imported constant -> auto-tracks.)
W_TIME = 0.002         # tiny per-step time cost (discourage aimless donuts)
W_FAR = 0.03           # (Change 29) DENSE, NON-TELESCOPING distance-to-goal bleed: r -= W_FAR*min(1, gd/FAR_D0)
                       #   every step the footprint is NOT in the goal disc, regardless of motion. The
                       #   approach shaping above is potential-based -- it telescopes to 0 on a freeze -- so
                       #   standing still cost only W_TIME+W_IDLE (~-87/episode), which R21-R24 all learned
                       #   to accept (R24 ep_ret ~-87, 100% timeout, 0% collision -- a total freeze). This
                       #   term makes freezing across the room strictly dominated by ANY progress toward the
                       #   goal. Non-farmable: circling at constant distance still bleeds; rush-to-collide
                       #   (~ +shaping -W_COLLIDE) still nets far below rush-to-goal (~ +shaping +W_SUCCESS).
                       #   Episode-max bleed = W_FAR * HARD_STEP_CAP (~-67), same order as W_IDLE, well below
                       #   W_SUCCESS. See check_reward.py for the updated non-farm bounds.
FAR_D0 = 6.0           # metres; gd normaliser (~room diagonal). gd/FAR_D0 clamps to 1.0.
W_IDLE = 0.10          # (Change 29: 0.06 -> 0.10) per-step penalty while NEARLY STOPPED and not in the goal disc. Every
                       #   prior run collapsed into a "freeze for 30 s" basin: timeout at ~-15
                       #   beat moving-and-maybe-crashing, and once frozen the beam sweep stops
                       #   giving the motion parallax the localisation needs -> loc regresses ->
                       #   never recovers. This makes freezing the WORST outcome (~-45 for a full
                       #   timeout), forcing the motion that both exploration and localisation need.
W_INGOAL = 0.40        # ratchet bonus per new-max consecutive-hold step (caps at hold_req*this)
W_ENTER = 12.0         # one-shot the first step the footprint is in the goal disc this episode
W_HOLD = 0.15          # per-step while the WHOLE footprint is in the goal disc: W_HOLD*(1 - d_centre/goal_r).
                       #   Dense "centre up and stay" signal; caps at hold_req*W_HOLD (~3.75) << W_SUCCESS,
                       #   needs the true footprint in -> non-farmable. Makes "plopped in the goal -> park"
                       #   net-positive from step 1.
W_SMOOTH = 0.01        # tiny action-delta regulariser -- keeps the real motors from thrashing

# (Change 30) reference-nav dense terms (reiniscimurs velodyne_env, IPAPRec). The
# reward only ever PENALISED; nothing paid the policy to make DECISIVE progress
# toward the goal or to EASE OFF a cone before hitting it. R26 (localiser + W_FAR)
# showed the policy now knows the goal direction and beelines straight through the
# cone field -> col ~55% and climbing. These add the two missing gradients.
_REF_TERMS = True   # (Change 30) master switch for the 3 dense terms below. check_reward.py
                    #   sets this False so its exact-value assertions stay clean; a dedicated
                    #   test_ref_terms covers the terms themselves.
K_FWD  = 0.05   # + per step: K_FWD * (v/V_MAX, clamped >=0) * max(0, cos(bearing-to-goal - yaw)).
                #   Rewards driving TOWARD the goal (gate kills orbiting/backing away -> non-farmable).
                #   Full traverse ~+8; K_FWD*HARD_STEP_CAP ~ +75 < W_SUCCESS=100.
K_SPIN = 0.02   # - per step: K_SPIN * |w|/W_MAX -- discourage pirouetting in place.
K_PROX = 0.09   # (Ch31: .05->.18, Ch32: .18->.09) - per step while 0 < nearest-cone clearance
PROX_D = 0.55   # (Ch31: .45->.75, Ch32: .75->.55) < PROX_D AND gd > NEAR_D: K_PROX*(1-clr/PROX_D).
                #   Ch32 GATES it off in the final approach (gd <= NEAR_D) -- the goal disc is
                #   ringed by 5 cones (x 4.55-5.33; goal x 5.84), and a prox penalty there made
                #   R28 BALK. The policy MUST be free to thread the goal ring. Non-farmable
                #   (true footprint, bounded/step); a normal mid-course traverse still pays it.
K_NEAR = 0.06   # (Ch32) + per step while not-in-goal and gd < NEAR_D: K_NEAR*(NEAR_D-gd)/NEAR_D.
NEAR_D = 1.5    #   W_FAR's mirror image -- a NON-telescoping pull through the final stretch, to
                #   beat the goal-ring balk. Bounded K_NEAR/step; needs true gd; a closed loop in
                #   the near zone still eats W_TIME and forgoes W_SUCCESS -> not a farm. A real
                #   approach collects it for ~15-40 steps (~ +0.5..+1.5) then W_SUCCESS.

# spawn-position curriculum: a goal-centred band that widens LINEARLY with
# progress p to the full footprint at p=1 (p>=1 reproduces the old fully-random
# spawn exactly). Spawn HEADING stays fully random at every p.
BAND0_X = 1.0             # p=0: spawn-X lower edge starts this far (m) short of goal_x
BAND0_Y = 0.9             # p=0: spawn-Y half-band (m) either side of the goal centre-line
BAND_RETRY_SHRINK = 0.9   # after a few failed validate_layout tries, ease the band toward full


def _spawn_band(p, wm, L, Wd, gx, gy):
    """(x_lo, x_hi, y_lo, y_hi) spawn bounds for curriculum progress p in [0,1].
    p >= 1 -> the full footprint [wm, L-wm] x [wm, Wd-wm], EXACTLY (that is the
    eval / deploy sampler, byte for byte). Below 1: a goal-centred band that grows
    linearly -- x from [gx-BAND0_X, L-wm] out to [wm, L-wm]; y from +-BAND0_Y
    about gy out to the full width."""
    if p >= 1.0:
        return wm, L - wm, wm, Wd - wm
    x_lo = wm + (gx - BAND0_X - wm) * (1.0 - p)
    y_half = BAND0_Y + (Wd * 0.5 - wm - BAND0_Y) * p
    return x_lo, L - wm, max(wm, gy - y_half), min(Wd - wm, gy + y_half)


class AvoidEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, sensor: str = "lidar", pinned: bool = False,
                 seed: int | None = None, course_mode: str = "random",
                 gamma: float = 0.997, localize_on_reset: bool = False):
        super().__init__()
        assert sensor in ("lidar", "sonar")
        assert course_mode in ("random", "heldout", "hero")
        self.sensor = sensor
        self.pinned = pinned
        self.course_mode = course_mode
        # Default False: sim/rl/eval.py does its own startup localisation +
        # disambiguating test-move externally (localize.SpinLocalizer.solve()
        # now always returns TWO rival wall-only hypotheses -- resolving which
        # one is true needs an actual test move the env can't perform inside
        # reset()). `_startup_localize` below is kept only as a coarse,
        # ambiguity-UNRESOLVED convenience for callers that just want odom
        # seeded near the right spot (e.g. quick manual smoke tests).
        self.localize_on_reset = bool(localize_on_reset)
        self._loc_conf = 0.0
        self.rng = random.Random(seed)
        self.observation_space = spaces.Box(-10.0, 10.0, (OBS_DIM,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (ACT_DIM,), np.float32)
        self.world: World | None = None
        self._n = 0
        self._act_buf: deque = deque()
        self._scan = new_scan()         # rolling range scan (odom-world frame) -> obs
        self._omap_true = new_map()     # measured points, true world frame (viewers only)
        # (Change 25) PRIVILEGED, TRAINING-ONLY per-bin ground truth: was the most
        # recent hit in this bin a cone (1.0) or not (0.0, default -- wall/clutter/
        # no-hit). Never in the obs -- only a loss target for net.py's wall/cone
        # classifier, which itself only ever reads the scan (RTSG stays zero; see
        # docs/iteration-history.md, Change 25).
        self._cone_gt = [0.0] * obs_spec.N_BINS
        self._prev = np.zeros(ACT_DIM, np.float32)
        self._prev_gd = 0.0
        self._shape_sum = 0.0          # approach shaping banked this episode (unused since tweak #5)
        self._hold_max = 0            # highest world.hold_steps seen this episode (W_INGOAL ratchet)
        self._entered = False        # has the footprint been in the goal disc yet this episode (W_ENTER)
        self.gamma = float(gamma)      # trainer discount, passed through; reserved (shaping is gamma=1)
        self._hold_req = 25
        self._cur_progress = 1.0        # 1.0 == full course; train.py lowers it early (curriculum)

    # -- training-only difficulty ramp --------------------------------- #
    def set_curriculum(self, progress: float) -> None:
        """progress in [0,1], global training progress. Drives TWO ramps together:
        (1) cone size -- near-nub early, widening to straddle the real 1.0x build by
        1.0; (2) spawn position -- a goal-centred band that grows linearly to the
        whole footprint by 1.0 (see _spawn_band). Spawn HEADING is fully random at
        every progress. At progress 1.0 the spawn band IS the full footprint, i.e.
        identical to the historical fully-random spawn -- eval / deploy never call
        this, so they always get that. The goal is never in the obs."""
        self._cur_progress = float(np.clip(progress, 0.0, 1.0))

    def _hero_sized_layout(self, r: random.Random) -> CourseLayout:
        """The course is ALWAYS the hero layout -- same 14 cone positions, same
        footprint, same goal. Per-episode variation: one cone SIZE (uniform across
        all 14) and the spawn pose. The curriculum widens the cone-size range AND
        the spawn band (goal-centred -> whole footprint by progress 1.0; heading
        always fully random). At progress 1.0 the spawn draw is byte-identical to
        the old fully-random one. Re-validated for reachability; on repeated
        rejection the spawn band widens toward full, then the canonical hero."""
        base = hero_layout()
        base_r = base.cones[0].radius
        base_h = base.cones[0].height
        cfg = CourseGeneratorCfg()
        wm = cfg.robot_radius_m + cfg.robot_clearance_margin_m
        p = self._cur_progress
        if self.pinned:
            lo = hi = 1.0
        else:
            # cone SIZE ramp (unchanged): near-nub early -> a WIDE spread by p=1
            # (0.55x-1.60x the real 10in hero cone -> 5.5-16 cm base).
            lo, hi = 0.30 + 0.25 * p, 0.55 + 1.05 * p   # p0:[.30,.55]  p1:[.55,1.60]
            x_lo, x_hi, y_lo, y_hi = _spawn_band(
                p, wm, base.length_m, base.width_m, base.goal_x, base.goal_y)

        for i in range(16):
            scale = 1.0 if self.pinned else r.uniform(lo, hi)
            rad, hgt = base_r * scale, base_h * scale
            if self.pinned:
                sx, sy, sh = base.spawn_x, base.spawn_y, base.spawn_heading_rad
            else:
                # spawn: curriculum band for POSITION only; heading is FULLY RANDOM
                # at every p. A heading curriculum (heading ~ goal_bearing early) was
                # tried and REVERTED -- it made true heading correlate with position,
                # so the net learned to predict heading from the weak position signal
                # instead of from geometry, a cheat that collapsed at cur 1.0. Blind
                # heading recovery has to be trained honestly from step 0.
                sx = r.uniform(x_lo, x_hi)
                sy = r.uniform(y_lo, y_hi)
                sh = r.uniform(-math.pi, math.pi)
            cand = CourseLayout(
                seed=base.seed, width_m=base.width_m, length_m=base.length_m,
                cones=[ConeSpec(c.x, c.y, rad, hgt, "cone") for c in base.cones],
                goal_x=base.goal_x, goal_y=base.goal_y, goal_radius_m=base.goal_radius_m,
                spawn_x=sx, spawn_y=sy, spawn_heading_rad=sh)
            ok, why = validate_layout(cand, cfg)
            if ok or why == "spawn overlaps goal area":   # ALSO accept "plopped in / at the goal":
                return cand                               #   the real deploy can start there, so the
                                                          #   policy must learn to recognise it and just
                                                          #   hold, not drive out and back. Still rejects
                                                          #   spawns on a cone / unreachable.
            hi = max(lo, hi * 0.9)                    # cones too fat to leave a path -> shrink, retry
            if not self.pinned and i >= 3:            # tight band gets the first 4 tries; then ease toward
                x_lo = wm + (x_lo - wm) * BAND_RETRY_SHRINK   #   full so a hard seed still places (no-op once full)
                y_lo = wm + (y_lo - wm) * BAND_RETRY_SHRINK
                y_hi = (base.width_m - wm) - ((base.width_m - wm) - y_hi) * BAND_RETRY_SHRINK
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
            # (Change 35) IMU gyro error -- MPU-6050 class after a power-on bias
            # cal: ~1% scale, ~0.02 rad/s residual bias, ~0.01 rad/s white noise.
            # MPU-6050 after a 1 s power-on still-calibration (odometry.calibrate):
            # CONSERVATIVE -- ~0.4% scale, ~0.1 deg/s residual+thermal bias (~2 deg
            # of heading over an 18 s run), ~0.3 deg/s per-sample noise (integrates
            # down). Measure yours with tools/imu_bias_check and tighten if better.
            # (Change 41) BOM-part values, datasheet + still-cal -- NOT yet measured on
            # real hardware (parts not in hand). MPU-6050 after odometry.calibrate()'s
            # 1 s still bias-null: in-run bias stability ~0.001 rad/s (~3.4 deg/min),
            # rate-noise ~0.0035 rad/s (integrates down). BUILD.md: run tools/imu_bias_check
            # + a wheel-radius calibration once parts arrive and set these to the measured
            # numbers. SAME for both sensors (odom is sensor-agnostic).
            gyro_scale=1.0 if z else r.uniform(0.996, 1.004),
            gyro_bias=0.0 if z else r.gauss(0.0, 0.0010),
            gyro_noise=0.0 if z else 0.0035,
            # quadrature Hall encoders, 1440 CPR: scale error is wheel-radius tolerance
            # (~+-0.8% caliper-set) -> ~0.04 m along-track over a 5 m traverse; edge jitter.
            enc_scale=1.0 if z else r.uniform(0.992, 1.008),
            enc_noise=0.0 if z else 0.003,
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
                              fwd_offset_m=0.051 if z else cfg.sonar_fwd_offset_m,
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
                              # self-occlusion: the AS5600 encoder post -- STRUCTURAL,
                              # stays on in pinned mode. RTSG: src/robot/sensors.py
                              # nulls the identical arc; hardware/verify_fit.py asserts
                              # the half-angle == the CAD shadow.
                              blind_half_deg=cfg.sonar_blind_half_deg,
                              blind_center_deg=dr.SONAR_BLIND_CENTER_DEG,
                              jitter_v_ref=0.2, **common)
        else:
            sen = SensorModel(kind="lidar",
                              sweep_dps=LIDAR_STREAM_SWEEP_DPS,
                              max_range_m=12.0,              # LD19 rated range
                              fwd_offset_m=0.088 if z else cfg.lidar_fwd_offset_m,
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
                              blind_half_deg=cfg.lidar_blind_half_deg,   # LD19 ribbon-exit sector (small)
                              blind_center_deg=dr.LIDAR_BLIND_CENTER_DEG,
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
        self._last_beam = (b_deg, r_cm)         # (Change 40) the SAME sample build_obs consumes --
                                                #   handed to the shared navigator's beam-reactive
                                                #   layer; no extra beam_reading() call, no RNG hit.
        # SAME builder the robot runs -- src/robot/obs_spec.build_obs. Pose/vel are
        # the ONBOARD dead-reckoned estimate (w.ox/oy/oyaw), never the true pose;
        # odom is seeded (0,0,0) at power-on. build_obs bins this step's sample into
        # self._scan by its odom-world bearing (identical code on the robot).
        obs = build_obs(b_deg, r_cm, w.ox, w.oy, w.oyaw, w.ov, w.ow, self._prev,
                        self._scan)
        # parallel TRUE-world-frame map, for the viewers only (never in the obs):
        # the hit re-derived from the true scan origin + true heading, recorded on
        # exactly the condition build_obs uses so the two maps stay in step.
        r_cm_c = min(r_cm, BEAM_MAX_M * 100.0)
        if r_cm_c < BEAM_MAX_M * 100.0 - 0.1:
            r_m = r_cm_c / 100.0
            wa = w.yaw + math.radians(b_deg)
            sox, soy = w._scan_origin(b_deg)
            self._omap_true.add(sox + r_m * math.cos(wa), soy + r_m * math.sin(wa))
            # (Change 25) privileged ground truth for THIS bin -- same odom-world
            # binning obs_spec.build_obs just used (odom yaw, not true yaw, so the
            # index lines up with the bin build_obs actually wrote into).
            wb = obs_spec._wrap(w.oyaw + math.radians(b_deg))
            idx = int((wb + math.pi) / obs_spec._BIN_W)
            if idx >= obs_spec.N_BINS:
                idx = obs_spec.N_BINS - 1
            self._cone_gt[idx] = 1.0 if w._last_hit_name == "cone" else 0.0
        return np.asarray(obs, dtype=np.float32)

    _N_SPIN = None

    def _startup_localize(self) -> None:
        """The robot holds STILL ~SPIN_SECONDS while the sensor sweeps; the SAME
        shared SpinLocalizer (src/robot/localize.py) policy_runner runs at
        power-on Monte-Carlo scan-matches the sparse (bearing,range) stream
        against the known room + 14-cone map and seeds odom with the resolved
        room pose. RTSG zero. Runs AFTER world.reset() drew the spawn and consumes
        no spawn RNG -> regcap byte-identical."""
        w = self.world
        if AvoidEnv._N_SPIN is None:
            AvoidEnv._N_SPIN = int(round(SPIN_SECONDS / DT_NOM))
        bh = w.sen.beam_half_deg if self.sensor == "sonar" else 0.5
        loc = SpinLocalizer(beam_half_deg=bh)
        # (Change 35) the robot NULLS the gyro bias during this dead-still phase
        # (odometry.Odometry.calibrate) and the encoders read ~0, so its odom pose
        # does not move while it sweeps. Mirror that: hold odom fixed across the
        # spin (w.step still advances the true pose / sensor sweep / RNG).
        _o0 = (w.ox, w.oy, w.oyaw)
        for _ in range(AvoidEnv._N_SPIN):
            w.step(0.0, 0.0)                          # stationary sweep
            b_deg, r_cm = w.beam_reading()
            loc.feed(b_deg, r_cm, _o0[2], _o0[0], _o0[1])
        w.ox, w.oy, w.oyaw = _o0
        est = loc.solve()          # -> (hypA, hypB, conf) or None -- see class docstring
        if est is not None:
            hyp_a, _hyp_b, conf = est
            w.ox, w.oy, w.oyaw, _inl = hyp_a   # UNRESOLVED pick -- see __init__ note
            self._loc_conf = conf
        else:
            self._loc_conf = 0.0
        # restore an episode-fresh transient start (true pose untouched -- v=0 the
        # whole spin; bearing_deg keeps its swept value, a real sensor doesn't
        # rewind its sweep between the spin and step 1).
        w.t = 0.0
        w.v = w.w = w.ov = w.ow = 0.0
        w.hold_steps = 0

    # -- gym API ------------------------------------------------ #
    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng.seed(seed)
        self._configure()
        self.world.reset()
        if self.localize_on_reset:
            self._startup_localize()                  # spin + scan-match -> seeds w.ox/oy/oyaw
        # (Change 37) privileged, training-only: did the startup localiser resolve
        # the ~180 sign, or is this a flipped seed? Flipped-seed episodes have a
        # contradictory obs vs any expert / goal-directed target, so ppo.py masks
        # them from the POLICY loss (value + aux still learn from them). ~15% of
        # random plops. eval / deploy never read this.
        w = self.world
        _herr = abs(math.atan2(math.sin(w.oyaw - w.yaw), math.cos(w.oyaw - w.yaw)))
        self._seed_ok = 1.0 if _herr < math.radians(35.0) else 0.0
        self._n = 0
        self._prev[:] = 0.0
        self._prev_gd = self.world.goal_dist()
        self._shape_sum = 0.0
        self._hold_max = 0
        self._entered = False
        self._scan = new_scan()         # fresh rolling range scan (odom-world frame -> obs)
        self._omap_true = new_map()     # fresh episode map (true frame -> viewers)
        self._cone_gt = [0.0] * obs_spec.N_BINS   # (Change 25) fresh privileged wall/cone ground truth
        _ret = self._obs()
        # policy_runner's `scan` is EMPTY until its first control-loop step -- the
        # startup spin never calls build_obs. self._obs() above stamped one sample
        # for the returned reset obs; clear it so step 0 stamps into a fresh scan,
        # exactly as on the robot (RTSG: check_obs_parity).
        self._scan = new_scan()
        return _ret, {}

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        self._act_buf.append(a.copy())
        da = self._act_buf[0]                              # delayed command actually applied
        v_cmd = (da[0] * 0.5 + 0.5) * V_MAX
        w_cmd = da[1] * W_MAX
        self.world.step(v_cmd, w_cmd)
        self._n += 1

        # ---- reward: discounted approach shaping (refunded on any non-success end),
        #      +W_SUCCESS on a held goal, -W_COLLIDE on a cone/wall contact ----
        gd = self.world.goal_dist()
        # potential-based, gamma=1 form: telescopes EXACTLY to W_APPROACH*(gd0 - gd_T)
        # over an episode, so a kept-on-timeout total is pure net progress toward the
        # goal (no episode-length drift) and a closed loop nets exactly 0.
        shape = W_APPROACH * (self._prev_gd - gd)                   # + toward the goal
        r = shape
        self._shape_sum += shape
        self._prev_gd = gd
        hs = self.world.hold_steps                                 # consecutive steps footprint in goal disc
        if hs > self._hold_max:                                    # ratchet: pay only for NEW hold progress
            r += W_INGOAL * (hs - self._hold_max)                  #   (caps at hold_req*W_INGOAL; no in/out farm)
            self._hold_max = hs
        if hs > 0 and not self._entered:                           # one-shot breadcrumb: first time in the disc
            r += W_ENTER
            self._entered = True
        if self.world.in_goal():                                   # whole footprint in the disc -> centre up + STAY
            r += W_HOLD * (1.0 - min(1.0, gd / self.world.goal_r)) #   dense, capped hold_req*W_HOLD << W_SUCCESS,
                                                                  #   needs the TRUE footprint in -> non-farmable.
                                                                  #   "plopped in the goal" is net-positive from step 1.
        r -= W_TIME                                                # tiny time cost
        if not self.world.in_goal():                              # (Ch29) DENSE far-from-goal bleed: does NOT
            r -= W_FAR * min(1.0, gd / FAR_D0)                     #   telescope, so a freeze far from the goal is
                                                                  #   no longer "safe" -- strictly dominated by progress
        if hs == 0 and abs(self.world.v) < 0.35 * V_MAX:           # slow/stopped, not in the goal ->
            r -= W_IDLE                                            #   decisive motion (scan parallax needs it)
        # (Change 30/32) dense nav shaping terms -- privileged (policy never sees
        # this, it only steers training, like every W_*). Reward DECISIVE motion
        # toward the goal, a NON-telescoping closing pull through the final
        # stretch, no pirouetting, ease off cones EXCEPT in the final approach.
        # _REF_TERMS is the master switch (check_reward turns it off for its
        # exact-value asserts; test_ref_terms covers these terms directly).
        if _REF_TERMS:
            if not self.world.in_goal() and gd < NEAR_D:           # (Ch32) NON-telescoping closing
                r += K_NEAR * (NEAR_D - gd) / NEAR_D               #   pull -- beats the goal-ring balk
            _gb = math.atan2(self.world.goal_y - self.world.y,
                             self.world.goal_x - self.world.x)      # TRUE bearing to goal
            _toward = math.cos(obs_spec._wrap(_gb - self.world.yaw))
            if _toward > 0.0 and self.world.v > 0.0:
                r += K_FWD * (self.world.v / V_MAX) * _toward
            r -= K_SPIN * abs(self.world.w) / W_MAX
            _clr = self.world.min_clearance_m()
            if 0.0 < _clr < PROX_D and gd > NEAR_D:                # (Ch32) NO prox penalty in the
                r -= K_PROX * (1.0 - _clr / PROX_D)                #   final approach -- thread the ring
        if self._n > 1:                                            # step 1 has no prior command
            r -= W_SMOOTH * float(np.sum((a - self._prev) ** 2))   # anti-thrash regulariser (<= 0)
        self._prev[:] = a

        # ---- outcomes: hit anything = FAILURE, held goal = SUCCESS, 30 s = timeout;
        #      all of them restart the episode ----
        terminated = truncated = False
        info = {}
        if self.world.collided():                                  # cone or clutter contact
            terminated = True
            info["outcome"] = "collision"
        elif self.world.out_of_bounds():                           # chassis rect touched a perimeter wall
            terminated = True
            info["outcome"] = "out_of_bounds"
        elif self.world.succeeded(self._hold_req):
            terminated = True
            info["outcome"] = "cleared"
        elif self.world.t >= EP_LEN_S or self._n >= HARD_STEP_CAP:
            truncated = True
            info["outcome"] = "timeout"

        # The approach shaping is ALWAYS kept (no refund on any ending). It
        # telescopes to net progress toward the goal; a closed loop nets ~0, so it
        # can't be farmed by circling. "Dive at the goal then crash" nets
        # ~net_progress - W_COLLIDE - time, still far below a real success (+~116)
        # and below just timing out there, so there's no incentive to crash. An
        # earlier refund-on-collision version taught the policy that APPROACHING is
        # a trap (GAE propagated the -shape_sum spike back onto the approach) and
        # it collapsed to stalling -- do not reintroduce it.
        oc = info.get("outcome")
        if oc in ("collision", "out_of_bounds"):
            r -= W_COLLIDE                  # one-shot contact cost (shaping kept)
        elif oc == "cleared":
            r += W_SUCCESS                  # shaping kept + the big bonus

        info["min_clearance_cm"] = self.world.min_clearance_m() * 100.0
        info["goal_dist_m"] = gd
        info["t_s"] = self.world.t
        info["seed_ok"] = self._seed_ok          # (Change 37) 1 = localiser sign OK, 0 = flipped
        # PRIVILEGED, TRAINING-ONLY: the ROOM<->ODOM transform the policy must
        # recover -- translation + heading mod-PI (Change 21) + a SIGN bit
        # (Change 22 / R18f: which of the 2 mod-PI axis-ends is actually
        # forward -- fwd = cos(dyaw) >= 0). Fed to a small aux head (net.py /
        # ppo.py) that bootstraps the GRU's localisation. Never in the obs,
        # never in ActorOnnx / export -> real-to-sim gap = ZERO.
        w = self.world
        dyaw = w.yaw - w.oyaw
        dyaw2 = 2.0 * dyaw                       # cos/sin are periodic -- no wrap needed before doubling
        fwd = 1.0 if math.cos(dyaw) >= 0.0 else 0.0
        info["true_pose"] = ((w.x - w.ox) / obs_spec.COURSE_LEN_X,
                             (w.y - w.oy) / obs_spec.COURSE_WID_Y,
                             math.cos(dyaw2), math.sin(dyaw2), fwd)
        # (Change 25) PRIVILEGED, TRAINING-ONLY: per-TOKEN (N_BINS//4) wall/cone
        # ground truth, downsampled to match net.py ScanEncoder's token
        # granularity -- the loss target for the learned wall/cone classifier
        # that net.py runs on every real (non-privileged) forward pass. Never in
        # the obs; the classifier itself only ever reads the scan.
        n_tok = obs_spec.N_BINS // 4
        info["cone_gt"] = tuple(
            sum(self._cone_gt[i * 4:i * 4 + 4]) / 4.0 for i in range(n_tok)
        )
        return self._obs(), float(r), terminated, truncated, info


def make_env(sensor: str, pinned: bool = False, seed: int | None = None,
             course_mode: str = "random"):
    return AvoidEnv(sensor=sensor, pinned=pinned, seed=seed, course_mode=course_mode)
