"""
env.py  --  builds a randomly varied simulated world for each run (an "episode").

`AvoidEnv` wraps sim/rl/world2d.World in the standard Gymnasium interface. On reset() it
draws a set of random variations (from sim/domain_randomization.py) and applies them to
the robot's movement and the sensor model. Then it builds the course. The course always
uses the standard layout, and the start position depends on --course:
  * random:  the start follows the rule in docs/procedure.md;
  * hero:    one fixed start position;
  * heldout: layouts the robot has not seen, made by the generator.
sim/rl/eval.py and sim/rl/view_web.py run it one control step at a time (about 50 steps a
second). The time per step is the real elapsed time, varied a little at random, and the
robot's own position tracking adds up that same time, as policy_runner does on the robot.

The current controller does not use the input values that
step() returns (src/robot/obs_spec.build_obs), the reward terms (the W_* and K_* numbers
below), the training schedule (set_curriculum), and the extra true values in `info`. eval.py
reads none of them.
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
from world2d import (World, Dynamics, SensorModel, hero_layout, ROBOT_MASS_KG,   # noqa: E402
                     V_MAX, W_MAX, BEAM_MAX_M, EP_LEN_S, HOLD_S, DT_NOM,
                     LIDAR_BEAM_HALFWIDTH_DEG, WHEEL_BASE_M,
                     LIDAR_STREAM_SWEEP_DPS)
# The input values are defined ONCE, in the robot's own code, and imported here. So the
# simulation and the robot build them with literally the same function.
import obs_spec                                                # noqa: E402
from obs_spec import build_obs, new_map, new_scan, OBS_DIM     # noqa: E402
from localize import SpinLocalizer, SPIN_SECONDS               # noqa: E402  (shared by the simulation and the robot)
import odometry                                                # noqa: E402  (the wheel sensor and gyro numbers)

assert obs_spec.BEAM_MAX_M == BEAM_MAX_M, "obs_spec vs world2d BEAM_MAX_M mismatch"
import course as _course                                       # noqa: E402
assert _course.EPISODE_TIMEOUT_S == EP_LEN_S, "robot timeout vs sim episode length mismatch"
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

ACT_DIM = 2                       # [forward speed from 0 to 1 after remapping, turn speed from -1 to 1]
HARD_STEP_CAP = int(EP_LEN_S * 50 * 1.5)   # a safety limit only; the real end is when world.t reaches EP_LEN_S

# The reward. It was kept from the retired training setup, and nothing in the current
# program reads it. The terms were:
#   1. Approach shaping. W_APPROACH * (previous distance to the target - distance now), positive
#      when moving towards the target. It is ALWAYS kept. Over a whole run the terms cancel out
#      exactly, leaving W_APPROACH * (starting distance - final distance), which is the net
#      progress towards the target. That is limited by W_APPROACH * the starting distance. A
#      closed loop adds up to 0, so circling cannot earn points. And a real success is worth far
#      more (W_SUCCESS). It is never refunded on any ending.
#      after a collision. That made the learning method spread the big refund back onto the
#      approach steps, and it taught the controller that approaching the target is a trap.
#      The controller collapsed to standing still. Do not bring that back.
#   2. W_SUCCESS: paid once, on the step when the whole outline has been held inside the target
#      circle long enough. This is a SUCCESS, and the run restarts.
#   3. W_COLLIDE: a one-time cost on the step when the robot's rectangle touches anything solid
#      (a cone or an outer wall). This is a FAILURE, and the run restarts.
#   4. W_TIME: a small cost on every step. It makes a full time-out worse than a clean crash.
#      Otherwise, once the task gets hard, the controller learns to just stand still for the whole
#      time. With this cost, heading for the target is the only way to score well.
#   5. W_INGOAL: a ratchet bonus towards the hold requirement. It pays W_INGOAL on every step where
#      the count of steps in a row inside the target (world.hold_steps) reaches a NEW highest
#      value for the run. The controllers were learning near-perfect obstacle avoidance, but then
#      refused to commit to entering the target and staying (over 90% time-outs). This gives a
#      steady signal along the "build up hold_steps" direction, between the rare W_SUCCESS payments.
#      Only new highs pay, so it is capped at hold_req * W_INGOAL per run (far less than W_SUCCESS),
#      and wobbling in and out of the circle cannot earn extra.
#   6. W_ENTER: paid once, on the first step when the outline is inside the target circle during
#      this run. As the start area got wider, the controller kept LOSING the "go to the target"
#      behaviour (its best success rate was about 13% early on, then about 0 with over 95% time-outs
#      once starts were spread out). This is a small bounded reward that says "touching the target
#      is worth something even if you do not hold it". It is paid once, so it cannot be farmed, and
#      W_SUCCESS still dwarfs it.
#   7. W_SMOOTH: a tiny penalty for changing the command (never positive). It is skipped on step 1,
#      which has no earlier command to compare with.
W_APPROACH = 6.0      # Going towards the target must outweigh wandering around. It still cancels out, so it cannot be farmed.
                       # Larger values reduce the terminal-state penalty too much.
                       # (Those reward checks have since been removed.) With W_COLLIDE = 10 and W_SUCCESS = 100, the safe maximum is only
                       # about 6.4, so 6.0 is already at the limit. We put it back.
W_SUCCESS = 100.0
W_COLLIDE = 14.0       # the one-time cost of touching a cone or a wall.
                       #   A cost of 25 was too much. Collisions fell to 24%, but the controller BALKED:
                       #   time-outs rose to over 55% and successes kept falling. 14 means a crash hurts but
                       #   is not terrifying. It is paired with a freer final approach and a pull towards the
                       #   target. It is still below W_SUCCESS.
W_TIME = 0.002         # a tiny cost on every step (it discourages driving in aimless circles)
W_FAR = 0.03           # A STEADY cost for distance to the target that does NOT cancel out: reward -= W_FAR*min(1, gd/FAR_D0)
                       #   on every step when the outline is NOT in the target circle, whatever the robot does. The approach shaping
                       #   above cancels out to 0 if the robot freezes. So standing still cost only W_TIME + W_IDLE (about -87 per
                       #   run), and several training runs learned to accept that. One ended with a reward of about -87, 100%
                       #   time-outs, 0% collisions: a total freeze. This term makes freezing far from the target always worse than
                       #   ANY progress towards it. It cannot be farmed: circling at a constant distance still costs, and rushing to
                       #   a collision (shaping minus W_COLLIDE) still scores far below rushing to the target (shaping plus W_SUCCESS).
                       #   The most it can cost in one run is W_FAR * HARD_STEP_CAP (about -67), about the same as W_IDLE and well
                       #   below W_SUCCESS.
FAR_D0 = 6.0           # metres. It scales the distance to the target (about the room's diagonal). gd/FAR_D0 is capped at 1.0.
W_IDLE = 0.10          # Cost for every near-stationary step outside the target. It makes a stalled
                        #   policy less rewarding than useful progress and preserves viewpoint changes needed
                        #   for localization.
W_INGOAL = 0.40        # the ratchet bonus for each new highest hold step (capped at hold_req times this)
W_ENTER = 12.0         # paid once, on the first step when the outline is in the target circle during this run
W_HOLD = 0.15          # a bonus on every step while the WHOLE outline is in the target circle: W_HOLD*(1 - d_centre/goal_r).
                       #   A steady "move to the middle and stay" signal. It is capped at hold_req*W_HOLD (about 3.75), far
                       #   below W_SUCCESS, and it needs the true outline to be inside, so it cannot be farmed. It makes
                       #   "put in the target, then park" a net gain from the very first step.
W_SMOOTH = 0.01        # a tiny penalty for changing commands. It stops the real motors from jerking back and forth.

# More steady navigation terms (from the reference code reiniscimurs velodyne_env and IPAPRec). The reward
# only ever PENALISED things. Nothing paid the controller to make STEADY progress
# towards the target, or to EASE OFF a cone before hitting it. One training run (with position finding and
# W_FAR) showed that the controller now knew the direction of the target, and went in a straight line
# through the cones, with collisions at about 55% and rising. These add the two missing pulls.
_REF_TERMS = True   # a master switch for the 3 steady terms below. The (since removed) reward checks
                    #   set this to False to keep their exact-value tests clean. A separate test,
                    #   test_ref_terms, covers the terms themselves.
K_FWD  = 0.05   # A reward on every step: K_FWD * (v/V_MAX, at least 0) * max(0, cos(direction to the target - heading)).
                #   It pays for driving TOWARDS the target. (The cos term stops it paying for orbiting or backing away, so it cannot be farmed.)
                #   A full trip earns about +8. K_FWD*HARD_STEP_CAP is about +75, below W_SUCCESS = 100.
K_SPIN = 0.02   # A cost on every step: K_SPIN * |w|/W_MAX. It discourages spinning on the spot.
K_PROX = 0.09   # A cost on every step while 0 < the gap to the nearest cone < PROX_D, and gd > NEAR_D: K_PROX*(1-gap/PROX_D).
PROX_D = 0.55   # It is switched off in the final approach (gd <= NEAR_D). The target circle is ringed by 5 cones
                #   (x from 4.55 to 5.33; the target is at x 5.84), and a penalty for being close to cones there made one training
                #   run BALK. The controller must be free to thread through the ring. It cannot be farmed (it uses the true
                #   outline, and it is capped on each step), and an ordinary trip across the middle of the course still pays it.
K_NEAR = 0.06   # A reward on every step while not in the target and gd < NEAR_D: K_NEAR*(NEAR_D-gd)/NEAR_D.
NEAR_D = 1.5    #   This is the mirror image of W_FAR. It is a pull that does not cancel out, through the final stretch, to beat
                #   the balk at the ring of cones. It is capped at K_NEAR per step, and it needs the true distance. Circling in the
                #   near zone still costs W_TIME and gives up W_SUCCESS, so it cannot be farmed. A real approach collects it for
                #   about 15 to 40 steps (about +0.5 to +1.5) and then gets W_SUCCESS.

# The training schedule for the start position. A band around the target, which widens in a
# straight line as progress p goes from 0 to 1, until it covers the whole area at p = 1. (At p >= 1 it
# is exactly the old fully random start.) The start DIRECTION is fully random at every p.
BAND0_X = 1.0             # at p = 0, the band's lower x edge starts this far (m) short of goal_x
BAND0_Y = 0.9             # at p = 0, the band reaches this far (m) either side of the target's centre line
BAND_RETRY_SHRINK = 0.9   # after a few failed validate_layout tries, ease the band towards the full area


def _spawn_band(p, wm, L, Wd, gx, gy):
    """Returns the start-area limits (x_lo, x_hi, y_lo, y_hi) for training progress p between 0 and 1.
    At p >= 1 it is exactly the full area [wm, L-wm] x [wm, Wd-wm] (the same sampler as for
    evaluation and for the real robot, step for step). Below 1 it is a band around the
    target that grows in a straight line: x grows from [gx-BAND0_X, L-wm] out to [wm, L-wm], and y
    grows from +-BAND0_Y around gy out to the full width."""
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
        assert course_mode in ("random", "heldout", "hero", "mini")
        self.sensor = sensor
        self.pinned = pinned
        self.course_mode = course_mode
        # False by default. sim/rl/eval.py does its own start-up position finding, outside this
        # class, together with a test movement to settle which of two rival guesses is right.
        # (localize.SpinLocalizer.solve() used to always return TWO rival guesses from the walls
        # alone. Settling which one was true needed a real test movement, which this class cannot do
        # inside reset().) `_startup_localize` below is kept only as a rough shortcut that leaves the
        # ambiguity UNSETTLED, for code that just wants the position counter set near the right spot
        # (for example quick manual smoke tests).
        self.localize_on_reset = bool(localize_on_reset)
        self._loc_conf = 0.0
        self.rng = random.Random(seed)
        self.observation_space = spaces.Box(-10.0, 10.0, (OBS_DIM,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (ACT_DIM,), np.float32)
        self.world: World | None = None
        self._n = 0
        self._t_drive0 = 0.0            # the value of world.t when the robot started driving (see start_clock)
        self._act_buf: deque = deque()
        self._scan = new_scan()         # the rolling picture of distances (in the robot's counting frame), used for the input values
        self._omap_true = new_map()     # the measured points in the true room frame (for the viewers only)
        # TRUE VALUES FOR TRAINING ONLY. For each direction bin: was the most recent hit in
        # this bin a cone (1.0), or not (0.0, the default: a wall, clutter, or no hit)? These are never
        # in the input values. They were only a target for training net.py's wall-or-cone
        # classifier, which itself only ever reads the scan. So the gap between the simulation and the
        # robot stays zero.
        self._cone_gt = [0.0] * obs_spec.N_BINS
        self._prev = np.zeros(ACT_DIM, np.float32)
        self._prev_gd = 0.0
        self._shape_sum = 0.0          # the approach shaping collected during this run (not used since tweak #5)
        self._hold_max = 0            # the highest world.hold_steps seen during this run (for the W_INGOAL ratchet)
        self._entered = False        # whether the outline has been in the target circle yet during this run (for W_ENTER)
        self.gamma = float(gamma)      # the trainer's discount, passed through and not used (the shaping uses exactly 1)
        self._hold_req = 25
        self._cur_progress = 1.0        # 1.0 means the full course; train.py lowers it early on (the training schedule)

    # -- the training difficulty ramp (retired; evaluation never calls it) ---- #
    def set_curriculum(self, progress: float) -> None:
        """`progress` is the overall training progress, between 0 and 1. It drives TWO ramps together:
        (1) cone size, which starts as a tiny stub and widens until it straddles the real 1.0x build
        at 1.0; and (2) the start position, a band around the target that grows in a straight line
        until it covers the whole area at 1.0 (see _spawn_band). The start DIRECTION is fully random
        at every progress. At progress 1.0 the start band IS the whole area, which is identical to the
        old fully random start. Evaluation and the real robot never call this, so they always get that.
        The target position is never part of the input values."""
        self._cur_progress = float(np.clip(progress, 0.0, 1.0))

    def _hero_sized_layout(self, r: random.Random) -> CourseLayout:
        """The course is ALWAYS the standard layout: the same 14 cone positions, the same
        outline, the same target. What varies per run is one cone SIZE (the same for all 14) and
        the start position. The training schedule widens the cone-size range AND the start band
        (from around the target to the whole area at progress 1.0; the direction is always fully
        random). At progress 1.0 the start draw is identical to the old fully random one. The layout is
        checked again to make sure the target can be reached. If it keeps being rejected, the start band
        widens towards the full area, and finally it falls back to the standard layout."""
        base = hero_layout()
        base_r = base.cones[0].radius
        base_h = base.cones[0].height
        cfg = CourseGeneratorCfg()
        wm = cfg.robot_radius_m + cfg.robot_clearance_margin_m
        p = self._cur_progress
        # Every printed cone is the same size, so the cones are never scaled
        lo = hi = 1.0
        if not self.pinned:
            x_lo, x_hi, y_lo, y_hi = _spawn_band(
                p, wm, base.length_m, base.width_m, base.goal_x, base.goal_y)

        for i in range(16):
            scale = 1.0 if self.pinned else r.uniform(lo, hi)
            rad, hgt = base_r * scale, base_h * scale
            if self.pinned:
                sx, sy, sh = base.spawn_x, base.spawn_y, base.spawn_heading_rad
            else:
                # Start: the training band sets the POSITION only. The direction is FULLY RANDOM at
                # every p. A direction schedule (direction close to the bearing of the
                # target early on) and UNDID it. It made the true direction line up with the
                # position, so the network learned to predict the direction from the weak position
                # signal instead of from the shapes it saw. That was a cheat, and it collapsed at
                # progress 1.0. Finding the direction without being told has to be trained from the very
                # start, with no such shortcut.
                sx = r.uniform(x_lo, x_hi)
                sy = r.uniform(y_lo, y_hi)
                sh = r.uniform(-math.pi, math.pi)
            cand = CourseLayout(
                seed=base.seed, width_m=base.width_m, length_m=base.length_m,
                cones=[ConeSpec(c.x, c.y, rad, hgt, "cone") for c in base.cones],
                goal_x=base.goal_x, goal_y=base.goal_y, goal_radius_m=base.goal_radius_m,
                spawn_x=sx, spawn_y=sy, spawn_heading_rad=sh)
            ok, why = validate_layout(cand, cfg)
            if ok:                                        # the placement rule from docs/procedure.md:
                return cand                               #   the axle at least 0.20 m from every cone edge, wall and the
                                                          #   edge of the target circle; any direction
            hi = max(lo, hi * 0.9)                    # the cones are too fat to leave a path, so shrink them and try again
            if not self.pinned and i >= 3:            # the tight band gets the first 4 tries; after that, ease towards
                x_lo = wm + (x_lo - wm) * BAND_RETRY_SHRINK   #   the full area, so a hard course still gets a start spot (no change once full)
                y_lo = wm + (y_lo - wm) * BAND_RETRY_SHRINK
                y_hi = (base.width_m - wm) - ((base.width_m - wm) - y_hi) * BAND_RETRY_SHRINK
        return base                                  # give up and use the standard layout

    @staticmethod
    def _mini_layout() -> CourseLayout:
        """The physical practice arena, from the shared robot-side definition."""
        spec = _course.MINI_COURSE
        return CourseLayout(
            seed=0, width_m=spec.width_m, length_m=spec.length_m,
            cones=[ConeSpec(x, y, spec.cone_radius_m, spec.cone_height_m, "cone")
                   for x, y in spec.cones_xy],
            goal_x=spec.goal_xy[0], goal_y=spec.goal_xy[1], goal_radius_m=spec.goal_radius_m,
            spawn_x=spec.spawn[0], spawn_y=spec.spawn[1],
            spawn_heading_rad=math.radians(spec.spawn[2]),
        )

    # -- the random variation (DR) is applied to the robot ------------------------------------------ #
    def _configure(self) -> None:
        ep = self.rng.randrange(1 << 30)
        r = self.rng
        cfg = dr.PINNED if self.pinned else dr.sample(seed=ep, run_idx=ep % 10,
                                                      n_runs=10, build_seed=ep // 10)
        son = self.sensor == "sonar"
        z = self.pinned                              # pinned means no random variation

        dyn = Dynamics(
            wheel_base=WHEEL_BASE_M * (1.0 if z else r.uniform(0.94, 1.06)),
            motor_gain=cfg.motor_gain,
            motor_tau=0.12 if z else 0.10 + 0.05 * r.random(),   # from 0.10 to 0.15; the robot's position tracking assumes 0.12
            heading_bias=np.deg2rad(cfg.heading_bias_deg_per_s),
            friction_slip=0.0,                   # replaced by the physics: grip = floor friction x weight on the wheel
            mu=0.9 if z else cfg.floor_friction,
            mass_kg=ROBOT_MASS_KG + (0.0 if z else cfg.mass_delta_g / 1000.0),
            ctrl_hz=50.0 if z else (r.uniform(40.0, 50.0) if son else r.uniform(47.0, 50.0)),
            ctrl_hz_jitter=0.0 if z else 0.10,
            act_delay_steps=max(1, round(cfg.control_latency_ms / 1000.0 * (44 if son else 49))),
            latency_spike_prob=0.0 if z else cfg.latency_tail_prob,
            gain_sag=0.0 if z else cfg.drift_battery,
            motor_deadband=0.0 if z else cfg.motor_deadband,
            wheel_imbalance=0.0 if z else cfg.wheel_imbalance,
            deadband_imbalance=0.0 if z else cfg.deadband_imbalance,
            load_sag=0.0 if z else cfg.load_sag,
            motor_feedback=True,                 # policy_runner's default: the robot's own MotorFeedbackDrive
            # Errors of the turn sensor (gyro). The numbers below are for a part of the MPU-6050 class after
            # its constant offset is measured at power-on. A conservative guess: about 0.4% scale error,
            # about 0.1 degrees per second of leftover offset (from the offset and from temperature), which is
            # about 2 degrees of heading over an 18 s run, and about 0.3 degrees per second of noise on each
            # reading, which averages out over time. Measure yours with tools/imu_bias_check and tighten
            # these numbers if the results are better.
            # These values come from the datasheet and the offset measurement of the parts on the parts
            # list. They have NOT yet been measured on real hardware (the parts are not in hand).
            # After odometry.calibrate() measures the offset during its 1 s still period, the offset stays
            # steady to about 0.001 rad/s (about 3.4 degrees a minute), and the noise on the turn rate is
            # about 0.0035 rad/s (which averages out). BUILD.md says: once the parts arrive, run
            # tools/imu_bias_check and a wheel-radius calibration, and put the measured numbers here. The
            # SAME values are used for both sensors (the robot's position tracking does not depend on the sensor).
            # Widened 2026-12-03 (Micah: noise wherever feasible, IMU): the MPU-6050's sensitivity
            # tolerance is +-3% (datasheet); the real robot's measured +0.5% (362 deg for a 360 deg
            # turn), so +-1.5%. The offset left after calibration is ~0.1 deg/s (warm-up, vibration),
            # and it DRIFTS during the run (gyro_bias_walk, a random walk). The noise on each reading
            # varies with how much the chassis shakes.
            gyro_scale=1.0 if z else r.uniform(0.985, 1.015),
            gyro_bias=0.0 if z else r.gauss(0.0, 0.0020),
            gyro_bias_walk=0.0 if z else r.uniform(0.0002, 0.0010),
            gyro_noise=0.0 if z else r.uniform(0.002, 0.008),
            # Wheel sensors (Hall-effect, two channels): the scale error comes from the wheel-radius
            # tolerance (about +-0.8% when set with calipers). That is about 0.04 m along the path over a 5 m
            # trip. The noise comes from jitter at the signal edges.
            enc_scale=1.0 if z else r.uniform(0.992, 1.008),
            enc_noise=0.0 if z else 0.003,
            # The sensors' own resolution. It is part of how they work, so it stays on in pinned mode too:
            # whole wheel counts at the robot's calibrated counts per wheel turn, and the gyro's 16-bit
            # output behind its 44 Hz on-chip filter (the settings in odometry.py)
            enc_m_per_count=2.0 * math.pi * odometry.WHEEL_RADIUS_M / odometry.ENC_CPR,
            gyro_lsb_dps=odometry._GYRO_LSB_250DPS,
            gyro_dlpf_hz=44.0,
        )
        common = dict(
            beam_z_m=cfg.sensor_mount_height_m,                     # the height varies a little with printing and assembly
            bearing_bias_deg=0.0 if z else r.gauss(0, 1.2),          # mounting tolerance
            range_bias_m=0.0 if z else r.gauss(0, 0.008),
            jitter_still_deg=0.1 if z else r.uniform(0.1, 0.5),
        )
        if son:
            sen = SensorModel(kind="sonar",
                              sweep_dps=cfg.sonar_spin_hz * 360.0,
                              max_range_m=4.0,               # the HC-SR04's reliable limit (the same as the 395 cm cut-off in sensors.py)
                              fwd_offset_m=0.0835 if z else cfg.sonar_fwd_offset_m,
                              arm_m=0.0483 if z else cfg.sonar_arm_m,
                              sweep_wobble=0.0 if z else cfg.sonar_spin_wobble,
                              sweep_lumpy=0.0 if z else cfg.sonar_spin_lumpy,
                              sweep_lumpy_phase_deg=r.uniform(-180.0, 180.0),
                              sweep_hitch_prob=0.0 if z else cfg.sonar_spin_hitch_prob,
                              sweep_back_forth=True,     # it sweeps the field of view (sensor_timing.sweep_direction)
                              sweep_reverse_s=cfg.sonar_reverse_s,
                              sweep_back_scale=1.0 if z else 1.0 + cfg.sonar_sweep_asym,
                              enc_ecc1_deg=0.0 if z else cfg.encoder_ecc1_deg,
                              enc_ecc1_phase_deg=r.uniform(-180.0, 180.0),
                              enc_ecc2_deg=0.0 if z else cfg.encoder_ecc2_deg,
                              enc_ecc2_phase_deg=r.uniform(-180.0, 180.0),
                              enc_steps=4096,                # the AS5600's 12-bit angle
                              beam_half_deg=14.0 if z else cfg.sonar_half_angle_deg,
                              bearing_read_err_deg=0.0 if z else cfg.encoder_angle_err_deg,
                              range_scale=1.0 if z else cfg.sos_temp_scale,
                              range_noise_m=0.0 if z else 0.010,
                              range_quant_m=0.0 if z else 0.003,
                              dropout=0.0 if z else 0.02,
                              jitter_moving_deg=0.1 if z else r.uniform(0.8, 2.5),
                              ring_min_cm=0.0 if z else cfg.sonar_ring_min_cm,
                              phantom_prob=0.0 if z else cfg.sonar_multipath_prob,
                              # The blind slice: the AS5600 gantry blocks the view. This is part of how it works,
                              # so it stays on in pinned mode. The simulation must match the robot exactly:
                              # src/robot/sensors.py blanks out the identical angles, and hardware/verify_fit.py
                              # checks that the half-angle equals the shadow in the 3D design.
                              blind_half_deg=dr.FOV_BLIND_HALF_DEG,       # the shared field of view: the head hears the
                              blind_center_deg=dr.FOV_BLIND_CENTER_DEG,   # robot itself there (measured), both sensors blanked alike
                              jitter_v_ref=0.2, **common)
        else:
            sen = SensorModel(kind="lidar",
                              scan_hz=cfg.lidar_scan_hz,     # the LD19 head's turn speed, which sets how old a reading is
                              sweep_dps=LIDAR_STREAM_SWEEP_DPS,
                              pitch_deg=cfg.lidar_pitch_err_deg,       # the pedestal is not perfectly level
                              max_range_m=12.0,              # the LD19's rated range
                              fwd_offset_m=0.0835 if z else cfg.lidar_fwd_offset_m,
                              beam_half_deg=LIDAR_BEAM_HALFWIDTH_DEG,
                              range_noise_m=cfg.lidar_range_noise_m,
                              range_quant_m=0.0 if z else 0.015,      # the LD19's resolution is about 15 mm
                              dropout=cfg.lidar_dropout_frac,          # the LD19's normal rate of no-return readings (about 2%)
                              # Matte plastic cones are not shiny, so readings that are too short because of
                              # a bounce are rare
                              misread_prob=0.0 if z else r.uniform(0.0, 0.012),
                              # ... and they are not a *dark* target either: only a little is lost at a grazing
                              # angle off the curved face. cfg.lidar_dark_dropout (0.10 to 0.55) is for real
                              # obstacles that reflect little light. The 14-cone course has none.
                              dark_dropout=0.0 if z else r.uniform(0.0, 0.06),
                              jitter_moving_deg=0.1 if z else r.uniform(0.3, 1.3),
                              blind_half_deg=dr.FOV_BLIND_HALF_DEG,       # the shared field of view, the same as the
                              blind_center_deg=dr.FOV_BLIND_CENTER_DEG,   # ultrasonic's (a fair comparison)
                              jitter_v_ref=0.2, **common)

        # The arena is a closed 12 by 20 ft box made of coroplast, with a wall on all FOUR sides
        # right at the taped edge (a few millimetres of slack from building it, no gap, never an
        # opening). The beam ends at the wall, and the controller finds its position against it.
        sb = getattr(cfg, "venue_wall_setback_m", 0.03)
        wall_setback = {k: (0.0 if z else r.uniform(0.0, sb))
                        for k in ("xmin", "xmax", "ymin", "ymax")}

        # Training ("random" mode) ALWAYS uses the standard layout; only the cone size changes from
        # run to run. The "hero" and "heldout" evaluation modes keep their own source of courses.
        fixed_layout = (self._mini_layout() if self.course_mode == "mini" else
                        self._hero_sized_layout(r) if self.course_mode == "random" else None)

        self.world = World(
            dyn=dyn, sen=sen, rng=random.Random(ep ^ 0x9E3779B9),
            course_mode=self.course_mode,
            fixed_layout=fixed_layout,
            spawn_pos_jitter_m=0.0 if z else 0.03,
            spawn_yaw_jitter_deg=0.0 if z else 3.0,
            cone_pos_jitter_m=0.0 if z else cfg.obstacle_pos_noise_m,
            n_clutter=0,                                  # a closed coroplast arena, with only the cones inside
            wall_setback=wall_setback,
            ep_len_s=EP_LEN_S,
        )
        # The hold counter counts loop steps. The simulation and policy_runner both run their loops
        # at the SAME usual rate, so this is a fixed count, not one scaled by ctrl_hz
        self._hold_req = max(1, round(HOLD_S / DT_NOM))
        self._act_buf = deque([np.zeros(ACT_DIM, np.float32)] * dyn.act_delay_steps,
                              maxlen=max(1, dyn.act_delay_steps))

    # -- the input values ---------------------------------------------- #
    def _obs(self) -> np.ndarray:
        w = self.world
        b_deg, r_cm = w.beam_reading()          # one live sweep reading (it uses the random generator, so it has side effects)
        self._last_beam = (b_deg, r_cm)         # the SAME reading that build_obs uses. It is handed to the shared
                                                #   navigator's close-range safety layer, with no extra
                                                #   beam_reading() call and no extra use of the random generator.
        # The SAME builder the robot runs: src/robot/obs_spec.build_obs. The position and speed are
        # the robot's own ESTIMATE (w.ox, w.oy, w.oyaw), never the true position. The estimate
        # starts at (0, 0, 0) at power-on. build_obs puts this step's reading into
        # self._scan by its direction in the robot's counting frame (identical code on the robot).
        obs = build_obs(b_deg, r_cm, w.ox, w.oy, w.oyaw, w.ov, w.ow, self._prev,
                        self._scan)
        # A parallel map in the TRUE room frame, for the viewers only (never in the input values).
        # The hit is worked out again from the true start of the scan and the true heading, and it
        # is recorded under exactly the same condition that build_obs uses, so the two maps stay in step.
        r_cm_c = min(r_cm, BEAM_MAX_M * 100.0)
        if r_cm_c < BEAM_MAX_M * 100.0 - 0.1:
            r_m = r_cm_c / 100.0
            wa = w.yaw + math.radians(b_deg)
            sox, soy = w._scan_origin(b_deg)
            self._omap_true.add(sox + r_m * math.cos(wa), soy + r_m * math.sin(wa))
            # The TRUE value for this bin. It uses the same sorting by direction in the robot's counting
            # frame as obs_spec.build_obs just used (the counted heading, not the true heading, so the index
            # lines up with the bin that build_obs actually wrote into).
            wb = obs_spec._wrap(w.oyaw + math.radians(b_deg))
            idx = int((wb + math.pi) / obs_spec._BIN_W)
            if idx >= obs_spec.N_BINS:
                idx = obs_spec.N_BINS - 1
            self._cone_gt[idx] = 1.0 if w._last_hit_name == "cone" else 0.0
        return np.asarray(obs, dtype=np.float32)

    _N_SPIN = None

    def _startup_localize(self) -> None:
        """The robot stands STILL for about SPIN_SECONDS while the sensor sweeps. The SAME
        shared SpinLocalizer (src/robot/localize.py) that policy_runner runs at power-on tries
        many positions against the scattered (direction, distance) readings and the known room and
        14-cone map. It then sets the robot's position counter to the position it finds in the room.
        The gap between the simulation and the robot is zero. This runs AFTER world.reset() has drawn the
        start position, and it uses none of the random numbers for the start, so the results
        stay byte-for-byte the same as before."""
        w = self.world
        if AvoidEnv._N_SPIN is None:
            AvoidEnv._N_SPIN = int(round(SPIN_SECONDS / DT_NOM))
        bh = w.sen.beam_half_deg if self.sensor == "sonar" else 0.5
        loc = SpinLocalizer(
            beam_half_deg=bh,
            known_cones=[(c.x, c.y) for c in w.layout.cones],
            cone_radius=w.layout.cones[0].radius,
            room_size=(w.layout.length_m, w.layout.width_m),
        )
        # During this perfectly still period, the robot MEASURES the gyro's constant offset
        # (odometry.Odometry.calibrate) and the wheel sensors read about 0, so its position counter
        # does not move while it sweeps. Copy that: hold the counter fixed during the
        # spin. (w.step still moves the true position, the sensor sweep and the random numbers on.)
        _o0 = (w.ox, w.oy, w.oyaw)
        for _ in range(AvoidEnv._N_SPIN):
            w.step(0.0, 0.0)                          # sweeping while standing still
            b_deg, r_cm = w.beam_reading()
            loc.feed(b_deg, r_cm, _o0[2], _o0[0], _o0[1])
        w.ox, w.oy, w.oyaw = _o0
        est = loc.solve()          # returns (guess A, guess B, confidence), or None. See the description of the class
        if est is not None:
            hyp_a, _hyp_b, conf = est
            w.ox, w.oy, w.oyaw, _inl = hyp_a   # an UNSETTLED pick; see the note in __init__
            self._loc_conf = conf
        else:
            self._loc_conf = 0.0
        # Put the run back to a fresh start. The true position is untouched (the speed was 0 for
        # the whole spin). bearing_deg keeps its swept value, because a real sensor does not
        # wind back its sweep between the spin and step 1.
        w.t = 0.0
        w.v = w.w = w.ov = w.ow = 0.0
        w.hold_steps = 0

    # -- the Gymnasium interface ------------------------------------------------ #
    def start_clock(self) -> None:
        """Starts the time limit for the run now. The time limit counts from when the robot starts
        driving, after it has found its position at the start (see docs/procedure.md#the-course, "How
        a run ends"). This is exactly when policy_runner starts its clock. Code that runs its own
        start-up (eval.py, view_web.py) calls this once the position is found."""
        self._t_drive0 = self.world.t

    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng.seed(seed)
        self._configure()
        self.world.reset()
        if self.localize_on_reset:
            self._startup_localize()                  # spin and compare the scan, then set w.ox, w.oy, w.oyaw
        # For training only (true values): did the start-up position finder settle which end is which
        # (the 180-degree flip), or is this a flipped start? A flipped run has input values that contradict
        # any expert or goal-directed target, so ppo.py hides these runs from the controller's loss
        # (the value and helper learning still use them). This is about 15% of random starts.
        # Evaluation and the real robot never read this.
        self.start_clock()
        w = self.world
        _herr = abs(math.atan2(math.sin(w.oyaw - w.yaw), math.cos(w.oyaw - w.yaw)))
        self._seed_ok = 1.0 if _herr < math.radians(35.0) else 0.0
        self._n = 0
        self._prev[:] = 0.0
        self._prev_gd = self.world.goal_dist()
        self._shape_sum = 0.0
        self._hold_max = 0
        self._entered = False
        self._scan = new_scan()         # a fresh rolling picture of distances (in the robot's counting frame), used for the input values
        self._omap_true = new_map()     # a fresh map for this run (in the true frame, for the viewers)
        self._cone_gt = [0.0] * obs_spec.N_BINS   # fresh true wall-or-cone values
        _ret = self._obs()
        # policy_runner's `scan` is EMPTY until its first control step. The start-up spin never
        # calls build_obs. The self._obs() call above put one reading in for the input values it
        # returns from reset. Clear it, so step 0 writes into a fresh scan, exactly as on the robot.
        self._scan = new_scan()
        return _ret, {}

    def step(self, action):
        a = np.clip(np.asarray(action, np.float32), -1.0, 1.0)
        self._act_buf.append(a.copy())
        da = self._act_buf[0]                              # the delayed command that is really applied
        v_cmd = (da[0] * 0.5 + 0.5) * V_MAX
        w_cmd = da[1] * W_MAX
        self.world.step(v_cmd, w_cmd)
        self._n += 1

        # ---- The reward: approach shaping (kept after any ending that is not a success), plus
        #      +W_SUCCESS for holding the target, and -W_COLLIDE for touching a cone or a wall ----
        gd = self.world.goal_dist()
        # In this form (exactly 1 for the discount), the terms cancel out to exactly W_APPROACH*(gd0 - gd_T)
        # over a run. So the total kept after a time-out is pure net progress towards the
        # target (it does not depend on how long the run was), and a closed loop adds up to exactly 0.
        shape = W_APPROACH * (self._prev_gd - gd)                   # positive when moving towards the target
        r = shape
        self._shape_sum += shape
        self._prev_gd = gd
        hs = self.world.hold_steps                                 # the number of steps in a row with the outline in the target circle
        if hs > self._hold_max:                                    # the ratchet: pay only for NEW hold progress
            r += W_INGOAL * (hs - self._hold_max)                  #   (capped at hold_req*W_INGOAL; going in and out cannot earn extra)
            self._hold_max = hs
        if hs > 0 and not self._entered:                           # paid once: the first time inside the circle
            r += W_ENTER
            self._entered = True
        if self.world.in_goal():                                   # the whole outline is in the circle, so go to the middle and STAY
            r += W_HOLD * (1.0 - min(1.0, gd / self.world.goal_r)) #   a steady bonus, capped at hold_req*W_HOLD, far below W_SUCCESS.
                                                                  #   It needs the TRUE outline inside, so it cannot be farmed.
                                                                  #   "Put in the target" is a net gain from step 1.
        r -= W_TIME                                                # a tiny cost for time
        if not self.world.in_goal():                              # a STEADY cost for being far from the target. It does NOT
            r -= W_FAR * min(1.0, gd / FAR_D0)                     #   cancel out, so freezing far from the target
                                                                  #   is no longer "safe": any progress beats it
        if hs == 0 and abs(self.world.v) < 0.35 * V_MAX:           # slow or stopped, and not in the target, so
            r -= W_IDLE                                            #   it must move (the scan needs movement to change viewpoint)
        # Steady navigation terms. The controller never sees these; they only
        # steer training, like every W_ value. They reward STEADY movement towards the target, a pull
        # that does not cancel out through the final stretch, no spinning on the spot, and easing off near
        # cones EXCEPT in the final approach. _REF_TERMS is the master switch (the reward checks turned it
        # off for their exact-value tests; test_ref_terms covers these terms directly).
        if _REF_TERMS:
            if not self.world.in_goal() and gd < NEAR_D:           # a closing pull that does not cancel out,
                r += K_NEAR * (NEAR_D - gd) / NEAR_D               #   which beats the balk at the ring of cones
            _gb = math.atan2(self.world.goal_y - self.world.y,
                             self.world.goal_x - self.world.x)      # the TRUE direction to the target
            _toward = math.cos(obs_spec._wrap(_gb - self.world.yaw))
            if _toward > 0.0 and self.world.v > 0.0:
                r += K_FWD * (self.world.v / V_MAX) * _toward
            r -= K_SPIN * abs(self.world.w) / W_MAX
            _clr = self.world.min_clearance_m()
            if 0.0 < _clr < PROX_D and gd > NEAR_D:                # NO penalty for being close to cones in the
                r -= K_PROX * (1.0 - _clr / PROX_D)                #   final approach, so it can thread through the ring
        if self._n > 1:                                            # step 1 has no earlier command
            r -= W_SMOOTH * float(np.sum((a - self._prev) ** 2))   # a penalty against jerking (zero or less)
        self._prev[:] = a

        # ---- The outcomes. Hitting anything is a FAILURE, holding the target is a SUCCESS, and
        #      reaching the time limit is a time-out. All of them restart the run. ----
        terminated = truncated = False
        info = {}
        if self.world.collided():                                  # a cone or a piece of clutter was touched
            terminated = True
            info["outcome"] = "collision"
        elif self.world.out_of_bounds():                           # the robot's rectangle touched an outer wall
            terminated = True
            info["outcome"] = "out_of_bounds"
        elif self.world.succeeded(self._hold_req):
            terminated = True
            info["outcome"] = "cleared"
        elif self.world.t - self._t_drive0 >= EP_LEN_S or self._n >= HARD_STEP_CAP:
            truncated = True
            info["outcome"] = "timeout"

        # The approach shaping is ALWAYS kept (it is never refunded on any ending). It cancels out
        # to net progress towards the target, and a closed loop adds up to about 0, so circling cannot
        # earn points. "Dive at the target, then crash" scores about
        # net progress minus W_COLLIDE minus time, which is still far below a real success (about +116)
        # and below just timing out there. So there is no reason to crash. An
        # Refunding the shaping after a collision would reward a controller that
        # APPROACHING is a trap (the learning method spread the big negative spike back onto the
        # approach steps), and it collapsed to standing still. Do not bring that back.
        oc = info.get("outcome")
        if oc in ("collision", "out_of_bounds"):
            r -= W_COLLIDE                  # the one-time cost of touching something (the shaping is kept)
        elif oc == "cleared":
            r += W_SUCCESS                  # the shaping is kept, plus the big bonus

        info["min_clearance_cm"] = self.world.min_clearance_m() * 100.0
        info["goal_dist_m"] = gd
        info["t_s"] = self.world.t - self._t_drive0     # the driving time, as the robot reports it
        info["seed_ok"] = self._seed_ok          # 1 means the position finder got the direction right, 0 means it is flipped
        # TRUE VALUES FOR TRAINING ONLY: the shift and turn between the ROOM frame and the robot's
        # counting frame, which the controller had to learn to work out: the shift, the heading modulo a
        # half-turn, and a SIGN bit (which of the 2 ends of the line is actually forward:
        # forward is cos(dyaw) >= 0). These feed a small helper part (net.py and ppo.py) that gives the
        # learning network's memory a start on finding its position. They are never in the input values
        # and never in the exported network, so the gap between the simulation and the robot is ZERO.
        w = self.world
        dyaw = w.yaw - w.oyaw
        dyaw2 = 2.0 * dyaw                       # cos and sin repeat every full turn, so no wrapping is needed before doubling
        fwd = 1.0 if math.cos(dyaw) >= 0.0 else 0.0
        info["true_pose"] = ((w.x - w.ox) / obs_spec.COURSE_LEN_X,
                             (w.y - w.oy) / obs_spec.COURSE_WID_Y,
                             math.cos(dyaw2), math.sin(dyaw2), fwd)
        # TRUE VALUES FOR TRAINING ONLY: wall-or-cone for each TOKEN (N_BINS//4),
        # reduced to match the token size of net.py's ScanEncoder. It is the target for training the
        # learned wall-or-cone classifier that net.py runs on every real (non-secret) pass.
        # It is never in the input values; the classifier itself only ever reads the scan.
        n_tok = obs_spec.N_BINS // 4
        info["cone_gt"] = tuple(
            sum(self._cone_gt[i * 4:i * 4 + 4]) / 4.0 for i in range(n_tok)
        )
        return self._obs(), float(r), terminated, truncated, info


def make_env(sensor: str, pinned: bool = False, seed: int | None = None,
             course_mode: str = "random"):
    return AvoidEnv(sensor=sensor, pinned=pinned, seed=seed, course_mode=course_mode)
