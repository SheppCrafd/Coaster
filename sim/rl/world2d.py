"""
world2d.py  --  a fast, faithful 2-D simulator of the exact robot + course.

The course, the reward, the success/fail rules and the randomised spawn are a
straight port of an existing Isaac Sim cone-navigation task:

  * course        sim/course_generator.py  (the SAME pure-numpy generator) --
                  a footprint, 14 identical cones scattered + rejection-sampled +
                  flood-fill-validated as reachable, a FIXED goal disc at the far
                  +x end, centred laterally.  build_hero_course() is the 12x20 ft
                  physical build; generate_course(seed) is the training seed space.
  * spawn         anywhere in the open area, any heading -- layout.spawn_* , which
                  the generator randomises per seed and validates clear of every
                  cone and the goal.
  * outcomes      the chassis rectangle touching a cone OR a perimeter wall =
                  fail, whole robot footprint inside the goal disc and HELD =
                  success, else time out at 30 s.

On top of that sits the deep per-episode + per-step randomisation (mapped in
env.py from sim/domain_randomization.py) so the policy learns to navigate off the
course geometry alone and survive a messy room and a wobbly cheap robot:
dynamics (wheel-base, motor gain + lag, heading veer, slip, control-rate jitter,
latency spikes, battery sag), sensor (mount bias, range noise, dropout,
speed-scaled angular jitter, quantisation, freeze glitch, phantom near reading,
sonar specular dropout off the slanted cones, faint lidar dropout), plus a
handful of background clutter boxes around the course footprint.

Units: metres, seconds, radians. Robot frame: +x forward, +y left.
"""

from __future__ import annotations

import math
import random
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))    # sim/
from course_generator import (                                   # noqa: E402
    CourseGeneratorCfg, CourseLayout, generate_course,
    TRAIN_SEED_UPPER, TOTAL_SEEDS,
)
from render_course_map import build_hero_course                  # noqa: E402

V_MAX = 0.30                 # action denorm ceiling -- MUST match src/robot/policy_runner.V_MAX
W_MAX = 2.2                  #                        -- MUST match src/robot/policy_runner.W_MAX
BEAM_MAX_M = 12.0            # LDROBOT LD19 rated range (0.02-12 m) -- the obs range ceiling /
                            #   "no echo" sentinel. == src/robot/policy_runner.BEAM_MAX_CM / 100.
                            #   The HC-SR04's real ~4 m limit is SensorModel.max_range_m (env.py).
LIDAR_BEAM_HALFWIDTH_DEG = 4.0   # the on-robot LD19 sample() takes the nearest return
                                 #   within +-4 deg of the virtual bearing (src/robot/
                                 #   lidar_ld19.sample window=4) -- the sim casts the same fan
SONAR_BEAM_HALFWIDTH_DEG = 15.0

# -- values lifted straight from the real robot code so sim == robot -------- #
V_REF = 0.25                 # m/s the robot actually reaches at full wheel duty -- src/robot/motors.V_REF
WHEEL_BASE_M = 0.15          # left<->right wheel centres (m)        -- src/robot/motors.WHEEL_BASE
MOTOR_TAU_ODO = 0.12         # fixed lag the onboard odometry assumes -- src/robot/policy_runner.MOTOR_TAU
DT_NOM = 1.0 / 50.0         # nominal loop period (target rate) -- src/robot/policy_runner.HZ
DT_MIN, DT_MAX = 1.0e-3, 0.10   # clamp on the per-step dt, SAME on sim + robot (policy_runner)
LIDAR_STREAM_SWEEP_DPS = 450.0   # virtual single-beam sweep rate -- MUST match src/robot/sensors.STREAM_SWEEP_DPS

ROBOT_RADIUS = 0.16          # bounding circle -- course_generator reachability + spawn/goal clearance

# LORE-ACCURATE chassis footprint, straight from hardware/params.py (mm -> m):
# the printed deck (DECK_LEN_X 165 x DECK_WID_Y 100) PLUS the 4 wheels
# (WHEEL_DIAMETER 66 x WHEEL_WIDTH 26) sitting at the corners on a 150 x 150
# track/wheelbase. +X forward, +Y left, origin at the rotation centre. The true
# outline is an I-beam / H shape -- a deck bar with a wheel at each corner -- not
# a single rectangle. Body-frame rects (cx, cy, half_x, half_y):
_DECK_HX,  _DECK_HY  = 0.165 / 2, 0.100 / 2       # 0.0825, 0.050
_WHEEL_HX, _WHEEL_HY = 0.066 / 2, 0.026 / 2       # 0.033, 0.013  (radius, half-width)
_WB2, _TR2 = 0.150 / 2, 0.150 / 2                 # 0.075  half wheelbase / half track
ROBOT_RECTS = (
    (0.0,   0.0,  _DECK_HX,  _DECK_HY),           # deck
    ( _WB2,  _TR2, _WHEEL_HX, _WHEEL_HY),         # front-left wheel
    ( _WB2, -_TR2, _WHEEL_HX, _WHEEL_HY),         # front-right
    (-_WB2,  _TR2, _WHEEL_HX, _WHEEL_HY),         # rear-left
    (-_WB2, -_TR2, _WHEEL_HX, _WHEEL_HY),         # rear-right
)
ROBOT_HALF_L = _WB2 + _WHEEL_HX     # 0.108  overall fore-aft half-extent (wheel reach)
ROBOT_HALF_W = _TR2 + _WHEEL_HY     # 0.088  overall lateral half-extent (wheel outer face)
ROBOT_BND_R = math.hypot(ROBOT_HALF_L, ROBOT_HALF_W)   # bounding circle, used for clutter only
SCAN_PLANE_M = 0.095         # sensor beam height -- clutter shorter than this passes UNDER the beam
EP_LEN_S = 80.0               # 30 s nominal travel allowance (original env_cfg_base.episode_length_s)
                              # + 10 s for HOLD_S + 40 s further margin. Widening the
                              # beam-reactive standoff distances (see navigator.py
                              # _REACT_SLOW_D/_REACT_STOP_D/_REACT_SIDE_D) to close a real
                              # sonar collision (a slow, steady drift into a cone the
                              # reactive layer never caught), and separately widening the
                              # A* keep-out margin around each cone (measured: a correctly-
                              # mapped cone still got a 12.5cm-clearance collision) to close
                              # a lidar collision, both make the controller meaningfully more
                              # cautious/circuitous on some seeds -- one sonar run measured
                              # 62.4s just to reach the goal after both widenings stacked.
                              # Rather than dial caution back down to fit a tight clock -- which is exactly
                              # how the earlier collision happened -- the clock grows. This
                              # is a real time cost of the safety margin, not a bug.
HOLD_S = 10.0                # must match src/robot/course.HOLD_S (success must be *held* this long)
OOB_MARGIN_M = 0.10          # legacy centre-point OOB slack -- no longer used here (out_of_bounds is now
                            #   chassis-rect vs a physical wall); src/robot/course keeps its own copy


# ---- DR-facing config (unchanged shape -- env.py maps DR onto these) --------- #
@dataclass
class Dynamics:
    wheel_base: float = 0.15
    motor_gain: float = 1.0
    motor_tau: float = 0.12
    heading_bias: float = 0.0          # rad/s constant veer
    friction_slip: float = 0.0         # fraction of commanded turn lost
    ctrl_hz: float = 50.0
    ctrl_hz_jitter: float = 0.0        # +/- fraction on dt each step
    act_delay_steps: int = 1
    latency_spike_prob: float = 0.0    # P(this step's dt is 2-4x)
    gain_sag: float = 0.0             # motor_gain *= (1 - gain_sag * t/T) over the episode
    motor_deadband: float = 0.0       # per-wheel PWM duty the gearbox stiction eats (0..1)
    # No skid-steer scrub terms: this is a 2WD + free-front-caster diff-drive
    # robot -- it rotates about the driven axle without scrubbing the tyres.
    # (Change 35) IMU (MPU-6050 gyro) on the deploy spec: onboard heading now
    # integrates the MEASURED yaw rate, not the drivetrain model. A MEMS gyro after
    # a power-on bias calibration holds ~1-3 deg over an 18 s traverse vs the
    # model's ~20-30 deg -- the drift that broke every blind pose-follower.
    gyro_scale: float = 1.0          # rate scale-factor error (~1%)
    gyro_bias: float = 0.0           # rad/s residual bias after startup calibration
    gyro_noise: float = 0.0          # rad/s white noise (per step)
    # (Change 35) WHEEL ENCODERS -- the IMU's partner. Onboard forward speed now
    # comes from the measured wheel rotation, not the drivetrain command model, so
    # dead-reckoned position drifts ~1-2% of path length (~0.1 m over 5 m) instead
    # of the model's ~0.5-1 m. Standard differential-drive odometry.
    enc_scale: float = 1.0           # wheel-odometry scale error (radius / gearing, ~1-2%)
    enc_noise: float = 0.0           # m/s white noise (per step)


@dataclass
class SensorModel:
    kind: str = "lidar"
    sweep_dps: float = 450.0
    max_range_m: float = 12.0         # physical sensing limit: LD19 12 m, HC-SR04 ~4 m. Beyond -> no echo.
    fwd_offset_m: float = 0.0         # scan origin ahead of robot centre (LiDAR mast / sonar turret)
    arm_m: float = 0.0               # sonar only: HC-SR04 head radius from the spin axis
    sweep_wobble: float = 0.0         # sonar: fractional rev-to-rev period jitter of the CR servo
    beam_half_deg: float = 0.5        # lidar pencil vs sonar cone half-angle (sonar: randomised per episode)
    bearing_bias_deg: float = 0.0     # per-episode mount tolerance
    bearing_read_err_deg: float = 0.0 # per-step angle-read error (sonar: AS5600 + slip-ring + latency)
    range_bias_m: float = 0.0
    range_scale: float = 1.0          # sonar: speed-of-sound vs room temperature
    range_noise_m: float = 0.0        # per-step
    range_quant_m: float = 0.0
    dropout: float = 0.0
    ring_min_cm: float = 0.0          # sonar: transducer ringing / dead-zone floor -- readings below this are unreliable
    jitter_still_deg: float = 0.15
    jitter_moving_deg: float = 1.5
    jitter_v_ref: float = 0.2
    freeze_prob: float = 0.0
    phantom_prob: float = 0.0         # P(multipath ghost): no-echo -> fake near reading, or a VALID return reads long
    phantom_cm: tuple = (4.0, 12.0)
    phantom_long: tuple = (1.3, 2.2)  # sonar multipath "reads long": valid range * uniform(*phantom_long)
    misread_prob: float = 0.0         # P(a VALID return reads falsely CLOSE off a reflection) -- lekiwi apply_lidar_misreads
    misread_frac: tuple = (0.1, 0.6)  # ghost range = true range * uniform(*misread_frac)
    specular_dropout: float = 0.0     # sonar: echo glances off a slanted cone
    absorb_dropout: float = 0.0       # kept for API compat (no soft targets on this course)
    dark_dropout: float = 0.0         # lidar: faint dropout off a cone
    # self-occlusion: a FIXED body-frame arc where the sensor sees its own
    # structure (sonar: the AS5600 encoder post; lidar: the LD19 ribbon-exit
    # sector) instead of the room -> no echo. RTSG: src/robot/sensors.py nulls
    # the identical arc on the reported angle. Half-angle is the CAD shadow
    # measured by hardware/verify_fit.py (== hardware/params.SONAR_BLIND_HALF_DEG).
    blind_half_deg: float = 0.0
    blind_center_deg: float = 180.0   # 180 = dead astern (nearest real obstacle farthest there)
    omega_shake: float = 0.15         # rad/s -> m/s equivalence when folding spin into the vibration metric


# --------------------------------------------------------------------------- #
def pick_seed(rng: random.Random, mode: str) -> int:
    """training -> [0, TRAIN_SEED_UPPER); heldout -> [TRAIN_SEED_UPPER, TOTAL_SEEDS)."""
    if mode == "heldout":
        return rng.randrange(TRAIN_SEED_UPPER, TOTAL_SEEDS)
    return rng.randrange(0, TRAIN_SEED_UPPER)


_HERO: CourseLayout | None = None


def hero_layout() -> CourseLayout:
    """The one 12x20 ft physical build -- cached (the seed search is not free)."""
    global _HERO
    if _HERO is None:
        _HERO, _ = build_hero_course()
    return _HERO


@dataclass
class World:
    dyn: Dynamics = field(default_factory=Dynamics)
    sen: SensorModel = field(default_factory=SensorModel)
    rng: random.Random = field(default_factory=random.Random)
    # course selection
    course_mode: str = "random"                 # "random" | "heldout" | "hero"
    course_seed: int | None = None              # explicit seed overrides course_mode
    course_cfg: CourseGeneratorCfg | None = None  # generator override; None => generator defaults
    fixed_layout: "CourseLayout | None" = None   # if set, use THIS layout verbatim (skip the generator)
    # setup tolerance + clutter (per episode, from DR)
    spawn_pos_jitter_m: float = 0.03
    spawn_yaw_jitter_deg: float = 3.0
    cone_pos_jitter_m: float = 0.0             # "didn't put the cone back in exactly the same spot"
    n_clutter: int = 0
    # physical walls/barriers BEHIND the taped footprint (the tape is not an obstacle).
    # {"xmin"|"xmax"|"ymin"|"ymax": setback_m or None}. None on a side => open, sensor
    # sees straight through the tape line there (unknown venue). None dict => all open.
    wall_setback: dict | None = None
    ep_len_s: float = EP_LEN_S

    # runtime state -- TRUE pose (sensor origin, reward, collision, out-of-bounds)
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0
    # ODOMETRY estimate -- what the policy sees in the obs. Open-loop dead-reckon of
    # the raw command, fixed lag, no gain/veer/slip/wheel-clip -- mirrors
    # src/robot/policy_runner (the robot has no wheel encoders). Drifts from truth.
    ox: float = 0.0
    oy: float = 0.0
    oyaw: float = 0.0
    ov: float = 0.0
    ow: float = 0.0
    bearing_deg: float = 0.0
    t: float = 0.0
    hold_steps: int = 0
    _last_reading: tuple = (0.0, BEAM_MAX_M * 100.0)
    _last_hit_name: str = ""
    layout: CourseLayout | None = None
    goal_x: float = 0.0
    goal_y: float = 0.0
    goal_r: float = 0.35
    bounds: tuple = (0.0, 0.0, 0.0, 0.0)        # xmin, xmax, ymin, ymax (taped footprint)
    _wall_bounds: tuple = (0.0, 0.0, 0.0, 0.0)  # physical wall planes = bounds +- per-side wall_setback
    # circle obstacles (cones, scored): centre + radius
    _ccx: object = None
    _ccy: object = None
    _cr: object = None
    _cr2: object = None
    _cones_s: object = None       # [(x, y, r, r*r)]  -- scalar hot-path mirror
    _boxes_s: object = None       # [(x, y, cos(-yaw), sin(-yaw), hx, hy)]
    _min_dc: float = BEAM_MAX_M   # nearest cone footprint clearance this step
    _min_db: float = BEAM_MAX_M   # nearest clutter footprint clearance this step
    # box obstacles (clutter, not scored): centre, cos/sin(-yaw), half-extents
    _bcx: object = None
    _bcy: object = None
    _bc: object = None
    _bs: object = None
    _bhx: object = None
    _bhy: object = None

    # -- setup ---------------------------------------------------------- #
    def reset(self) -> None:
        r = self.rng
        gen_cfg = self.course_cfg or CourseGeneratorCfg()
        if self.fixed_layout is not None:
            self.layout = self.fixed_layout          # caller built it (env: hero + per-episode cone size)
        elif self.course_seed is not None:
            self.layout = generate_course(self.course_seed, gen_cfg)
        elif self.course_mode == "hero":
            self.layout = hero_layout()
        else:
            self.layout = generate_course(pick_seed(r, self.course_mode), gen_cfg)
        L = self.layout

        self.goal_x, self.goal_y, self.goal_r = L.goal_x, L.goal_y, L.goal_radius_m
        self.bounds = (0.0, L.length_m, 0.0, L.width_m)
        sb = self.wall_setback or {}               # physical wall = tape line +- this side's setback
        self._wall_bounds = (
            0.0 - (sb.get("xmin") or 0.0), L.length_m + (sb.get("xmax") or 0.0),
            0.0 - (sb.get("ymin") or 0.0), L.width_m + (sb.get("ymax") or 0.0))

        pj, yj = self.spawn_pos_jitter_m, self.spawn_yaw_jitter_deg
        self.x = L.spawn_x + r.uniform(-pj, pj)
        self.y = L.spawn_y + r.uniform(-pj, pj)
        self.yaw = _wrap(L.spawn_heading_rad + math.radians(r.uniform(-yj, yj)))
        self.v = self.w = 0.0
        # Odom is seeded FULLY BLIND at power-on -- (0,0,0), no known start pose
        # (Change 28's human-supplied heading was reverted, see docs/iteration-history.md
        # "PLAN LOCKED"). env.py runs the startup-spin geometric localiser
        # (src/robot/localize.py) right after reset() and overwrites ox/oy/oyaw
        # with the resolved room pose; policy_runner does the byte-identical thing
        # on the robot. (0,0,0) here == "not yet localised" (matches the standalone
        # obs-parity harness and the robot at power-on). No RNG -> regcap stable.
        self.ox, self.oy, self.oyaw = 0.0, 0.0, 0.0
        self.ov = self.ow = 0.0
        self.bearing_deg = r.uniform(-180.0, 180.0)
        self.t = 0.0
        self.hold_steps = 0
        self._last_reading = (0.0, BEAM_MAX_M * 100.0)

        cj = self.cone_pos_jitter_m
        self._ccx = np.array([c.x + _g(r, cj) for c in L.cones], float)
        self._ccy = np.array([c.y + _g(r, cj) for c in L.cones], float)
        self._cr = np.array([c.radius for c in L.cones], float)
        self._cr2 = self._cr * self._cr           # ray-vs-circle, recomputed every beam otherwise

        bcx, bcy, byaw, bhx, bhy, btall = [], [], [], [], [], []
        xmin, xmax, ymin, ymax = self.bounds
        for i in range(self.n_clutter):
            if i == 0 and r.random() < 0.25:                       # one mean one just inside
                px = r.uniform(xmin + 0.5, xmax - 1.0)
                py = r.uniform(ymin + 0.3, ymax - 0.3)
            else:                                                  # the rest hug the walls / just outside
                edge = r.choice(("n", "s", "e", "w"))
                if edge == "n":   px, py = r.uniform(xmin, xmax), ymax - r.uniform(-0.4, 0.15)
                elif edge == "s": px, py = r.uniform(xmin, xmax), ymin + r.uniform(-0.4, 0.15)
                elif edge == "e": px, py = xmax + r.uniform(-0.15, 0.5), r.uniform(ymin, ymax)
                else:             px, py = xmin + r.uniform(-0.5, 0.15), r.uniform(ymin, ymax)
            bcx.append(px); bcy.append(py); byaw.append(r.uniform(-math.pi, math.pi))
            bhx.append(r.uniform(0.03, 0.20)); bhy.append(r.uniform(0.03, 0.20))
            # garage junk is a mix of heights: below the 95 mm beam it's a physical
            # obstacle the sensor can't see (the robot can still drive into it).
            btall.append(r.uniform(0.02, 0.40) >= SCAN_PLANE_M)
        self._bcx = np.array(bcx); self._bcy = np.array(bcy)
        by = -np.array(byaw) if byaw else np.array([])
        self._bc = np.cos(by); self._bs = np.sin(by)
        self._bhx = np.array(bhx); self._bhy = np.array(bhy)

        # scalar mirrors of the geometry for the per-step hot path -- ray casts and
        # footprint clearance run a plain Python loop over these tuples, which beats
        # numpy dispatch on 14-cone / ~10-box arrays by ~4x (see _cast_cone/_dists).
        # The numpy arrays above stay for the viewers / scene() readers.
        self._cones_s = [(float(cx), float(cy), float(cr), float(cr2))
                         for cx, cy, cr, cr2 in zip(self._ccx, self._ccy, self._cr, self._cr2)]
        self._boxes_s = [(float(cx), float(cy), float(bc), float(bs), float(hx), float(hy), bool(tall))
                         for cx, cy, bc, bs, hx, hy, tall in
                         zip(self._bcx, self._bcy, self._bc, self._bs, self._bhx, self._bhy, btall)]

        self._min_dc, self._min_db = self._dists()

    # -- step --------------------------------------------------------- #
    def step(self, v_cmd: float, w_cmd: float) -> None:
        d = self.dyn
        dt = 1.0 / d.ctrl_hz
        if d.ctrl_hz_jitter:
            dt *= 1.0 + self.rng.uniform(-d.ctrl_hz_jitter, d.ctrl_hz_jitter)
        if self.rng.random() < d.latency_spike_prob:
            dt *= self.rng.uniform(2.0, 4.0)
        dt = min(max(dt, DT_MIN), DT_MAX)          # SAME clamp policy_runner puts on its measured dt
        gain = d.motor_gain * (1.0 - d.gain_sag * min(self.t / self.ep_len_s, 1.0))

        # --- actuation limit: differential wheel mix + per-wheel duty clip, exactly
        #     as src/robot/motors.Drive.velocity does it, then back out the effective
        #     (v, w). A hard forward+turn command loses speed OR turn rate here, the
        #     same way it does on the robot -- independent v/w clipping never did.
        vn = max(0.0, min(V_MAX, v_cmd)) / V_REF
        wn = max(-W_MAX, min(W_MAX, w_cmd)) * (d.wheel_base / 2.0) / V_REF
        lw = max(-1.0, min(1.0, vn - wn))
        rw = max(-1.0, min(1.0, vn + wn))
        db = d.motor_deadband                     # gearbox stiction eats a small PWM duty
        if db:
            if -db < lw < db: lw = 0.0
            if -db < rw < db: rw = 0.0
        v_eff = (lw + rw) / 2.0 * V_REF
        w_eff = (rw - lw) / max(d.wheel_base, 1e-3) * V_REF
        # 2WD + caster: no tyre-scrub loss and no yaw-rate stiction floor
        # (a free-rolling caster doesn't fight a turn the way skid-steer does).

        v_tgt = v_eff * gain
        w_tgt = w_eff * gain * (1.0 - d.friction_slip)
        a = dt / max(d.motor_tau, 1e-3)
        self.v += a * (v_tgt - self.v)
        self.w += a * (w_tgt - self.w)
        yaw = self.yaw + (self.w + d.heading_bias) * dt
        self.x += self.v * math.cos(yaw) * dt
        self.y += self.v * math.sin(yaw) * dt
        self.yaw = _wrap(yaw)

        # --- onboard odometry: raw command, fixed lag, NO gain / veer / slip /
        #     wheel-clip -- byte-for-byte policy_runner's integrator. It advances by
        #     the SAME real elapsed dt as the true physics above (policy_runner
        #     measures the loop time with perf_counter -- there is no privileged
        #     fixed rate). The only thing odometry gets wrong is the model.
        self.ow += (dt / MOTOR_TAU_ODO) * (max(-W_MAX, min(W_MAX, w_cmd)) - self.ow)  # kept: telemetry only
        # (Change 35) ONBOARD ODOMETRY from the IMU + wheel encoders, not the
        # drivetrain command model. HEADING integrates the measured yaw rate
        # (gyro: scale + bias + noise); SPEED is the measured wheel rotation
        # (encoders: scale + noise). In pinned mode all error terms are 0 and
        # self.w/self.v are the true achieved rates -> the standalone
        # policy_runner-style integrator in check_obs_parity reads the same.
        gyro_w = self.w * d.gyro_scale + d.gyro_bias
        if d.gyro_noise:
            gyro_w += self.rng.gauss(0.0, d.gyro_noise)
        self.ov = self.v * d.enc_scale + (self.rng.gauss(0.0, d.enc_noise) if d.enc_noise else 0.0)
        self.oyaw = _wrap(self.oyaw + gyro_w * dt)
        self.ox += self.ov * math.cos(self.oyaw) * dt
        self.oy += self.ov * math.sin(self.oyaw) * dt

        self.t += dt
        adv = self.sen.sweep_dps * dt
        if self.sen.sweep_wobble:
            adv *= 1.0 + self.rng.uniform(-self.sen.sweep_wobble, self.sen.sweep_wobble)
        self.bearing_deg = (self.bearing_deg + adv + 180.0) % 360.0 - 180.0
        self._min_dc, self._min_db = self._dists()
        # hold counter: +1 in the zone, -1 out (not snap-to-0) so drivetrain jitter /
        # odometry wobble at the zone edge can't keep resetting a robot that IS parked
        self.hold_steps = (self.hold_steps + 1 if self.in_goal()
                           else max(0, self.hold_steps - 1))

    # -- range beam ------------------------------------------------- #
    def beam_reading(self) -> tuple[float, float]:
        s = self.sen
        # vibration metric folds spin into linear speed (lekiwi _pure_math.speed_metric)
        shake = abs(self.v) + s.omega_shake * abs(self.w)
        speed_frac = min(shake / max(s.jitter_v_ref, 1e-3), 1.5)
        jit = s.jitter_still_deg + (s.jitter_moving_deg - s.jitter_still_deg) * speed_frac
        bearing = (self.bearing_deg + s.bearing_bias_deg
                   + _g(self.rng, jit) + _g(self.rng, s.bearing_read_err_deg))
        sox, soy = self._scan_origin(bearing)
        rng_m = self._cast_cone(sox, soy, bearing, s.beam_half_deg)
        # self-occlusion: a fixed body-frame arc where the sensor sees its own
        # support structure -> no echo (RTSG: identical null in src/robot/sensors.py)
        if s.blind_half_deg and abs(((bearing - s.blind_center_deg + 180.0) % 360.0)
                                    - 180.0) <= s.blind_half_deg:
            rng_m = BEAM_MAX_M
        hit = self._last_hit_name
        if s.kind == "lidar" and hit == "cone" and self.rng.random() < s.dark_dropout:
            rng_m = BEAM_MAX_M
        if self.rng.random() < s.dropout:
            rng_m = BEAM_MAX_M
        if rng_m < BEAM_MAX_M:
            # multipath off a reflective surface -> a real return reads falsely CLOSE...
            if s.misread_prob and self.rng.random() < s.misread_prob:
                rng_m = max(0.02, rng_m * self.rng.uniform(*s.misread_frac))
            # ...or (sonar) a real return reads LONG off an oblique bounce
            elif s.phantom_prob and self.rng.random() < s.phantom_prob:
                rng_m *= self.rng.uniform(*s.phantom_long)
            rng_m = max(0.02, (rng_m * s.range_scale) + s.range_bias_m
                        + _g(self.rng, s.range_noise_m))
            if s.ring_min_cm and rng_m * 100.0 < s.ring_min_cm:   # transducer dead-zone: unreliable
                rng_m = BEAM_MAX_M if self.rng.random() < 0.5 else s.ring_min_cm / 100.0
            if s.range_quant_m:
                rng_m = round(rng_m / s.range_quant_m) * s.range_quant_m
        elif self.rng.random() < s.phantom_prob:
            rng_m = self.rng.uniform(*s.phantom_cm) / 100.0
        if rng_m > s.max_range_m:                # past this sensor's physical reach -> no echo
            rng_m = BEAM_MAX_M
        out = (bearing, min(rng_m, BEAM_MAX_M) * 100.0)
        self._last_reading = out
        return out

    def _scan_origin(self, bearing_deg: float) -> tuple[float, float]:
        """World point the beam leaves from: LiDAR mast / sonar turret is fwd_offset_m
        ahead of the robot centre, and the spinning sonar head orbits arm_m further
        out along the beam it is currently on."""
        s = self.sen
        sox = self.x + s.fwd_offset_m * math.cos(self.yaw)
        soy = self.y + s.fwd_offset_m * math.sin(self.yaw)
        if s.arm_m:
            wa = self.yaw + math.radians(bearing_deg)
            sox += s.arm_m * math.cos(wa)
            soy += s.arm_m * math.sin(wa)
        return sox, soy

    def _cast_cone(self, ox: float, oy: float, bearing_deg: float, half_deg: float) -> float:
        # closed-form ray/circle + ray/AABB, scalar loop (14 cones / ~10 boxes is
        # far too few for numpy to pay off). Ray starts at the SCAN origin (ox, oy),
        # not the robot centre -- see beam_reading.
        # a fan of rays across the beam width, nearest hit wins -- mirrors the real
        # sensors, which report the closest return anywhere in the cone (LiDAR
        # sample() takes the min over +-4 deg; the sonar is a wide physical cone).
        # ~3.5 deg between rays: 3 rays for the LiDAR fan, 9 across a 14 deg sonar half.
        if half_deg <= 0.6:
            offs = (0.0,)
        else:
            n = max(1, int(half_deg / 3.5 + 0.999))
            offs = tuple(half_deg * k / n for k in range(-n, n + 1))
        best = BEAM_MAX_M
        self._last_hit_name = ""
        x0, y0, yaw = ox, oy, self.yaw
        cones, boxes, wall_sb = self._cones_s, self._boxes_s, self.wall_setback
        rad, cos, sin, sqrt = math.radians, math.cos, math.sin, math.sqrt
        INF = math.inf
        for off in offs:
            ang = yaw + rad(bearing_deg + off)
            dx, dy = cos(ang), sin(ang)

            for cx, cy, _cr, cr2 in cones:                       # ray vs cone circles
                ox = x0 - cx; oy = y0 - cy
                b = ox * dx + oy * dy
                disc = b * b - (ox * ox + oy * oy - cr2)
                if disc < 0.0:
                    continue
                sq = sqrt(disc)
                t = -b - sq
                if t <= 1e-6:
                    t = -b + sq
                    if t <= 1e-6:
                        continue
                if t < best:
                    best, self._last_hit_name = t, "cone"

            for bx, by, bc, bs, bhx, bhy, tall in boxes:         # ray vs clutter AABBs (box frame)
                if not tall:                                     # shorter than the beam -> unseen
                    continue
                lx = x0 - bx; ly = y0 - by
                rx = lx * bc - ly * bs
                ry = lx * bs + ly * bc
                rdx = dx * bc - dy * bs
                rdy = dx * bs + dy * bc
                if rdx != 0.0:
                    a1 = (-bhx - rx) / rdx; a2 = (bhx - rx) / rdx
                    lox = a1 if a1 < a2 else a2
                    hix = a1 if a1 > a2 else a2
                else:                                            # ray parallel to the x-slab
                    lox, hix = (-INF, INF) if -bhx <= rx <= bhx else (INF, -INF)
                if rdy != 0.0:
                    a1 = (-bhy - ry) / rdy; a2 = (bhy - ry) / rdy
                    loy = a1 if a1 < a2 else a2
                    hiy = a1 if a1 > a2 else a2
                else:
                    loy, hiy = (-INF, INF) if -bhy <= ry <= bhy else (INF, -INF)
                tmin = lox if lox > loy else loy
                tmax = hix if hix < hiy else hiy
                thr = tmin if tmin > 0.0 else 0.0
                if tmax >= thr and tmin < BEAM_MAX_M:
                    hb = tmin if tmin > 0.0 else tmax
                    if hb < best:
                        best, self._last_hit_name = hb, "clutter"

            if wall_sb:
                wall = _ray_walls(x0, y0, dx, dy, self.bounds, wall_sb)
                if wall is not None and wall < best:
                    best, self._last_hit_name = wall, "wall"
        return best

    # -- outcomes ------------------------------------------------- #
    def _dists(self) -> tuple[float, float]:
        """Nearest signed clearance of the PHYSICAL chassis to (cones, clutter);
        <=0 means contact. Cones use the true footprint -- the deck + 4 wheel
        rects (ROBOT_RECTS), min clearance over all five -- because the real
        collision is the actual body/wheel touching a cone (video-scored) and this
        robot is an I-beam, not a slab. Clutter uses the bounding circle (n=0
        anyway). Returns the two minima."""
        x0, y0 = self.x, self.y
        hyp = math.hypot
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        md = BEAM_MAX_M
        for cx, cy, cr, _cr2 in self._cones_s:
            dx = cx - x0; dy = cy - y0
            bx = dx * c + dy * s                   # cone centre in the body frame
            by = -dx * s + dy * c
            for rcx, rcy, rhx, rhy in ROBOT_RECTS:
                lx = abs(bx - rcx) - rhx           # outside this rect, fore-aft
                ly = abs(by - rcy) - rhy           # outside this rect, lateral
                inside = lx if lx > ly else ly
                if inside > 0.0:
                    inside = 0.0
                d = hyp(lx if lx > 0.0 else 0.0, ly if ly > 0.0 else 0.0) + inside - cr
                if d < md:
                    md = d
        RB = ROBOT_BND_R
        mdb = BEAM_MAX_M
        for bx, by, bc, bs, bhx, bhy, _tall in self._boxes_s:
            lx = x0 - bx; ly = y0 - by
            rx = abs(lx * bc - ly * bs); ry = abs(lx * bs + ly * bc)
            qx = rx - bhx; qy = ry - bhy
            inside = qx if qx > qy else qy
            if inside > 0.0:
                inside = 0.0
            d = hyp(qx if qx > 0.0 else 0.0, qy if qy > 0.0 else 0.0) + inside - RB
            if d < mdb:
                mdb = d
        return md, mdb

    def goal_dist(self) -> float:
        return math.hypot(self.x - self.goal_x, self.y - self.goal_y)

    def in_goal(self) -> bool:
        # whole chassis rectangle inside the goal disc -- same footprint the viewer
        # draws and collisions use, so "looks parked in the zone" == success
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        gx, gy, gr2 = self.goal_x, self.goal_y, self.goal_r * self.goal_r
        for dx, dy in ((ROBOT_HALF_L, ROBOT_HALF_W), (ROBOT_HALF_L, -ROBOT_HALF_W),
                       (-ROBOT_HALF_L, -ROBOT_HALF_W), (-ROBOT_HALF_L, ROBOT_HALF_W)):
            px = self.x + dx * c - dy * s
            py = self.y + dx * s + dy * c
            if (px - gx) ** 2 + (py - gy) ** 2 > gr2:
                return False
        return True

    def min_clearance_m(self) -> float:
        return self._min_dc if self._min_dc > 0.0 else 0.0

    def collided(self) -> bool:
        return self._min_dc <= 0.0 or self._min_db <= 0.0

    def out_of_bounds(self) -> bool:
        """The chassis RECTANGLE (not just the centre point) touching a perimeter
        wall -- the sealed coroplast box has a wall on all four sides, at
        wall_setback out from the taped footprint. Scored like a cone contact:
        fail + reset + penalty."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ext_x = abs(ROBOT_HALF_L * c) + abs(ROBOT_HALF_W * s)   # rect's world-x half-extent
        ext_y = abs(ROBOT_HALF_L * s) + abs(ROBOT_HALF_W * c)   # rect's world-y half-extent
        xmin, xmax, ymin, ymax = self._wall_bounds
        return (self.x - ext_x <= xmin or self.x + ext_x >= xmax
                or self.y - ext_y <= ymin or self.y + ext_y >= ymax)

    def succeeded(self, hold_required: int) -> bool:
        return self.hold_steps >= hold_required


# --------------------------------------------------------------------------- #
def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _g(rng: random.Random, sigma: float) -> float:
    return rng.gauss(0.0, sigma) if sigma and sigma > 0 else 0.0


def _ray_walls(px, py, dx, dy, bounds, setback):
    """Nearest hit on whichever footprint sides actually have a physical wall
    behind them (setback[side] is a metre gap, or None for an open side)."""
    xmin, xmax, ymin, ymax = bounds
    planes = (
        ("xmin", dx, px, xmin - (setback.get("xmin") or 0.0)),
        ("xmax", dx, px, xmax + (setback.get("xmax") or 0.0)),
        ("ymin", dy, py, ymin - (setback.get("ymin") or 0.0)),
        ("ymax", dy, py, ymax + (setback.get("ymax") or 0.0)),
    )
    best = None
    for side, dd, o, lim in planes:
        if setback.get(side) is None or abs(dd) < 1e-9:
            continue
        t = (lim - o) / dd
        if t > 1e-6 and (best is None or t < best):
            best = t
    return best
