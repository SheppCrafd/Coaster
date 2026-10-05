"""
world2d.py  --  a fast 2-D simulator of this robot, its sensors, and the course.

  * course        the hero layout (sim/course_generator.py, seed 0, rounded to
                  inches -- the physical build), or generate_course(seed) for the
                  heldout stress test. Cones are the printed frustum (101.6 mm
                  base, 30 mm top, 228.6 mm tall) inside a walled rectangle.
  * spawn         anywhere by the placement rule in docs/procedure.md, any heading.
  * outcomes      any part of the robot's outline (src/robot/footprint.py)
                  touching a cone or wall = fail; the whole outline inside the
                  goal disc for HOLD_S = success; EP_LEN_S = timeout.
  * sensors       the LiDAR sees each cone at its radius at the beam's height; the
                  ultrasonic hears the nearest surface point inside its beam;
                  both sensors spin about the same axis as on the robot and carry
                  the CAD-measured self-occlusion slice.
  * odometry      gyro and wheel encoders at their real resolution.

On top of that sits the per-episode and per-step randomisation (mapped in env.py
from sim/domain_randomization.py): dynamics (wheel-base, motor gain and lag,
heading veer, slip, control-rate jitter, latency spikes, battery sag) and sensor
effects (mount bias, range noise, dropout, speed-scaled angular jitter,
quantisation, multipath, faint LiDAR returns).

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
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "robot"))
import footprint                                                 # noqa: E402  (shared sim+robot)
from sensor_timing import (                                      # noqa: E402  (shared sim+robot)
    SPEED_OF_SOUND_MPS, SONAR_PING_PERIOD_S, SONAR_MAX_DISTANCE_M, SONAR_NO_ECHO_PULSE_S,
    SONAR_TRIGGER_S, LD19_SCAN_HZ, LD19_MAX_AGE_S, LD19_WINDOW_DEG)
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

# The robot's plan-view outline -- deck, drive wheels, caster, and the ultrasonic
# head's swept circle when fitted -- is footprint.py in src/robot, the same module
# the robot's own course.py and navigator.py use, so a contact here is a contact there.
# Cones taper: the printed course cone is 101.6 mm across at the floor and 30 mm at
# the top (hardware/params CONE_BASE_D / CONE_TOP_D), so at the 95 mm sensor plane
# the sensors see a narrower circle than the base the robot can bump. "cone" and
# "pylon" shapes are modelled as that frustum; "barrel" as a straight cylinder.
CONE_TOP_RATIO = 30.0 / 101.6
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
    # IMU (MPU-6050 gyro): onboard heading integrates the MEASURED yaw rate,
    # not the drivetrain model. A MEMS gyro after
    # a power-on bias calibration holds ~1-3 deg over an 18 s traverse vs the
    # model's ~20-30 deg -- the drift that broke every blind pose-follower.
    gyro_scale: float = 1.0          # rate scale-factor error (~1%)
    gyro_bias: float = 0.0           # rad/s residual bias after startup calibration
    gyro_noise: float = 0.0          # rad/s white noise (per step)
    # WHEEL ENCODERS -- the IMU's partner. Onboard forward speed
    # comes from the measured wheel rotation, not the drivetrain command model, so
    # dead-reckoned position drifts ~1-2% of path length (~0.1 m over 5 m) instead
    # of the model's ~0.5-1 m. Standard differential-drive odometry.
    enc_scale: float = 1.0           # wheel-odometry scale error (radius / gearing, ~1-2%)
    enc_noise: float = 0.0           # m/s white noise (per step)
    # the encoders report whole counts, and the gyro whole LSBs through a low-pass
    # filter -- the robot's odometry.py sees exactly these, so the sim does too
    enc_m_per_count: float = 0.0     # wheel travel per count (0 = continuous); = odometry._WHEEL_M_PER_COUNT
    gyro_lsb_dps: float = 0.0        # MPU-6050 counts per deg/s (131 at +-250 dps; 0 = continuous)
    gyro_dlpf_hz: float = 0.0        # MPU-6050 digital low-pass corner (44 Hz at DLPF_CFG 3; 0 = off)


@dataclass
class SensorModel:
    kind: str = "lidar"
    sweep_dps: float = 450.0
    scan_hz: float = LD19_SCAN_HZ     # lidar only: the LD19 head's rotation rate (sets sample age)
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
    # structure (sonar: the AS5600 encoder gantry; lidar: the LD19 ribbon-exit
    # sector) instead of the room -> no echo. RTSG: src/robot/sensors.py nulls
    # the identical arc on the reported angle. Half-angle is the CAD shadow
    # measured by hardware/verify_fit.py (== hardware/params.SONAR_BLIND_HALF_DEG).
    blind_half_deg: float = 0.0
    blind_center_deg: float = 180.0   # 180 = dead astern (nearest real obstacle farthest there)
    omega_shake: float = 0.15         # rad/s -> m/s equivalence when folding spin into the vibration metric
    beam_z_m: float = SCAN_PLANE_M    # height of the beam origin above the floor (print + assembly tolerance)
    pitch_deg: float = 0.0            # lidar: scan-plane tilt (mast not perfectly level); + = beam rises with range


# --------------------------------------------------------------------------- #
def pick_seed(rng: random.Random, mode: str) -> int:
    """random -> [0, TRAIN_SEED_UPPER); heldout -> [TRAIN_SEED_UPPER, TOTAL_SEEDS)."""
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


_WHEEL_SLICES = tuple((i + 0.5) / 12 * 2.0 * footprint.WHEEL_RADIUS for i in range(12))


def _cone_clearance(bx: float, by: float, r0: float, r1: float, h: float, kind: str) -> float:
    """Signed clearance (<= 0 = contact) between the robot and one tapered cone whose
    axis is at body-frame (bx, by). Every part meets the cone at its own height: each
    outline box and the caster's swivel circle at its lowest point (a cone is widest at
    the floor), each drive wheel slice by slice around its circular side profile, and
    the ultrasonic head's swept circle at the head's lowest point."""
    hyp = math.hypot
    k = (r1 - r0) / h

    def rect(rcx, rcy, rhx, rhy, cr):
        lx = abs(bx - rcx) - rhx
        ly = abs(by - rcy) - rhy
        inside = lx if lx > ly else ly
        if inside > 0.0:
            inside = 0.0
        return hyp(lx if lx > 0.0 else 0.0, ly if ly > 0.0 else 0.0) + inside - cr

    best = math.inf
    for rcx, rcy, rhx, rhy, z0 in footprint.BOXES:
        if z0 < h:
            best = min(best, rect(rcx, rcy, rhx, rhy, r0 + k * z0))
    R = footprint.WHEEL_RADIUS
    for rcx, rcy, _rhx, rhy in footprint.WHEELS:
        for z in _WHEEL_SLICES:
            if z >= h:
                continue
            hx = math.sqrt(max(R * R - (z - R) ** 2, 0.0))
            best = min(best, rect(rcx, rcy, hx, rhy, r0 + k * z))
    for ccx, ccy, cr, z0 in footprint.circles_z(kind):
        if z0 < h:
            best = min(best, hyp(bx - ccx, by - ccy) - cr - (r0 + k * z0))
    return best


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
    # ODOMETRY estimate -- the robot's own dead-reckoned pose (gyro + encoders, see
    # step()), as src/robot/policy_runner integrates it. Drifts from truth.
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
    # sensor timing (src/robot/sensor_timing.py): recent true poses for the LD19's
    # stored returns, and the HC-SR04's background ping cycle
    _hist: list = field(default_factory=list)   # [(t, x, y, yaw)], newest last
    _lidar_phase_deg: float = 0.0               # LD19 head angle (robot frame) at t = 0
    _ping_next_t: float = 0.0                   # when the next ping fires
    _ping_pending: object = None                # (t_done, range_cm, bearing) of the ping in flight
    _ping_cm: object = None                     # latest finished ping (None before the first)
    _ping_bearing: float = 0.0                  # the rotor bearing when that ping was fired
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
    _cones_s: object = None       # [(x, y, r_base, r_base^2, r_top, height)] -- scalar hot-path mirror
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
        # (an operator-supplied heading was tried and reverted, see
        # docs/iteration-history.md). The startup-spin geometric localiser
        # (src/robot/localize.py) right after reset() and overwrites ox/oy/oyaw
        # with the resolved room pose; policy_runner does the same on the robot.
        # (0,0,0) here == "not yet localised", as on the robot at power-on.
        self.ox, self.oy, self.oyaw = 0.0, 0.0, 0.0
        self.ov = self.ow = 0.0
        self.bearing_deg = r.uniform(-180.0, 180.0)
        self.t = 0.0
        self.hold_steps = 0
        self._last_reading = (0.0, BEAM_MAX_M * 100.0)
        self._hist = [(0.0, self.x, self.y, self.yaw)]
        self._lidar_phase_deg = r.uniform(-180.0, 180.0)
        self._ping_next_t = r.uniform(0.0, SONAR_PING_PERIOD_S)   # the ping thread runs from power-on
        self._ping_pending = None
        self._ping_cm = None
        self._ping_bearing = 0.0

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
        self._cones_s = [(float(cx), float(cy), float(cr), float(cr2),
                          float(cr) * (CONE_TOP_RATIO if c.shape in ("cone", "pylon") else 1.0),
                          float(c.height))
                         for cx, cy, cr, cr2, c in zip(self._ccx, self._ccy, self._cr, self._cr2, L.cones)]
        # odometry sensor state (whole encoder counts, filtered gyro)
        self._enc_sl = self._enc_sr = 0.0
        self._enc_cl = self._enc_cr = 0
        self._gyro_f = 0.0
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
        #     measures the loop time with perf_counter; neither assumes a fixed
        #     rate).
        self.ow += (dt / MOTOR_TAU_ODO) * (max(-W_MAX, min(W_MAX, w_cmd)) - self.ow)  # kept: telemetry only
        # ONBOARD ODOMETRY from the IMU + wheel encoders, not the drivetrain
        # command model. HEADING integrates the measured yaw rate (gyro: scale +
        # bias + noise, then the chip's filter and 16-bit output); SPEED is the
        # measured wheel rotation in whole encoder counts (plus scale + noise).
        gyro_w = self.w * d.gyro_scale + d.gyro_bias
        if d.gyro_noise:
            gyro_w += self.rng.gauss(0.0, d.gyro_noise)
        if d.gyro_dlpf_hz:                          # on-chip low-pass, first order
            tau = 1.0 / (2.0 * math.pi * d.gyro_dlpf_hz)
            self._gyro_f += (dt / (tau + dt)) * (gyro_w - self._gyro_f)
            gyro_w = self._gyro_f
        if d.gyro_lsb_dps:                          # int16 output: whole LSBs, saturating
            raw = round(math.degrees(gyro_w) * d.gyro_lsb_dps)
            raw = -32768 if raw < -32768 else (32767 if raw > 32767 else raw)
            gyro_w = math.radians(raw / d.gyro_lsb_dps)
        if d.enc_m_per_count:                       # whole counts per wheel, as odometry.update sees them
            half_b = d.wheel_base / 2.0
            self._enc_sl += (self.v - self.w * half_b) * d.enc_scale * dt
            self._enc_sr += (self.v + self.w * half_b) * d.enc_scale * dt
            cl = math.floor(self._enc_sl / d.enc_m_per_count)
            cr = math.floor(self._enc_sr / d.enc_m_per_count)
            dl, dr = cl - self._enc_cl, cr - self._enc_cr
            self._enc_cl, self._enc_cr = cl, cr
            self.ov = 0.5 * (dl + dr) * d.enc_m_per_count / max(dt, 1e-4)
        else:
            self.ov = self.v * d.enc_scale
        if d.enc_noise:
            self.ov += self.rng.gauss(0.0, d.enc_noise)
        self.oyaw = _wrap(self.oyaw + gyro_w * dt)
        self.ox += self.ov * math.cos(self.oyaw) * dt
        self.oy += self.ov * math.sin(self.oyaw) * dt

        self.t += dt
        adv = self.sen.sweep_dps * dt
        if self.sen.sweep_wobble:
            adv *= 1.0 + self.rng.uniform(-self.sen.sweep_wobble, self.sen.sweep_wobble)
        self.bearing_deg = (self.bearing_deg + adv + 180.0) % 360.0 - 180.0
        self._hist.append((self.t, self.x, self.y, self.yaw))
        while len(self._hist) > 2 and self._hist[1][0] < self.t - LD19_MAX_AGE_S - 0.05:
            self._hist.pop(0)
        if self.sen.kind == "sonar":
            self._ping_cycle()
        self._min_dc, self._min_db = self._dists()
        # hold counter: +1 in the zone, -1 out (not snap-to-0) so drivetrain jitter /
        # odometry wobble at the zone edge can't keep resetting a robot that IS parked
        self.hold_steps = (self.hold_steps + 1 if self.in_goal()
                           else max(0, self.hold_steps - 1))

    # -- range beam ------------------------------------------------- #
    def _noisy_bearing(self) -> float:
        """The sensor's reported bearing now: sweep position + mount bias + vibration
        jitter + angle-read error."""
        s = self.sen
        # vibration metric folds spin into linear speed (lekiwi _pure_math.speed_metric)
        shake = abs(self.v) + s.omega_shake * abs(self.w)
        speed_frac = min(shake / max(s.jitter_v_ref, 1e-3), 1.5)
        jit = s.jitter_still_deg + (s.jitter_moving_deg - s.jitter_still_deg) * speed_frac
        return (self.bearing_deg + s.bearing_bias_deg
                + _g(self.rng, jit) + _g(self.rng, s.bearing_read_err_deg))

    def _blind(self, bearing: float) -> bool:
        s = self.sen
        return bool(s.blind_half_deg) and abs(((bearing - s.blind_center_deg + 180.0) % 360.0)
                                              - 180.0) <= s.blind_half_deg

    def beam_reading(self) -> tuple[float, float]:
        """One (bearing_deg, range_cm) sample, delivered the way the robot's sensor
        driver delivers it (src/robot/sensors.py read_stream; timing in
        src/robot/sensor_timing.py)."""
        if self.sen.kind == "sonar":
            # the latest FINISHED ping, with the rotor angle read when it was fired
            if self._ping_cm is None:
                bearing, r_cm = self._noisy_bearing(), BEAM_MAX_M * 100.0
            else:
                bearing, r_cm = self._ping_bearing, self._ping_cm
            if self._blind(bearing) or not (2.0 < r_cm < SONAR_MAX_DISTANCE_M * 100.0 - 5.0):
                r_cm = BEAM_MAX_M * 100.0
        else:
            # LD19: nearest stored return within +-LD19_WINDOW_DEG whole-degree slots,
            # each the newest valid return the turning head captured there, at the
            # robot pose and heading of that moment
            bearing = self._noisy_bearing()
            r_cm = BEAM_MAX_M * 100.0
            if not self._blind(bearing):
                b0 = int(round(bearing))
                for d in range(-LD19_WINDOW_DEG, LD19_WINDOW_DEG + 1):
                    v = self._ld19_slot((b0 + d + 180) % 360 - 180)
                    if v < r_cm:
                        r_cm = v
        out = (bearing, r_cm)
        self._last_reading = out
        return out

    def _pose_at(self, t: float) -> tuple[float, float, float]:
        """True pose at time t (the newest recorded pose at or before t)."""
        h = self._hist
        for k in range(len(h) - 1, -1, -1):
            if h[k][0] <= t + 1e-9:
                return h[k][1], h[k][2], h[k][3]
        return h[0][1], h[0][2], h[0][3]

    def _ld19_slot(self, key_deg: int) -> float:
        """lidar_ld19 cloud slot `key_deg` as sample() sees it now: the newest pass of
        the head over that bearing that gave a valid return, no older than
        LD19_MAX_AGE_S. The head turns clockwise (decreasing robot-frame bearing)."""
        hz = self.sen.scan_hz
        period = 1.0 / hz
        head = self._lidar_phase_deg - 360.0 * hz * self.t
        age = ((key_deg - head) % 360.0) / (360.0 * hz)
        while age < LD19_MAX_AGE_S:
            x, y, yaw = self._pose_at(self.t - age)
            r_m = self._echo_m(float(key_deg), 0.0, x, y, yaw)
            if r_m < BEAM_MAX_M:
                return r_m * 100.0
            age += period
        return BEAM_MAX_M * 100.0

    def _ping_cycle(self) -> None:
        """sensors.UltrasonicSensor's ping thread: wait, read the angle, ping, wait for the echo."""
        if self._ping_pending is not None and self.t >= self._ping_pending[0]:
            t_done, self._ping_cm, self._ping_bearing, t_fire = self._ping_pending
            self._ping_pending = None
            self._ping_next_t = max(t_done, t_fire + SONAR_PING_PERIOD_S)   # as the robot's loop
        if self._ping_pending is None and self.t >= self._ping_next_t:
            bearing = self._noisy_bearing()
            r_m = BEAM_MAX_M if self._blind(bearing) else self._echo_m(
                bearing, self.sen.beam_half_deg, self.x, self.y, self.yaw)
            if r_m < SONAR_MAX_DISTANCE_M:
                pulse = 2.0 * r_m / SPEED_OF_SOUND_MPS
                r_cm = r_m * 100.0
            else:                                   # no echo: the pulse times out; reads max
                pulse = SONAR_NO_ECHO_PULSE_S
                r_cm = SONAR_MAX_DISTANCE_M * 100.0
            self._ping_pending = (self.t + SONAR_TRIGGER_S + pulse, r_cm, bearing, self.t)

    def _echo_m(self, bearing: float, half_deg: float, x: float, y: float, yaw: float) -> float:
        """Range (m) of one echo along robot-frame `bearing` from pose (x, y, yaw), with
        every per-reading sensor effect; BEAM_MAX_M = no echo."""
        s = self.sen
        sox, soy = self._scan_origin(bearing, x, y, yaw)
        rng_m = self._cast_cone(sox, soy, bearing, half_deg, yaw)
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
        return min(rng_m, BEAM_MAX_M)

    def _scan_origin(self, bearing_deg: float, x: float = None, y: float = None,
                     yaw: float = None) -> tuple[float, float]:
        """World point the beam leaves from: LiDAR mast / sonar turret is fwd_offset_m
        ahead of the robot centre, and the spinning sonar head orbits arm_m further
        out along the beam it is currently on. Defaults to the current pose."""
        s = self.sen
        x = self.x if x is None else x
        y = self.y if y is None else y
        yaw = self.yaw if yaw is None else yaw
        sox = x + s.fwd_offset_m * math.cos(yaw)
        soy = y + s.fwd_offset_m * math.sin(yaw)
        if s.arm_m:
            wa = yaw + math.radians(bearing_deg)
            sox += s.arm_m * math.cos(wa)
            soy += s.arm_m * math.sin(wa)
        return sox, soy

    def _cast_cone(self, ox: float, oy: float, bearing_deg: float, half_deg: float,
                   yaw: float = None) -> float:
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
        x0, y0 = ox, oy
        yaw = self.yaw if yaw is None else yaw
        cones, boxes, wall_sb = self._cones_s, self._boxes_s, self.wall_setback
        rad, cos, sin, sqrt = math.radians, math.cos, math.sin, math.sqrt
        INF = math.inf
        zs = self.sen.beam_z_m
        sonar = self.sen.kind == "sonar"
        tan_pitch = math.tan(rad(self.sen.pitch_deg))
        tan_half = math.tan(rad(half_deg))
        # Each cone is a frustum, so the circle a beam meets depends on height.
        #  LiDAR: a pencil beam, diffuse return -> the cone's radius at the beam's
        #   own height where it arrives (the scan plane tilts by pitch_deg).
        #  Sonar: a smooth conical beam; the first echo is the nearest point of the
        #   cone surface inside the beam, which on a smooth surface is also the
        #   mirror-reflection point. The ray then meets the circle whose radius
        #   makes its horizontal range equal that slant range.
        eff = []
        for cx, cy, r0, _r02, r1, h in cones:
            if zs >= h:
                eff.append(-1.0)
                continue
            k = (r1 - r0) / h                                    # dr/dz (<= 0)
            if not sonar:
                eff.append(r0 + k * zs)
                continue
            D = sqrt((x0 - cx) ** 2 + (y0 - cy) ** 2)
            L = sqrt(h * h + (r0 - r1) ** 2)
            dist = ((D - r0) * h + zs * (r0 - r1)) / L           # distance to the slant line
            zf = zs - dist * (r0 - r1) / L                       # height of its foot
            if zf < 0.0:
                pz, pr = 0.0, r0
            elif zf > h:
                pz, pr = h, r1
            else:
                pz, pr = zf, r0 + k * zf
            gap = D - pr
            if gap <= 1e-6:
                eff.append(-1.0)
                continue
            if (zs - pz) > gap * tan_half:                       # nearest point is below the beam
                sh = (D - r0 - k * zs) / (1.0 - k * tan_half)    # where the beam's lower edge meets it
                slant = sh / math.cos(rad(half_deg))
            else:
                slant = sqrt(gap * gap + (zs - pz) ** 2)
            eff.append(D - slant)
        for off in offs:
            ang = yaw + rad(bearing_deg + off)
            dx, dy = cos(ang), sin(ang)

            for (cx, cy, r0, _r02, r1, h), re in zip(cones, eff):   # ray vs cone
                if re <= 0.0:
                    continue
                ox = x0 - cx; oy = y0 - cy
                b = ox * dx + oy * dy
                disc = b * b - (ox * ox + oy * oy - re * re)
                if disc < 0.0:
                    continue
                sq = sqrt(disc)
                t = -b - sq
                if t <= 1e-6:
                    t = -b + sq
                    if t <= 1e-6:
                        continue
                if not sonar and tan_pitch:                     # tilted plane: re-meet at arrival height
                    za = zs + t * tan_pitch
                    if za <= 0.0 or za >= h:
                        continue
                    ra = r0 + (r1 - r0) / h * za
                    disc = b * b - (ox * ox + oy * oy - ra * ra)
                    if disc < 0.0:
                        continue
                    t = -b - sqrt(disc)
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
        """Nearest signed clearance of the robot outline (footprint.py) to
        (cones, clutter); <= 0 means contact. Cones are tested against the full
        outline -- deck, wheels, caster, and the ultrasonic head's swept circle
        when fitted -- because the real collision is whatever part touches the
        cone (video-scored). Clutter uses the outline's bounding circle (n = 0 on
        the hero course). Returns the two minima."""
        x0, y0 = self.x, self.y
        hyp = math.hypot
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        kind = self.sen.kind
        md = BEAM_MAX_M
        for cx, cy, r0, _r02, r1, h in self._cones_s:
            dx = cx - x0; dy = cy - y0
            d = _cone_clearance(dx * c + dy * s, -dx * s + dy * c, r0, r1, h, kind)
            if d < md:
                md = d
        RB = footprint.bounding_radius(kind)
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
        # whole robot outline inside the goal disc -- the same footprint.inside_disc
        # the robot's course.in_goal calls, so "looks parked in the zone" == success
        return footprint.inside_disc(self.x, self.y, self.yaw, self.sen.kind,
                                     self.goal_x, self.goal_y, self.goal_r)

    def min_clearance_m(self) -> float:
        return self._min_dc if self._min_dc > 0.0 else 0.0

    def collided(self) -> bool:
        return self._min_dc <= 0.0 or self._min_db <= 0.0

    def out_of_bounds(self) -> bool:
        """The robot outline touching a perimeter wall (the sealed arena has a
        wall on all four sides, at wall_setback out from the taped footprint).
        Scored like a cone contact: fail + reset + penalty."""
        xmin, xmax, ymin, ymax = footprint.world_extent(self.x, self.y, self.yaw, self.sen.kind)
        wxmin, wxmax, wymin, wymax = self._wall_bounds
        return xmin <= wxmin or xmax >= wxmax or ymin <= wymin or ymax >= wymax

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
