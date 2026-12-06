"""
world2d.py  --  a fast 2-D simulation of this robot, its sensors, and the course.

  * The course.   The standard layout (sim/course_generator.py, seed 0, rounded to whole
                  inches, which is the physical build). For the unseen-layout stress test,
                  generate_course(seed) makes other layouts. The cones are the printed
                  tapered shape (101.6 mm across the base, 30 mm across the top, 228.6 mm
                  tall) inside a walled rectangle.
  * The start.    Anywhere that follows the rule in docs/procedure.md, facing any direction.
  * The outcomes. Any part of the robot's outline (src/robot/footprint.py) touching a cone or
                  a wall is a failure. The whole outline staying inside the target circle for
                  HOLD_S is a success. EP_LEN_S is the time limit.
  * The sensors.  The LiDAR sees each cone at its radius at the height of the beam. The
                  ultrasonic sensor hears the nearest point of a surface inside its beam. Both
                  sensors turn about the same axis as on the robot, and both have the blind
                  slice that was measured in the 3D design.
  * Odometry.     The gyro and the wheel sensors work at their real resolution.

On top of that comes random variation, drawn for each run and for each step (env.py maps it
from sim/domain_randomization.py). The robot's movement varies: wheel spacing, motor strength and
delay, sideways pull, wheel slip, small changes in the step rate, occasional delays, and battery
sag. The sensors vary too: mount angle error, distance noise, dropouts, angle shake that grows with
speed, rounding of readings, echoes that bounce off two surfaces, and faint LiDAR readings.

Units: metres, seconds, radians. The robot's own frame: +x is forward, +y is left.

IN SHORT (two paragraphs)
-------------------------
This is a pretend world for testing the robot's program on a computer, seen from above as
a flat 2-D map. It keeps track of two positions for the robot. The TRUE position is where the
robot really is; it moves each step according to the motor commands, with the real
robot's limits and imperfections added (motors slower to respond than asked, one side a
bit stronger, wheels slipping, the battery fading). The ESTIMATED position (ox, oy, oyaw) is
what the robot itself would believe: it is built only from pretend gyro and wheel-tick
readings, with their real errors and rounding, exactly as odometry.py does on the robot. The
gap between the two is the drift the robot's program has to cope with.

For the sensor, it traces a line from the sensor out into the map until it hits a wall, a
cone or a piece of clutter, and reports that distance, again with real-world faults added:
noise, missed echoes, false echoes, a blind spot where the sensor sees its own mount, and
the delay between a reading being taken and arriving. The LiDAR is a thin beam; the
ultrasonic sensor is a wide one that reports the nearest thing anywhere inside it. Cones are
modelled as the real tapered shape, so the beam sees them narrower than the base the robot
can bump. A run fails if any part of the robot's real outline touches a cone or a wall, and
succeeds if the whole robot stays parked in the goal circle for HOLD_S seconds.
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
import footprint                                                 # noqa: E402  (shared by the simulation and the robot)
import sonar_model                                               # noqa: E402  (shared: how the ultrasonic hears a wall)
from motors import floor_power                                   # noqa: E402  (shared: the minimum moving power)
from motor_feedback import MotorFeedbackDrive                    # noqa: E402  (the robot's own wheel-speed feedback)
from sensor_timing import (                                      # noqa: E402  (shared by the simulation and the robot)
    SPEED_OF_SOUND_MPS, SONAR_PING_PERIOD_S, SONAR_MAX_DISTANCE_M, SONAR_NO_ECHO_PULSE_S,
    SONAR_TRIGGER_S, LD19_SCAN_HZ, LD19_MAX_AGE_S, LD19_WINDOW_DEG, SONAR_MIN_VALID_CM,
    SONAR_SWEEP_FROM_DEG, SONAR_SWEEP_TO_DEG, SONAR_SWEEP_POLL_S, sweep_direction)
from course_generator import (                                   # noqa: E402
    CourseGeneratorCfg, CourseLayout, generate_course,
    TRAIN_SEED_UPPER, TOTAL_SEEDS,
)
from render_course_map import build_hero_course                  # noqa: E402

V_MAX = 0.15                 # the top forward speed of a command (0.15 m/s: the data speed, Micah 2026-12-03). This MUST match V_MAX in src/robot/policy_runner.py
W_MAX = 2.2                  # the top turn speed of a command. This MUST match W_MAX in src/robot/policy_runner.py
BEAM_MAX_M = 12.0            # the LDROBOT LD19's rated range (0.02 to 12 m). It is the longest distance and
                            #   also the "no echo" value. It equals BEAM_MAX_CM / 100 in src/robot/policy_runner.py.
                            #   The HC-SR04's real limit of about 4 m is SensorModel.max_range_m (see env.py).
LIDAR_BEAM_HALFWIDTH_DEG = 4.0   # On the robot, the LD19's sample() takes the nearest reading within
                                 #   +-4 degrees of the pretend beam direction (window=4 in
                                 #   src/robot/lidar_ld19.sample). The simulation casts the same fan of rays
SONAR_BEAM_HALFWIDTH_DEG = 15.0

# -- values copied straight from the real robot's code, so the simulation matches the robot -- #
V_REF = 0.50                 # metres per second that the robot reaches at full wheel power (src/robot/motors.V_REF, measured)
# Physics-body values from sim/lekiwi_bot.urdf, generated by sim/gen_urdf.py from
# hardware/params.py. tests/test_physics.py checks that they remain aligned.
ROBOT_MASS_KG = 0.975        # the whole robot (weighed: hardware/params.ROBOT_MASS_MEASURED_G)
ROBOT_IZ_AXLE = 0.005533     # its turning inertia about the middle of the driven axle (kg m^2)
DRIVE_LOAD_FRAC = 0.691      # the share of its weight on the two drive wheels (the caster takes the rest)
GRAVITY = 9.81
WHEEL_BASE_M = 0.132         # distance between the wheel centres, in metres (src/robot/motors.WHEEL_BASE)
MOTOR_TAU_ODO = 0.12         # the fixed motor delay that the robot's own position tracking assumes (src/robot/policy_runner.MOTOR_TAU)
DT_NOM = 1.0 / 50.0         # the usual time per step (the target rate); see HZ in src/robot/policy_runner.py
SELF_ECHO_M = 0.03           # the ultrasonic hears the robot itself this close inside the blanked arc (measured)
DT_MIN, DT_MAX = 1.0e-3, 0.10   # the lowest and highest time per step. The SAME limits are used in the simulation and on the robot (policy_runner)
LIDAR_STREAM_SWEEP_DPS = 450.0   # the speed of the pretend single beam. This MUST match STREAM_SWEEP_DPS in src/robot/sensors.py

ROBOT_RADIUS = 0.16          # a circle around the whole robot, used to check the course can be crossed and to keep the start spot and target clear

# The robot's outline seen from above (the clear plate, the parts under it, the drive wheels, the
# caster, and the circle swept by the ultrasonic head if fitted) is defined in footprint.py in
# src/robot. The robot's own course.py and navigator.py use the same file, so a touch here is a
# touch there too.
# Cones narrow towards the top. The printed course cone is 101.6 mm across at the floor and
# 30 mm across at the top (CONE_BASE_D and CONE_TOP_D in hardware/params.py). So at the 101 mm
# height of the sensors, they see a narrower circle than the base that the robot can bump.
# The "cone" and "pylon" shapes are modelled as that tapered shape, and "barrel" as a straight cylinder.
CONE_TOP_RATIO = 30.0 / 101.6
SCAN_PLANE_M = 0.101         # the height of the sensor beam. Anything shorter than this passes UNDER the beam
EP_LEN_S = 120.0              # Must match src/robot/course.EPISODE_TIMEOUT_S.
HOLD_S = 10.0                 # Must match src/robot/course.HOLD_S.
OOB_MARGIN_M = 0.10           # Retained for compatibility; outline-vs-wall checks define bounds.


# ---- The settings the random variation changes (their layout is unchanged; env.py maps the random values onto these) ---- #
@dataclass
class Dynamics:
    wheel_base: float = 0.132
    motor_gain: float = 1.0
    motor_tau: float = 0.12
    # A left/right drive imbalance, expressed as the yaw rate at V_REF.  It has no effect
    # while the wheels are stopped: a parked differential-drive robot cannot turn because
    # one motor is fractionally stronger.
    heading_bias: float = 0.0
    friction_slip: float = 0.0         # the fraction of the commanded turn that is lost to slipping
    ctrl_hz: float = 50.0
    ctrl_hz_jitter: float = 0.0        # the step time varies by up to plus or minus this fraction on each step
    act_delay_steps: int = 1
    latency_spike_prob: float = 0.0    # the chance that this step takes 2 to 4 times as long
    gain_sag: float = 0.0             # motor strength gets multiplied by (1 - gain_sag * t/T) over the run (battery sag)
    motor_deadband: float = 0.0       # the motor power (0 to 1) that gearbox friction swallows, per wheel
    # The two TT motors are not twins: one is a little stronger, one gearbox a little stiffer. The robot's
    # LEFT/RIGHT_TRIM are 1.0, so its live wheel-speed feedback (motor_feedback.py) does the correcting.
    wheel_imbalance: float = 0.0      # right motor strength / left - 1 (split evenly: L x (1 - k/2), R x (1 + k/2))
    deadband_imbalance: float = 0.0   # the left wheel's deadband minus the right's (power units, split evenly)
    load_sag: float = 0.0             # the battery's voltage dips under load: strength x (1 - load_sag x mean |power|)
    motor_feedback: bool = False      # run the robot's own MotorFeedbackDrive (policy_runner's default)
    # The physics. Each wheel's motor pushes with a force that falls as the wheel speeds up (a DC
    # motor), capped by grip: the weight on that wheel times the floor's friction. The pushes move
    # the robot's mass and turn its inertia. Push beyond grip and the wheel spins (the encoder sees it).
    mass_kg: float = ROBOT_MASS_KG
    inertia_z: float = ROBOT_IZ_AXLE
    drive_load_frac: float = DRIVE_LOAD_FRAC
    mu: float = 0.9                   # wheel-on-floor friction (the floor_friction setting)
    # There are no terms for tyres scrubbing sideways. This robot has two driven wheels and a
    # free front caster, so it turns about the driven axle without scrubbing the tyres.
    # Turn sensor (the MPU-6050 gyro): the robot's own heading adds up the MEASURED turn rate,
    # not the motor model. After its constant offset is measured at power-on, a gyro of this
    # kind stays within about 1 to 3 degrees over an 18 s trip, against about 20 to 30
    # degrees for the motor model. That drift is what broke every follower that did not know where it was.
    gyro_scale: float = 1.0          # the error in the size of the turn rate (about 1%)
    gyro_bias: float = 0.0           # the constant offset left over after the start-up calibration, in radians per second
    gyro_noise: float = 0.0          # random noise on each step, in radians per second
    gyro_bias_walk: float = 0.0      # how fast the offset wanders during a run (rad/s per sqrt(second)): temperature and age
    # WHEEL SENSORS (ENCODERS), the turn sensor's partner. The robot's forward speed comes from the
    # measured wheel turning, not the motor command model. So the estimated position drifts by
    # about 1 to 2% of the distance travelled (about 0.1 m over 5 m), instead of the model's
    # 0.5 to 1 m. This is standard odometry for a robot with two driven wheels.
    enc_scale: float = 1.0           # the error in the wheel-distance scale (wheel radius and gearing, about 1 to 2%)
    enc_noise: float = 0.0           # random noise on each step, in metres per second
    # The wheel sensors report whole counts, and the gyro reports whole units through a
    # smoothing filter. The robot's odometry.py sees exactly these, so the simulation does too
    enc_m_per_count: float = 0.0     # the distance the wheel travels per count (0 means smooth, no counts). It equals odometry._WHEEL_M_PER_COUNT
    gyro_lsb_dps: float = 0.0        # the MPU-6050's counts per degree per second (131 at +-250; 0 means smooth)
    gyro_dlpf_hz: float = 0.0        # the MPU-6050's smoothing-filter cut-off (44 Hz at setting 3; 0 means off)


@dataclass
class SensorModel:
    kind: str = "lidar"
    sweep_dps: float = 450.0
    scan_hz: float = LD19_SCAN_HZ     # LiDAR only: the turn rate of the LD19's head (it sets how old a reading is)
    max_range_m: float = 12.0         # the farthest the sensor can really sense: 12 m for the LD19, about 4 m for the HC-SR04. Beyond that there is no echo.
    fwd_offset_m: float = 0.0         # how far ahead of the robot's centre the scan starts (the LiDAR pedestal or the ultrasonic head)
    arm_m: float = 0.0               # ultrasonic only: how far the HC-SR04 sits from the spin axis
    sweep_wobble: float = 0.0         # ultrasonic: how much the time for one turn varies from turn to turn, as a fraction (the continuous-turn servo)
    sweep_lumpy: float = 0.0          # ultrasonic: the servo's speed varies WITH ANGLE (cable and gear drag): x (1 + a sin(angle + phase))
    sweep_lumpy_phase_deg: float = 0.0
    sweep_hitch_prob: float = 0.0     # ultrasonic: the chance on each step that the head snags and stops for 50-200 ms
    sweep_back_forth: bool = False    # ultrasonic: the head sweeps the field of view back and forth (sensor_timing.sweep_direction)
    sweep_reverse_s: float = 0.0      # ... the servo's time to go from full speed one way to full speed the other
    sweep_back_scale: float = 1.0     # ... its clockwise speed as a fraction of its anticlockwise speed
    # The AS5600's SYSTEMATIC errors (the random part is bearing_read_err_deg): a magnet off the chip's
    # centre gives an error that repeats every turn (once- and twice-per-turn sine waves), and the
    # output is 12-bit (4096 steps a turn).
    enc_ecc1_deg: float = 0.0
    enc_ecc1_phase_deg: float = 0.0
    enc_ecc2_deg: float = 0.0
    enc_ecc2_phase_deg: float = 0.0
    enc_steps: int = 0                # 0 = no rounding; 4096 for the AS5600
    beam_half_deg: float = 0.5        # the half-width of the beam: a thin pencil for the LiDAR, a wide cone for the ultrasonic (random for each run)
    bearing_bias_deg: float = 0.0     # the mounting angle error for this run
    bearing_read_err_deg: float = 0.0 # the error in reading the angle on each step (ultrasonic: from the AS5600, the slip ring and the delay)
    range_bias_m: float = 0.0
    range_scale: float = 1.0          # ultrasonic: the speed of sound changes with the room temperature
    range_noise_m: float = 0.0        # random noise on each step
    range_quant_m: float = 0.0
    dropout: float = 0.0
    ring_min_cm: float = 0.0          # ultrasonic: the transducer keeps ringing just after a ping, so readings below this distance are unreliable
    jitter_still_deg: float = 0.15
    jitter_moving_deg: float = 1.5
    jitter_v_ref: float = 0.2
    freeze_prob: float = 0.0
    phantom_prob: float = 0.0         # the chance of a ghost echo that bounced off two surfaces: no echo becomes a fake near reading, or a REAL return reads too long
    phantom_cm: tuple = (4.0, 12.0)
    phantom_long: tuple = (1.3, 2.2)  # ultrasonic ghost that "reads long": the real distance times a random number in this range
    misread_prob: float = 0.0         # the chance that a REAL return reads falsely CLOSE because of a reflection (as in lekiwi apply_lidar_misreads)
    misread_frac: tuple = (0.1, 0.6)  # the false distance is the true distance times a random number in this range
    specular_dropout: float = 0.0     # ultrasonic: the echo glances off a slanted cone and does not come back
    absorb_dropout: float = 0.0       # kept so older code still works (there are no soft targets on this course)
    dark_dropout: float = 0.0         # LiDAR: a faint return off a cone is lost
    # The blind slice. At one FIXED angle, measured on the robot's body, the sensor sees part of its
    # own mount instead of the room, so it gets no echo (ultrasonic: the AS5600 gantry; LiDAR: where the
    # LD19's cable leaves it). The robot and the simulation must match exactly here, so
    # src/robot/sensors.py blanks out the identical angles. The half-angle is the shadow measured in the
    # 3D design by hardware/verify_fit.py (it equals hardware/params.SONAR_BLIND_HALF_DEG).
    blind_half_deg: float = 0.0
    blind_center_deg: float = 180.0   # 180 means straight behind (the nearest real obstacle is farthest there)
    omega_shake: float = 0.15         # turn rate (rad/s) counts as this much speed (m/s) when spin is added into the vibration measure
    beam_z_m: float = SCAN_PLANE_M    # the height of the beam above the floor (it varies a little with printing and assembly)
    pitch_deg: float = 0.0            # LiDAR: the tilt of the scanning level (the pedestal is not perfectly level). A positive value means the beam rises with distance


# --------------------------------------------------------------------------- #
def pick_seed(rng: random.Random, mode: str) -> int:
    """Picks a course number. "random" picks from [0, TRAIN_SEED_UPPER). "heldout" (layouts the robot has not seen) picks from [TRAIN_SEED_UPPER, TOTAL_SEEDS)."""
    if mode == "heldout":
        return rng.randrange(TRAIN_SEED_UPPER, TOTAL_SEEDS)
    return rng.randrange(0, TRAIN_SEED_UPPER)


_HERO: CourseLayout | None = None


def hero_layout() -> CourseLayout:
    """The one 12 by 20 ft physical build. It is saved after the first call, because finding it takes time."""
    global _HERO
    if _HERO is None:
        _HERO, _ = build_hero_course()
    return _HERO


_WHEEL_SLICES = tuple((i + 0.5) / 12 * 2.0 * footprint.WHEEL_RADIUS for i in range(12))


def _cone_clearance(bx: float, by: float, r0: float, r1: float, h: float, kind: str) -> float:
    """The gap between the robot and one tapered cone, whose centre line is at (bx, by) in the
    robot's own frame. A value of 0 or less means they touch. Every part meets the cone at its
    own height. Each rectangle of the outline, the clear plate's shape, and the caster's swivel circle, meet it at their
    lowest point (a cone is widest at the floor). Each drive wheel is checked slice by slice
    around its round side. The ultrasonic head's swept circle meets it at the head's lowest point."""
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
    for i, (_pts, z0) in enumerate(footprint.POLYS):
        if z0 < h:
            cr = r0 + k * z0
            if footprint.poly_bound_dist(bx, by, i) - cr < best:     # (a quick test first: most cones are far away)
                best = min(best, footprint.poly_signed_dist(bx, by, i) - cr)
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
    # which course to use
    course_mode: str = "random"                 # "random", "heldout" or "hero"
    course_seed: int | None = None              # a course number, if given, overrides course_mode
    course_cfg: CourseGeneratorCfg | None = None  # settings for the course generator; None means its usual settings
    fixed_layout: "CourseLayout | None" = None   # if set, use THIS layout exactly as given (skip the generator)
    # setup tolerance and clutter (drawn for each run from the random variation)
    spawn_pos_jitter_m: float = 0.03
    spawn_yaw_jitter_deg: float = 3.0
    cone_pos_jitter_m: float = 0.0             # models "the cone was not put back in exactly the same spot"
    n_clutter: int = 0
    # Physical walls or barriers BEHIND the taped outline (the tape itself is not an obstacle).
    # {"xmin", "xmax", "ymin" or "ymax": the distance behind the tape in metres, or None}. None on a side
    # means it is open, and the sensor sees straight through the tape line there (an unknown room).
    # No dictionary at all means every side is open.
    wall_setback: dict | None = None
    ep_len_s: float = EP_LEN_S

    # state while running. This is the TRUE position (used for the sensor's start point, collisions and leaving the arena)
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0
    # The robot's own ESTIMATE of its position (from the gyro and the wheel sensors; see
    # step()), added up the way src/robot/policy_runner does it. It drifts away from the truth.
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
    # Sensor timing (see src/robot/sensor_timing.py): the recent true positions, for the LD19's
    # stored readings, and the HC-SR04's ping cycle that runs in the background
    _hist: list = field(default_factory=list)   # a list of (time, x, y, heading), newest last
    _lidar_phase_deg: float = 0.0               # the angle of the LD19's head at time 0 (in the robot's frame)
    _ping_next_t: float = 0.0                   # when the next ping is sent
    _ping_pending: object = None                # (time finished, distance in cm, direction) of the ping that is under way
    _ping_cm: object = None                     # the newest finished ping (None before the first)
    _ping_bearing: float = 0.0                  # the direction of the head when that ping was sent
    layout: CourseLayout | None = None
    goal_x: float = 0.0
    goal_y: float = 0.0
    goal_r: float = 0.35
    bounds: tuple = (0.0, 0.0, 0.0, 0.0)        # xmin, xmax, ymin, ymax (the taped outline)
    _wall_bounds: tuple = (0.0, 0.0, 0.0, 0.0)  # the planes of the real walls: the outline plus or minus the setback on each side
    # circular obstacles (the cones, which are scored): centre and radius
    _ccx: object = None
    _ccy: object = None
    _cr: object = None
    _cr2: object = None
    _cones_s: object = None       # a list of (x, y, base radius, base radius squared, top radius, height): a plain copy for the fast part of the code
    _boxes_s: object = None       # a list of (x, y, cos(-heading), sin(-heading), half-width x, half-width y)
    _min_dc: float = BEAM_MAX_M   # the smallest gap between the robot's outline and a cone on this step
    _min_db: float = BEAM_MAX_M   # the smallest gap between the robot's outline and a piece of clutter on this step
    # box-shaped obstacles (clutter, not scored): centre, cos and sin of (-heading), half-sizes
    _bcx: object = None
    _bcy: object = None
    _bc: object = None
    _bs: object = None
    _bhx: object = None
    _bhy: object = None

    # -- set-up ---------------------------------------------------------- #
    def reset(self) -> None:
        r = self.rng
        gen_cfg = self.course_cfg or CourseGeneratorCfg()
        if self.fixed_layout is not None:
            self.layout = self.fixed_layout          # the caller built it (env.py: the standard layout with this run's cone size)
        elif self.course_seed is not None:
            self.layout = generate_course(self.course_seed, gen_cfg)
        elif self.course_mode == "hero":
            self.layout = hero_layout()
        else:
            self.layout = generate_course(pick_seed(r, self.course_mode), gen_cfg)
        L = self.layout

        self.goal_x, self.goal_y, self.goal_r = L.goal_x, L.goal_y, L.goal_radius_m
        self.bounds = (0.0, L.length_m, 0.0, L.width_m)
        sb = self.wall_setback or {}               # the real wall is the tape line moved out by this side's setback
        self._wall_bounds = (
            0.0 - (sb.get("xmin") or 0.0), L.length_m + (sb.get("xmax") or 0.0),
            0.0 - (sb.get("ymin") or 0.0), L.width_m + (sb.get("ymax") or 0.0))

        pj, yj = self.spawn_pos_jitter_m, self.spawn_yaw_jitter_deg
        self.x = L.spawn_x + r.uniform(-pj, pj)
        self.y = L.spawn_y + r.uniform(-pj, pj)
        self.yaw = _wrap(L.spawn_heading_rad + math.radians(r.uniform(-yj, yj)))
        self.v = self.w = 0.0
        self._wheel_l = self._wheel_r = 0.0
        # The robot's own position counter starts with NO knowledge of where it is: (0, 0, 0) at
        # power-on, with no known start position. (Supplying a heading
        # disabled it.) The start-up position finder
        # (src/robot/localize.py) runs right after reset() and overwrites ox, oy and oyaw with the
        # position it finds in the room. policy_runner does the same on the robot.
        # (0, 0, 0) here means "position not found yet", just as on the robot at power-on.
        self.ox, self.oy, self.oyaw = 0.0, 0.0, 0.0
        self.ov = self.ow = 0.0
        self.bearing_deg = (r.uniform(SONAR_SWEEP_FROM_DEG, SONAR_SWEEP_TO_DEG) if self.sen.sweep_back_forth
                            else r.uniform(-180.0, 180.0))
        self._head_dir = sweep_direction(self.bearing_deg, 1)   # the sweeping head: the way it is told to turn,
        self._head_speed = float(self._head_dir)                # its actual speed (-1 to 1, of full speed),
        self._sweep_poll_t = 0.0                                # and when the robot's sweep thread next reads it
        self.t = 0.0
        self.hold_steps = 0
        self._last_reading = (0.0, BEAM_MAX_M * 100.0)
        self._hist = [(0.0, self.x, self.y, self.yaw)]
        self._lidar_phase_deg = r.uniform(-180.0, 180.0)
        self._ping_next_t = r.uniform(0.0, SONAR_PING_PERIOD_S)   # the ping thread runs from the moment of power-on
        self._ping_pending = None
        self._ping_cm = None
        self._ping_bearing = 0.0

        cj = self.cone_pos_jitter_m
        self._ccx = np.array([c.x + _g(r, cj) for c in L.cones], float)
        self._ccy = np.array([c.y + _g(r, cj) for c in L.cones], float)
        self._cr = np.array([c.radius for c in L.cones], float)
        self._cr2 = self._cr * self._cr           # worked out once here, because every beam would otherwise work it out again

        bcx, bcy, byaw, bhx, bhy, btall = [], [], [], [], [], []
        xmin, xmax, ymin, ymax = self.bounds
        for i in range(self.n_clutter):
            if i == 0 and r.random() < 0.25:                       # one awkward piece, just inside the arena
                px = r.uniform(xmin + 0.5, xmax - 1.0)
                py = r.uniform(ymin + 0.3, ymax - 0.3)
            else:                                                  # the rest sit against the walls or just outside
                edge = r.choice(("n", "s", "e", "w"))
                if edge == "n":   px, py = r.uniform(xmin, xmax), ymax - r.uniform(-0.4, 0.15)
                elif edge == "s": px, py = r.uniform(xmin, xmax), ymin + r.uniform(-0.4, 0.15)
                elif edge == "e": px, py = xmax + r.uniform(-0.15, 0.5), r.uniform(ymin, ymax)
                else:             px, py = xmin + r.uniform(-0.5, 0.15), r.uniform(ymin, ymax)
            bcx.append(px); bcy.append(py); byaw.append(r.uniform(-math.pi, math.pi))
            bhx.append(r.uniform(0.03, 0.20)); bhy.append(r.uniform(0.03, 0.20))
            # Clutter comes in a mix of heights. Anything below the 101 mm beam is a real
            # obstacle that the sensor cannot see (the robot can still drive into it).
            btall.append(r.uniform(0.02, 0.40) >= SCAN_PLANE_M)
        self._bcx = np.array(bcx); self._bcy = np.array(bcy)
        by = -np.array(byaw) if byaw else np.array([])
        self._bc = np.cos(by); self._bs = np.sin(by)
        self._bhx = np.array(bhx); self._bhy = np.array(bhy)

        # Plain copies of the shapes, for the code that runs on every step. The ray casts
        # and the outline gap checks loop over these simple lists. That is about 4 times faster than
        # using numpy on arrays this small (14 cones and about 10 boxes); see _cast_cone and _dists.
        # The numpy arrays above are kept for the viewers and for code that reads scene().
        self._cones_s = [(float(cx), float(cy), float(cr), float(cr2),
                          float(cr) * (CONE_TOP_RATIO if c.shape in ("cone", "pylon") else 1.0),
                          float(c.height))
                         for cx, cy, cr, cr2, c in zip(self._ccx, self._ccy, self._cr, self._cr2, L.cones)]
        # the state of the position sensors (whole wheel counts, and the filtered gyro)
        self._enc_sl = self._enc_sr = 0.0
        self._enc_cl = self._enc_cr = 0
        self._ovl = self._ovr = 0.0                 # each wheel's measured speed (odometry.wheel_speeds)
        self._gyro_meas = 0.0                       # the gyro's measured turn rate (odometry.motion_feedback)
        self._wheel_power = (0.0, 0.0)
        # The robot's own wheel-speed feedback, on the simulated clock, reading the simulated encoders.
        self.wheel_ctrl = (MotorFeedbackDrive(_SimMotors(self), _SimWheelSensors(self), clock=lambda: self.t)
                           if self.dyn.motor_feedback else None)
        self._gyro_f = 0.0
        self._gyro_bias_drift = 0.0
        self._hitch_until = -1.0                    # the ultrasonic head's current snag ends at this time
        self._boxes_s = [(float(cx), float(cy), float(bc), float(bs), float(hx), float(hy), bool(tall))
                         for cx, cy, bc, bs, hx, hy, tall in
                         zip(self._bcx, self._bcy, self._bc, self._bs, self._bhx, self._bhy, btall)]

        self._min_dc, self._min_db = self._dists()

    # -- one step --------------------------------------------------------- #
    def step(self, v_cmd: float, w_cmd: float) -> None:
        d = self.dyn
        dt = 1.0 / d.ctrl_hz
        if d.ctrl_hz_jitter:
            dt *= 1.0 + self.rng.uniform(-d.ctrl_hz_jitter, d.ctrl_hz_jitter)
        if self.rng.random() < d.latency_spike_prob:
            dt *= self.rng.uniform(2.0, 4.0)
        dt = min(max(dt, DT_MIN), DT_MAX)          # the SAME limits that policy_runner puts on its measured time step
        gain = d.motor_gain * (1.0 - d.gain_sag * min(self.t / self.ep_len_s, 1.0))

        # --- Limits on the motors. The forward and turn commands are mixed into a left and a
        #     right wheel setting, and each wheel is capped, exactly as
        #     src/robot/motors.Drive.velocity does. Then we work back to the speeds the robot
        #     really gets. A hard forward-and-turn command loses forward speed OR turn
        #     rate here, the same as on the robot. Capping the two separately never did.
        if self.wheel_ctrl is not None:           # the robot's path: MotorFeedbackDrive -> Drive.set_wheel_power
            self.wheel_ctrl.velocity(max(0.0, min(V_MAX, v_cmd)), max(-W_MAX, min(W_MAX, w_cmd)))
            lw, rw = self._wheel_power
        else:                                     # Drive.velocity (no feedback)
            vn = max(0.0, min(V_MAX, v_cmd)) / V_REF
            wn = max(-W_MAX, min(W_MAX, w_cmd)) * (d.wheel_base / 2.0) / V_REF
            lw = floor_power(max(-1.0, min(1.0, vn - wn)))     # the robot's minimum moving power (motors.py)
            rw = floor_power(max(-1.0, min(1.0, vn + wn)))
        db = d.motor_deadband                     # friction in the gearbox swallows a small amount of motor power
        if db:
            db_l = db + d.deadband_imbalance / 2.0
            db_r = db - d.deadband_imbalance / 2.0
            if -db_l < lw < db_l: lw = 0.0
            if -db_r < rw < db_r: rw = 0.0
        if d.load_sag:                            # the pack's voltage dips while the motors pull current
            gain *= 1.0 - d.load_sag * (abs(lw) + abs(rw)) / 2.0
        gain_l = gain * (1.0 - d.wheel_imbalance / 2.0)
        gain_r = gain * (1.0 + d.wheel_imbalance / 2.0)
        v_eff = (lw + rw) / 2.0 * V_REF
        w_eff = (rw - lw) / max(d.wheel_base, 1e-3) * V_REF
        # Two driven wheels plus a caster: no loss from tyres scrubbing, and no minimum turn rate
        # from friction (a freely rolling caster does not fight a turn the way a tracked or
        # four-wheel skid-steer robot does).

        # The TRUE movement. The motors do not reach the asked-for speed at once: each step they
        # close a share (dt / motor_tau) of the gap. Then the heading turns, and the robot
        # moves forward along its new heading.
        # Each motor's force: F = F_stall * (power - wheel speed / no-load speed). F_stall is set so
        # that the robot's mass reaches the commanded speed with the measured lag (motor_tau),
        # exactly as before when nothing slips; turning then lags by its own inertia.
        del v_eff, w_eff
        half_b = d.wheel_base / 2.0
        f_stall = ROBOT_MASS_KG * V_REF / (2.0 * max(d.motor_tau, 1e-3))   # the motors, sized on the NOMINAL robot
        grip = d.mu * d.mass_kg * GRAVITY * d.drive_load_frac / 2.0      # the most force one wheel can pass to the floor
        forces, spins = [], []
        for pw, ground, g in ((lw, self.v - self.w * half_b, gain_l), (rw, self.v + self.w * half_b, gain_r)):
            f = f_stall * (pw * g - ground / V_REF)
            if abs(f) > grip:                       # it slips: the floor takes only the grip, and the wheel spins
                f = math.copysign(grip, f)          # at the speed where the motor's force equals that grip
                spins.append(V_REF * (pw * g - f / f_stall))
            else:
                spins.append(ground)
            forces.append(f)
        fl, fr = forces
        self.v += (fl + fr) / d.mass_kg * dt
        self.w += (fr - fl) * half_b / d.inertia_z * dt
        self._wheel_l, self._wheel_r = spins        # how fast each wheel's rim turns (what the encoders count)
        # A motor imbalance bends a moving path; it cannot rotate a parked robot.  Scaling
        # by the signed ground speed also reverses the bend correctly while backing up.
        yaw = self.yaw + (self.w + d.heading_bias * (self.v / V_REF)) * dt
        self.x += self.v * math.cos(yaw) * dt
        self.y += self.v * math.sin(yaw) * dt
        self.yaw = _wrap(yaw)

        # --- The robot's own position tracking. It uses the raw command and a fixed delay, with NO
        #     motor strength, sideways pull, slip or wheel capping. The steps are exactly the same as
        #     policy_runner's. It advances by the SAME real elapsed time as the true physics above.
        #     (policy_runner measures the loop time with perf_counter. Neither assumes a fixed rate.)
        self.ow += (dt / MOTOR_TAU_ODO) * (max(-W_MAX, min(W_MAX, w_cmd)) - self.ow)  # kept for display only
        # The robot's own position tracking, from the turn sensor and the wheel sensors, not from
        # the motor command model. The HEADING adds up the measured turn rate (from the gyro: its
        # scale error, offset and noise, then the chip's filter and its 16-bit output). The SPEED is
        # the measured wheel turning in whole counts (plus scale error and noise).
        if d.gyro_bias_walk:                        # the offset wanders slowly (a random walk)
            self._gyro_bias_drift += self.rng.gauss(0.0, d.gyro_bias_walk * math.sqrt(dt))
        gyro_w = self.w * d.gyro_scale + d.gyro_bias + self._gyro_bias_drift
        if d.gyro_noise:
            gyro_w += self.rng.gauss(0.0, d.gyro_noise)
        if d.gyro_dlpf_hz:                          # the chip's own smoothing filter (first order)
            tau = 1.0 / (2.0 * math.pi * d.gyro_dlpf_hz)
            self._gyro_f += (dt / (tau + dt)) * (gyro_w - self._gyro_f)
            gyro_w = self._gyro_f
        if d.gyro_lsb_dps:                          # 16-bit output: whole units, which stop at their top and bottom limits
            raw = round(math.degrees(gyro_w) * d.gyro_lsb_dps)
            raw = -32768 if raw < -32768 else (32767 if raw > 32767 else raw)
            gyro_w = math.radians(raw / d.gyro_lsb_dps)
        self._gyro_meas = gyro_w
        if d.enc_m_per_count:                       # whole counts for each wheel, as odometry.update sees them
            half_b = d.wheel_base / 2.0
            self._enc_sl += self._wheel_l * d.enc_scale * dt
            self._enc_sr += self._wheel_r * d.enc_scale * dt
            cl = math.floor(self._enc_sl / d.enc_m_per_count)
            cr = math.floor(self._enc_sr / d.enc_m_per_count)
            dl, dr = cl - self._enc_cl, cr - self._enc_cr
            self._enc_cl, self._enc_cr = cl, cr
            self._ovl = dl * d.enc_m_per_count / max(dt, 1e-4)      # odometry.update's per-wheel speeds
            self._ovr = dr * d.enc_m_per_count / max(dt, 1e-4)
            self.ov = 0.5 * (dl + dr) * d.enc_m_per_count / max(dt, 1e-4)
        else:
            self._ovl, self._ovr = self._wheel_l * d.enc_scale, self._wheel_r * d.enc_scale
            self.ov = 0.5 * (self._wheel_l + self._wheel_r) * d.enc_scale
        if d.enc_noise:
            self.ov += self.rng.gauss(0.0, d.enc_noise)
        self.oyaw = _wrap(self.oyaw + gyro_w * dt)
        self.ox += self.ov * math.cos(self.oyaw) * dt
        self.oy += self.ov * math.sin(self.oyaw) * dt

        # Move the clock and the sensor's sweep on, remember the true position (the LiDAR's
        # stored readings need where the robot WAS when each was taken), fire the ultrasonic
        # ping cycle, and update the scoring.
        self.t += dt
        adv = self.sen.sweep_dps * dt
        if self.sen.sweep_wobble:
            adv *= 1.0 + self.rng.uniform(-self.sen.sweep_wobble, self.sen.sweep_wobble)
        if self.sen.sweep_lumpy:                    # drag that depends on where the head points
            adv *= 1.0 + self.sen.sweep_lumpy * math.sin(math.radians(self.bearing_deg + self.sen.sweep_lumpy_phase_deg))
        if self.sen.sweep_hitch_prob:               # a snag: the head stops for a moment (the AS5600 still reads true)
            if self.t < self._hitch_until:
                adv = 0.0
            elif self.rng.random() < self.sen.sweep_hitch_prob:
                self._hitch_until = self.t + self.rng.uniform(0.05, 0.20)
                adv = 0.0
        if self.sen.sweep_back_forth:
            self._sweep_head(adv / dt if dt > 0 else 0.0, dt)
        else:
            self.bearing_deg = (self.bearing_deg + adv + 180.0) % 360.0 - 180.0
        self._hist.append((self.t, self.x, self.y, self.yaw))
        while len(self._hist) > 2 and self._hist[1][0] < self.t - LD19_MAX_AGE_S - 0.05:
            self._hist.pop(0)
        if self.sen.kind == "sonar":
            self._ping_cycle()
        self._min_dc, self._min_db = self._dists()
        # The hold counter goes up by 1 while inside the target, and down by 1 while outside (it does
        # not snap back to 0). That way, shaking of the drive or wobble in the position estimate at the
        # edge of the target cannot keep resetting a robot that IS parked
        self.hold_steps = (self.hold_steps + 1 if self.in_goal()
                           else max(0, self.hold_steps - 1))

    def _sweep_head(self, dps: float, dt: float) -> None:
        """The ultrasonic head sweeping back and forth, in 1 ms slices over the step: the robot's
        sweep thread reads the angle every SONAR_SWEEP_POLL_S and reverses the servo past an edge
        (sensor_timing.sweep_direction), and the servo then takes sweep_reverse_s to turn round."""
        s, h = self.sen, 0.001
        t0, n = self.t - dt, max(1, int(round(dt / h)))
        h = dt / n
        for k in range(n):
            tk = t0 + k * h
            if tk >= self._sweep_poll_t:
                self._head_dir = sweep_direction(self.bearing_deg, self._head_dir)
                self._sweep_poll_t = tk + SONAR_SWEEP_POLL_S
            if s.sweep_reverse_s > 0.0:
                step = 2.0 * h / s.sweep_reverse_s
                self._head_speed += max(-step, min(step, self._head_dir - self._head_speed))
            else:
                self._head_speed = float(self._head_dir)
            scale = s.sweep_back_scale if self._head_speed < 0.0 else 1.0
            self.bearing_deg = (self.bearing_deg + dps * self._head_speed * scale * h + 180.0) % 360.0 - 180.0

    # -- the distance beam ------------------------------------------------- #
    def _noisy_bearing(self) -> float:
        """The direction the sensor reports now: the sweep position, plus the mounting error, plus
        the shake from vibration, plus the error in reading the angle."""
        s = self.sen
        # The vibration measure adds the turning into the straight-line speed (as in lekiwi _pure_math.speed_metric)
        shake = abs(self.v) + s.omega_shake * abs(self.w)
        speed_frac = min(shake / max(s.jitter_v_ref, 1e-3), 1.5)
        jit = s.jitter_still_deg + (s.jitter_moving_deg - s.jitter_still_deg) * speed_frac
        b = self.bearing_deg
        if s.enc_ecc1_deg or s.enc_ecc2_deg:        # the off-centre magnet: the same error at the same angle every turn
            b += (s.enc_ecc1_deg * math.sin(math.radians(b + s.enc_ecc1_phase_deg))
                  + s.enc_ecc2_deg * math.sin(math.radians(2.0 * b + s.enc_ecc2_phase_deg)))
        b += _g(self.rng, s.bearing_read_err_deg)   # the chip's noise, the slip ring, and the read delay
        if s.enc_steps:                             # 12-bit output
            step = 360.0 / s.enc_steps
            b = round(b / step) * step
        return b + s.bearing_bias_deg + _g(self.rng, jit)

    def _blind(self, bearing: float) -> bool:
        s = self.sen
        return bool(s.blind_half_deg) and abs(((bearing - s.blind_center_deg + 180.0) % 360.0)
                                              - 180.0) <= s.blind_half_deg

    def beam_reading(self) -> tuple[float, float]:
        """One reading, as (direction in degrees, distance in cm), delivered the way the robot's
        sensor driver delivers it (see read_stream in src/robot/sensors.py, and the timing in
        src/robot/sensor_timing.py)."""
        if self.sen.kind == "sonar":
            # The newest FINISHED ping, with the head angle that was read when it was sent
            if self._ping_cm is None:
                bearing, r_cm = self._noisy_bearing(), BEAM_MAX_M * 100.0
            else:
                bearing, r_cm = self._ping_bearing, self._ping_cm
            if self._blind(bearing) or not (SONAR_MIN_VALID_CM < r_cm < SONAR_MAX_DISTANCE_M * 100.0 - 5.0):
                r_cm = BEAM_MAX_M * 100.0
        else:
            # LD19: the nearest stored reading within +-LD19_WINDOW_DEG whole-degree slots. Each
            # slot holds the newest good reading that the turning head caught there, taken at the
            # robot's position and heading of that moment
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
        """The true position at time t (the newest one recorded at or before t)."""
        h = self._hist
        for k in range(len(h) - 1, -1, -1):
            if h[k][0] <= t + 1e-9:
                return h[k][1], h[k][2], h[k][3]
        return h[0][1], h[0][2], h[0][3]

    def _ld19_slot(self, key_deg: int) -> float:
        """The value in slot `key_deg` of the lidar_ld19 store, as sample() sees it now: the newest
        pass of the head over that direction that gave a good reading, no older than
        LD19_MAX_AGE_S. The head turns clockwise (the direction in the robot's frame gets smaller)."""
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
        """What the ping thread in sensors.UltrasonicSensor does: wait, read the angle, send a ping, then wait for the echo."""
        if self._ping_pending is not None and self.t >= self._ping_pending[0]:
            t_done, self._ping_cm, self._ping_bearing, t_fire = self._ping_pending
            self._ping_pending = None
            self._ping_next_t = max(t_done, t_fire + SONAR_PING_PERIOD_S)   # the same as the robot's loop
        if self._ping_pending is None and self.t >= self._ping_next_t:
            bearing = self._noisy_bearing()
            # In the blind arc the ping echoes off the robot's own raised roof, a few cm away, so it
            # comes back almost at once (the robot's ping thread sees exactly this). The reading is
            # then thrown away in beam_reading, as src/robot/sensors.py does.
            r_m = self._roof_echo_m(bearing) if self._blind(bearing) else self._echo_m(
                bearing, self.sen.beam_half_deg, self.x, self.y, self.yaw)
            if self._blind(bearing) and r_m >= BEAM_MAX_M:
                # Outside the roof box but inside the blanked arc, the real head still hears the robot
                # itself about 3 cm away (measured 2026-12-02), so the ping comes back at once.
                r_m = SELF_ECHO_M
            if r_m < SONAR_MAX_DISTANCE_M:
                pulse = 2.0 * r_m / SPEED_OF_SOUND_MPS
                r_cm = r_m * 100.0
            else:                                   # no echo: the signal times out and reads the maximum
                pulse = SONAR_NO_ECHO_PULSE_S
                r_cm = SONAR_MAX_DISTANCE_M * 100.0
            self._ping_pending = (self.t + SONAR_TRIGGER_S + pulse, r_cm, bearing, self.t)

    def _echo_m(self, bearing: float, half_deg: float, x: float, y: float, yaw: float) -> float:
        """The distance (m) of one echo along the direction `bearing` (in the robot's frame), from
        the position (x, y, yaw), with every sensor effect that applies to a single reading.
        BEAM_MAX_M means no echo."""
        # First the perfect answer (trace the beam to the nearest thing it hits), then the
        # real-world faults, one at a time: lost echoes, false close or long readings, a
        # scale and offset error, random noise, the dead zone right in front of the
        # ultrasonic sensor, and rounding to the sensor's step size.
        s = self.sen
        sox, soy = self._scan_origin(bearing, x, y, yaw)
        if s.kind == "sonar":
            # Cones and clutter by the beam's fan of lines; the WALLS by the mirror model
            # (src/robot/sonar_model.py): a wall answers with its square-on distance whenever
            # that point is heard, which is what makes the real sensor's arcs.
            # Clutter by the beam's fan of lines; walls AND cones by the closest-point model
            # (measured on the real robot: whatever is closest and heard wins).
            rng_m = self._cast_cone(sox, soy, bearing, half_deg, yaw, walls=False, cones=False)
            phi = yaw + math.radians(bearing)
            wx0, wx1, wy0, wy1 = self._wall_bounds
            wall = sonar_model.wall_echo_one(sox - wx0, soy - wy0, phi, wx1 - wx0, wy1 - wy0)
            if wall < rng_m:
                rng_m, self._last_hit_name = wall, "wall"
            zs = s.beam_z_m
            for cx, cy, r0, _r02, r1, h in self._cones_s:
                if zs >= h:
                    continue
                # the cone itself, and (sonar_model.CONE_WALL_IMAGES) its mirror images in the four walls
                where = [(cx, cy)]
                if sonar_model.CONE_WALL_IMAGES:
                    where += [(2.0 * wx0 - cx, cy), (2.0 * wx1 - cx, cy), (cx, 2.0 * wy0 - cy), (cx, 2.0 * wy1 - cy)]
                cone = sonar_model.cone_echo_one(sox, soy, phi, where, r0 + (r1 - r0) / h * zs)
                if cone < rng_m:
                    rng_m, self._last_hit_name = cone, "cone"
        else:
            rng_m = self._cast_cone(sox, soy, bearing, half_deg, yaw)
        hit = self._last_hit_name
        if s.kind == "lidar" and hit == "cone" and self.rng.random() < s.dark_dropout:
            rng_m = BEAM_MAX_M
        if self.rng.random() < s.dropout:
            rng_m = BEAM_MAX_M
        if rng_m < BEAM_MAX_M:
            # An echo that bounced off a shiny surface: a real return reads falsely CLOSE...
            if s.misread_prob and self.rng.random() < s.misread_prob:
                rng_m = max(0.02, rng_m * self.rng.uniform(*s.misread_frac))
            # ...or (ultrasonic) a real return reads too LONG after a bounce at a slant
            elif s.phantom_prob and self.rng.random() < s.phantom_prob:
                rng_m *= self.rng.uniform(*s.phantom_long)
            rng_m = max(0.02, (rng_m * s.range_scale) + s.range_bias_m
                        + _g(self.rng, s.range_noise_m))
            if s.ring_min_cm and rng_m * 100.0 < s.ring_min_cm:   # the transducer's dead zone: the reading is unreliable
                rng_m = BEAM_MAX_M if self.rng.random() < 0.5 else s.ring_min_cm / 100.0
            if s.range_quant_m:
                rng_m = round(rng_m / s.range_quant_m) * s.range_quant_m
        elif self.rng.random() < s.phantom_prob:
            rng_m = self.rng.uniform(*s.phantom_cm) / 100.0
        if rng_m > s.max_range_m:                # beyond this sensor's real reach, so there is no echo
            rng_m = BEAM_MAX_M
        return min(rng_m, BEAM_MAX_M)

    def _roof_echo_m(self, bearing_deg: float) -> float:
        """How far the sonar's beam (its full cone) runs before it meets the raised rear roof, in m,
        or BEAM_MAX_M if it misses. Worked out in the robot's own frame."""
        from domain_randomization import ROOF_X0_M, ROOF_X1_M, ROOF_HW_M
        s = self.sen
        b = math.radians(bearing_deg)
        ox, oy = s.fwd_offset_m + s.arm_m * math.cos(b), s.arm_m * math.sin(b)
        best = BEAM_MAX_M
        steps = max(1, int(s.beam_half_deg))
        for k in range(-steps, steps + 1):
            a = b + math.radians(k * s.beam_half_deg / steps)
            dx, dy = math.cos(a), math.sin(a)
            t0, t1 = 0.0, BEAM_MAX_M
            for o, d, lo, hi in ((ox, dx, ROOF_X0_M, ROOF_X1_M), (oy, dy, -ROOF_HW_M, ROOF_HW_M)):
                if abs(d) < 1e-9:
                    if not lo <= o <= hi:
                        t0, t1 = 1.0, 0.0
                    continue
                ta, tb = sorted(((lo - o) / d, (hi - o) / d))
                t0, t1 = max(t0, ta), min(t1, tb)
            if t0 <= t1:
                best = min(best, max(t0, 0.02))
        return best

    def _scan_origin(self, bearing_deg: float, x: float = None, y: float = None,
                     yaw: float = None) -> tuple[float, float]:
        """The point in the room where the beam starts. The LiDAR pedestal or the ultrasonic head
        sits fwd_offset_m ahead of the robot's centre, and the spinning ultrasonic head travels
        another arm_m out along the direction it is pointing. By default it uses the current position."""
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
                   yaw: float = None, walls: bool = True, cones: bool = True) -> float:
        # This uses direct formulas for a ray meeting a circle and a ray meeting a box, in a plain
        # loop (14 cones and about 10 boxes are far too few for numpy to be worth using). The ray
        # starts at the SCAN start point (ox, oy), not at the robot's centre; see beam_reading.
        # It casts a fan of rays across the width of the beam and keeps the nearest hit. That
        # mirrors the real sensors, which report the closest return anywhere in the beam. (The
        # LiDAR's sample() takes the smallest value over +-4 degrees. The ultrasonic sensor
        # is a wide cone in real life.) The rays are about 3.5 degrees apart: 3 rays for the LiDAR
        # fan, and 9 across the 14-degree half-width of the ultrasonic beam.
        if half_deg <= 0.6:
            offs = (0.0,)
        else:
            n = max(1, int(half_deg / 3.5 + 0.999))
            offs = tuple(half_deg * k / n for k in range(-n, n + 1))
        best = BEAM_MAX_M
        self._last_hit_name = ""
        x0, y0 = ox, oy
        yaw = self.yaw if yaw is None else yaw
        cones, boxes, wall_sb = (self._cones_s if cones else ()), self._boxes_s, self.wall_setback
        rad, cos, sin, sqrt = math.radians, math.cos, math.sin, math.sqrt
        INF = math.inf
        zs = self.sen.beam_z_m
        sonar = self.sen.kind == "sonar"
        tan_pitch = math.tan(rad(self.sen.pitch_deg))
        tan_half = math.tan(rad(half_deg))
        # Each cone narrows towards the top, so the circle a beam meets depends on height.
        #  LiDAR: a thin beam with a scattered return. It uses the cone's radius at the height
        #   of the beam where it arrives (the scanning level tilts by pitch_deg).
        #  Ultrasonic: a smooth cone-shaped beam. The first echo comes from the nearest point
        #   of the cone's surface inside the beam. On a smooth surface that is also the point
        #   where the sound reflects straight back. The ray then meets the circle whose radius
        #   makes its horizontal distance equal that slanted distance.
        eff = []
        for cx, cy, r0, _r02, r1, h in cones:
            if zs >= h:
                eff.append(-1.0)
                continue
            k = (r1 - r0) / h                                    # how the radius changes with height (zero or less)
            if not sonar:
                eff.append(r0 + k * zs)
                continue
            D = sqrt((x0 - cx) ** 2 + (y0 - cy) ** 2)
            L = sqrt(h * h + (r0 - r1) ** 2)
            dist = ((D - r0) * h + zs * (r0 - r1)) / L           # the distance to the slanted side
            zf = zs - dist * (r0 - r1) / L                       # the height of the nearest point on it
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
            if (zs - pz) > gap * tan_half:                       # the nearest point is below the beam
                sh = (D - r0 - k * zs) / (1.0 - k * tan_half)    # where the lower edge of the beam meets it
                slant = sh / math.cos(rad(half_deg))
            else:
                slant = sqrt(gap * gap + (zs - pz) ** 2)
            eff.append(D - slant)
        # Trace each thin line of the beam's fan. For each line, find where it first meets a
        # cone (where a line crosses a circle), a piece of clutter (where a line enters a
        # box), and a wall, and keep the nearest of all of them.
        for off in offs:
            ang = yaw + rad(bearing_deg + off)
            dx, dy = cos(ang), sin(ang)

            for (cx, cy, r0, _r02, r1, h), re in zip(cones, eff):   # the ray against each cone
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
                if not sonar and tan_pitch:                     # a tilted scanning level: work it out again at the height where the beam arrives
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

            for bx, by, bc, bs, bhx, bhy, tall in boxes:         # the ray against each piece of clutter (in the box's own frame)
                if not tall:                                     # shorter than the beam, so the sensor does not see it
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
                else:                                            # the ray is parallel to the x edges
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

            if wall_sb and walls:
                wall = _ray_walls(x0, y0, dx, dy, self.bounds, wall_sb)
                if wall is not None and wall < best:
                    best, self._last_hit_name = wall, "wall"
        return best

    # -- outcomes ------------------------------------------------- #
    def _dists(self) -> tuple[float, float]:
        """The smallest gap between the robot's outline (footprint.py) and the cones, and
        between the outline and the clutter. A value of 0 or less means they touch. Cones are
        tested against the full outline (the plate, the wheels, the caster, and the circle swept
        by the ultrasonic head if fitted), because in the real run, whatever part touches the cone
        counts (it is scored from the video). Clutter is tested against a circle around the whole
        outline (there is none on the standard course). It returns the two smallest gaps."""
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
        # The whole robot outline is inside the target circle. This calls the same
        # footprint.inside_disc as the robot's course.in_goal, so "looks parked in the target" means success
        return footprint.inside_disc(self.x, self.y, self.yaw, self.sen.kind,
                                     self.goal_x, self.goal_y, self.goal_r)

    def min_clearance_m(self) -> float:
        return self._min_dc if self._min_dc > 0.0 else 0.0

    def collided(self) -> bool:
        return self._min_dc <= 0.0 or self._min_db <= 0.0

    def out_of_bounds(self) -> bool:
        """True if the robot outline touches a wall around the edge. (The closed arena has a wall on
        all four sides, wall_setback out from the taped outline.) It is scored like touching a cone: a failure."""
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
    """The nearest hit on whichever sides of the outline really have a wall behind them.
    setback[side] is the gap in metres, or None for an open side."""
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


class _SimMotors:
    """The simulated motor driver, seen by MotorFeedbackDrive exactly as it sees motors.Drive:
    set_wheel_power applies the same clip and minimum moving power, and stop sets both to 0."""
    simulate = True                       # MotorFeedbackDrive: learn nothing and save nothing in the sim

    def __init__(self, world):
        self._w = world

    def set_wheel_power(self, left, right):
        self._w._wheel_power = (floor_power(max(-1.0, min(1.0, float(left)))),
                                floor_power(max(-1.0, min(1.0, float(right)))))

    def stop(self):
        self._w._wheel_power = (0.0, 0.0)


class _SimWheelSensors:
    """The simulated odometry, seen by MotorFeedbackDrive as it sees odometry.Odometry: each
    wheel's speed from whole encoder counts, and the gyro's measured turn rate."""

    def __init__(self, world):
        self._w = world

    def wheel_speeds(self):
        return self._w._ovl, self._w._ovr

    def motion_feedback(self):
        return self._w._ovl, self._w._ovr, self._w._gyro_meas
