"""
domain_randomization.py -- the random variations that close the gap between the
simulation and the real robot.

`sim/rl/env.py` uses the parameter table directly. The helper functions are also available to
other simulators that need the same sensor and timing models. The active standard course uses
identical cones, so soft-target absorption is disabled for that configuration.

The model covers normal operating variation, not faults caused by damaged hardware or incorrect
wiring.

MODELLED (the normal physics of $200 of hardware):
  - LiDAR: distance noise, missed returns, angle error, variation in the head's turn speed
    (which sets the delay), dark low-reflectivity surfaces that swallow the beam, and a
    pedestal that is not perfectly level
  - Ultrasonic: a wide beam that reports the nearest thing in the cone, no echo off angled
    surfaces, soft foam that absorbs sound, echoes that bounce off two surfaces (ghost echoes),
    ringing and a dead zone in the transducer, slack in the servo, and a speed of sound that
    changes with the room temperature
  - Body: shaking of the chassis blurs both sensors while it moves, gear cogging causes small
    random changes in speed and heading, and a slight constant pull to one side (the two
    wheels differ a little in diameter)
  - Timing: delay in the control loop, with occasional bigger delays from the operating system
  - Set-up: sensor height within +-5 mm, error in the start direction, a leftover weight
    difference within the +-10 g limit, and obstacles that are not taped down perfectly
  - Drift WITHIN a session: battery sag weakens the motors from run to run, and floor dust
    changes the grip

NOT MODELLED, on purpose (these mean the build is wrong; fix the robot, not the simulation):
the Pi restarting from motor current, electrical interference on the echo wire from a bad
ground, loose connectors that cut in and out, a wheel falling off, a dead sensor, and a battery
below 7.2 V (the procedure forbids running it).

How to use it:
    from domain_randomization import sample, PINNED, lidar_postprocess, \\
        sonar_postprocess, drive_postprocess, latency_ms, scan_period_s, \\
        sonar_period_s
    cfg = sample(seed=ep, run_idx=ep % 10, n_runs=10, build_seed=ep // 10)
    cfg = PINNED                                # the "perfect simulation" baseline

    python sim/domain_randomization.py --schema
    python sim/domain_randomization.py --n 3
"""

from __future__ import annotations

import argparse
import math
import random
from types import SimpleNamespace

# name: (low, high, kind, description)
#   kind "run"   -> drawn fresh for every run
#        "build" -> fixed for a block of runs with the same physical assembly (a session)
#        "drift" -> a steady trend across a session (0 up to the value, scaled by how far through the session we are)
#        "world" -> set once in the world file; it varies between whole simulation campaigns
RANGES: dict[str, tuple[float, float, str, str]] = {
    # ---- LiDAR: the sensor's normal physics ----
    "lidar_range_noise_m":     (0.005, 0.030, "run",   "random noise (standard deviation, in metres) on each LiDAR reading; the datasheet says about 0.01, and 0.045 at most"),
    "lidar_dropout_frac":      (0.005, 0.040, "run",   "the share of LiDAR points that get no return"),
    "lidar_misread_prob":      (0.005, 0.030, "run",   "the chance that a REAL return reads falsely CLOSE off a shiny surface (a bounce). The false distance is the true distance times a random number from 0.1 to 0.6"),
    "lidar_dark_dropout":      (0.10,  0.55,  "run",   "the EXTRA chance of no return when a ray hits a dark obstacle that reflects little light"),
    "lidar_angle_jitter_deg":  (0.2,   2.0,   "run",   "the angle error on each scan (degrees); the datasheet says 2 or less"),
    "lidar_scan_hz":           (7.0,   12.0,  "run",   "the head's turn speed (turns per second); the datasheet says 5 to 13. It sets how old a reading is"),
    "lidar_pitch_err_deg":     (-1.5,  1.5,   "build", "the printed pedestal is not perfectly level, so the scanning level tilts"),

    # ---- Ultrasonic: the sensor's normal physics ----
    "sonar_half_angle_deg":    (11.0,  18.0,  "run",   "the HC-SR04's effective beam half-width (degrees)"),
    "sonar_absorb_dropout":    (0.10,  0.70,  "run",   "the chance of no echo off the foam block  [LEGACY: the 3-obstacle course only]"),
    "sonar_multipath_prob":    (0.02,  0.12,  "run",   "the chance of a ghost echo: the reading comes out 1.3 to 2.2 times too long (sometimes too short)"),
    "sonar_ring_min_cm":       (3.0,   6.0,   "run",   "the transducer keeps ringing just after a ping (a dead zone); anything closer than this is unreliable"),
    "sonar_spin_hz":           (0.85,  1.20,  "run",   "the head's turn speed (turns per second); MEASURED 0.91 to 1.13 on the real FS90R (it speeds up a little as it warms). Centred on sensors.SONAR_SPIN_HZ"),
    "sonar_spin_lumpy":        (0.00,  0.25,  "build", "how much the continuous servo's speed varies with the head's angle (cable and gear drag), as a fraction"),
    "sonar_spin_hitch_prob":   (0.000, 0.004, "run",   "the chance on each step that the head snags and stops for 50-200 ms (about one snag every 5-30 s at the top)"),
    "sonar_spin_wobble":       (0.00,  0.15,  "run",   "how much the time for one turn varies from turn to turn, as a fraction (the continuous-turn servo)"),
    "sonar_reverse_s":         (0.05,  0.30,  "run",   "the head sweeps back and forth: the servo's time to go from full speed one way to full speed the other. MEASURED 2026-12-06 on the robot: it overshoots the right edge by 22 deg and the left by 6 deg at ~2.5 turn-rounds a second, i.e. about 0.07 to 0.25 s"),
    "sonar_sweep_asym":        (-0.10, 0.10,  "build", "the continuous servo turns a little faster one way than the other: clockwise speed = anticlockwise x (1 + this). NOT MEASURED YET"),
    "encoder_ecc1_deg":        (0.0,   3.0,   "build", "the AS5600 magnet sits off the chip's centre: an angle error that repeats once per turn (degrees, peak)"),
    "encoder_ecc2_deg":        (0.0,   1.0,   "build", "the same, twice per turn (a tilted magnet or chip; degrees, peak)"),
    "encoder_angle_err_deg":   (0.3,   3.0,   "run",   "the error in the head's angle, from reading the AS5600, wobble in the slip ring, and delay"),
    "sos_temp_scale":          (0.982, 1.018, "build", "how the speed of sound changes with room temperature (10 to 28 C); the HC-SR04 assumes 20 C"),
    "sonar_blind_half_deg":    (2.5,   3.4,   "build", "the sound shadow of the angle-sensor gantry, straight behind (degrees, half-width); the 3D design says 2.74 (see hardware/params.SONAR_BLIND_HALF_DEG and verify_fit)"),

    # ---- the part of its own mount the LiDAR sees ----
    "lidar_blind_half_deg":    (0.0,   3.0,   "build", "the small blind slice where the LD19's cable leaves it (degrees, half-width)"),

    # ---- vibration: both sensors, and only while the robot is moving ----
    "vib_range_noise_m":       (0.000, 0.010, "run",   "extra shake in the distance from chassis vibration while driving or turning"),
    "vib_angle_noise_deg":     (0.0,   1.5,   "run",   "wobble in where the sensor points, from vibration while driving or turning"),

    # ---- the drive and the body ----
    "motor_gain":              (0.93,  1.08,  "run",   "the multiplier between commanded and actual speed. The robot is CALIBRATED, so only leftover build differences and battery level remain"),
    "motor_cog_noise":         (0.00,  0.06,  "run",   "ripple in the TT motors' pull: small random changes in speed and heading on each tick"),
    "heading_bias_deg_per_s":  (-0.6,  0.6,   "build", "the constant sideways pull left over AFTER the LEFT_TRIM and RIGHT_TRIM calibration in motors.py"),
    "floor_friction":          (0.55,  1.00,  "world", "grip between the wheels and the floor; set in the world file, and varied between campaigns"),
    "wheel_imbalance":         (-0.08, 0.08,  "build", "how much stronger the right TT motor is than the left (a fraction); the trims are 1.0, so the live wheel-speed feedback corrects it"),
    "deadband_imbalance":      (-0.04, 0.04,  "build", "how much stiffer the left gearbox is than the right (power units); one gearbox rubbed on the real robot"),
    "load_sag":                (0.00,  0.06,  "run",   "how far the pack's voltage (so motor strength) dips while both motors pull full power"),
    "motor_deadband":          (0.20,  0.29,  "build", "the motor power per wheel (0 to 1) below which friction in the TT gearbox swallows the command (measured on the real robot ~0.25-0.30; motors.MIN_MOVING_POWER lifts every moving command above it)"),
    # (There is no turn_stiction or turn_scrub term. A robot with two driven wheels and a free
    #  front caster has no tyre scrub. If the real caster ever shows sticking, add a limited term then.)

    # ---- timing ----
    "control_latency_ms":      (20.0,  90.0,  "run",   "the usual delay of the loop that scans, decides and acts (milliseconds)"),
    "latency_tail_prob":       (0.02,  0.10,  "run",   "the chance that a loop step is 2 to 4 times slower (the Linux scheduler)"),

    # ---- set-up tolerances (fixed for each build) ----
    # (each of these four ranges is centred on the built value in hardware/params.py; verify_fit.py checks it)
    "sensor_mount_height_m":   (0.096, 0.106, "build", "the real height of the sensor level (metres); the usual value is 0.101, and it varies with printing and assembly"),
    "lidar_fwd_offset_m":      (0.0785, 0.0885, "build", "how far ahead of the driven axle the LiDAR scan starts (FRONT_MOUNT_CENTER_X = 83.5 mm; MEASURE this)"),
    "sonar_fwd_offset_m":      (0.0785, 0.0885, "build", "how far ahead of the driven axle the ultrasonic head's spin axis is. It uses the same front mount as the LiDAR (FRONT_MOUNT_CENTER_X = 83.5 mm)"),
    "sonar_arm_m":             (0.0453, 0.0513, "build", "how far the HC-SR04 transducer is from the spin axis (SONAR_ARM_RADIUS = 48.3 mm, in us_extender). The ping starts from a point that travels round this circle"),
    "start_yaw_noise_deg":     (0.0,   2.0,   "run",   "the error in the start direction when the robot is put down (degrees)"),
    "mass_delta_g":            (-10.0, 10.0,  "build", "the leftover weight difference between the LiDAR build and the ultrasonic build, within the +-10 g limit"),

    # ---- the course ----
    "obstacle_pos_noise_m":    (0.00,  0.03,  "run",   "how far each obstacle's position varies, on each axis (metres)"),
    "obstacle_yaw_noise_deg":  (0.0,   5.0,   "run",   "how far each obstacle's direction varies (degrees)"),

    # ---- the room: a closed 12 by 20 ft coroplast arena. A wall stands on all four sides, right
    #      at the taped edge, with no openings. Only slack from building it varies the gap. ----
    "venue_wall_setback_m":    (0.0,   0.03,  "build", "the gap from the taped edge to the coroplast wall (metres); this is just slack from building it"),

    # ---- drift during a session (a trend, scaled by how far through the session we are, 0 to 1) ----
    "drift_battery":           (0.00,  0.10,  "drift", "the motors weaken (motor_gain falls) by up to this fraction across a session"),
    "drift_friction":          (0.00,  0.08,  "drift", "the floor grip changes by up to this fraction across a session (dust)"),
}

# The "perfect simulation": the usual values, with zero noise
_PINNED = {
    "lidar_range_noise_m": 0.0, "lidar_dropout_frac": 0.0, "lidar_misread_prob": 0.0, "lidar_dark_dropout": 0.0,
    "lidar_angle_jitter_deg": 0.0, "lidar_scan_hz": 10.0, "lidar_pitch_err_deg": 0.0,
    "sonar_half_angle_deg": 14.0, "sonar_absorb_dropout": 0.0,
    "sonar_multipath_prob": 0.0, "sonar_ring_min_cm": 2.0,
    "sonar_spin_hz": 1.0, "sonar_spin_wobble": 0.0, "encoder_angle_err_deg": 0.0,
    "sonar_reverse_s": 0.08, "sonar_sweep_asym": 0.0,
    "sonar_spin_lumpy": 0.0, "sonar_spin_hitch_prob": 0.0,
    "encoder_ecc1_deg": 0.0, "encoder_ecc2_deg": 0.0,
    "sos_temp_scale": 1.0,
    # The blind slice is part of the BUILD, not noise. So the usual shadow stays ON even
    # in the "perfect simulation" baseline (the angle-sensor gantry is physically there in every run).
    "sonar_blind_half_deg": 2.74, "lidar_blind_half_deg": 0.0,
    "vib_range_noise_m": 0.0, "vib_angle_noise_deg": 0.0,
    "motor_gain": 1.0, "motor_cog_noise": 0.0, "heading_bias_deg_per_s": 0.0,
    "floor_friction": 0.9,
    "motor_deadband": 0.0,
    "wheel_imbalance": 0.0, "deadband_imbalance": 0.0, "load_sag": 0.0,
    "control_latency_ms": 20.0, "latency_tail_prob": 0.0,
    "sensor_mount_height_m": 0.101, "start_yaw_noise_deg": 0.0, "mass_delta_g": 0.0,
    "lidar_fwd_offset_m": 0.0835, "sonar_fwd_offset_m": 0.0835, "sonar_arm_m": 0.0483,
    "obstacle_pos_noise_m": 0.0, "obstacle_yaw_noise_deg": 0.0,
    "venue_wall_setback_m": 0.0,
    "drift_battery": 0.0, "drift_friction": 0.0,
}
PINNED = SimpleNamespace(**_PINNED)

# The centre, in the robot's own frame, of the slice where each sensor sees its own mount.
# 180 degrees is straight behind (towards the robot's body, where the nearest real obstacle is
# farthest away). The half-width is one of the random factors above. env.py and world2d.py blank
# out the beam inside it, and src/robot/sensors.py blanks out the identical angles on the real
# robot, so there is no gap between the simulation and the robot.
SONAR_BLIND_CENTER_DEG = 180.0
LIDAR_BLIND_CENTER_DEG = 180.0
# The rear roof rises above the sensor plane behind the head, so both sensors see the robot
# over a wide arc straight behind.
# The robot and the simulation blank out that arc (no reading), exactly like the gantry slice.
# hardware/params.rear_roof_shadow_half_deg() works these out; tests/test_rear_roof.py checks them.
ROOF_BLIND_HALF_DEG_LIDAR = 41.0
ROOF_BLIND_HALF_DEG_SONAR = 56.4
LD19_WINDOW_DEG = 4               # src/robot/sensor_timing.LD19_WINDOW_DEG (tests check they match)
LIDAR_ROOF_BLANK_DEG = ROOF_BLIND_HALF_DEG_LIDAR + LD19_WINDOW_DEG   # = sensors.LIDAR_BLIND_EFF_DEG

# THE SHARED FIELD OF VIEW. Measured 2026-12-02 on the assembled robot, in open space: the
# ultrasonic head hears the robot ITSELF (the raised rear roof, and something on its right side)
# from +103 degrees round the back to -77 degrees (with the head's angle offset corrected to 26.5). Its readings there are thrown away. So that the
# two sensors see exactly the same part of the room (a fair comparison; Micah's decision), the LiDAR
# is blanked over the SAME arc. With 5 degrees of margin: from +98 anticlockwise round the back to
# +288 (= -72). It covers each sensor's own shadows (the roof arcs and the gantry slice). Equal to src/robot/sensors.FOV_BLIND_* (tests check it).
FOV_BLIND_FROM_DEG, FOV_BLIND_TO_DEG = 98.0, 288.0
FOV_BLIND_CENTER_DEG = (FOV_BLIND_FROM_DEG + FOV_BLIND_TO_DEG) / 2.0      # 193
FOV_BLIND_HALF_DEG = (FOV_BLIND_TO_DEG - FOV_BLIND_FROM_DEG) / 2.0        # 95
# The raised rear roof, in the robot's frame (m, origin at the middle of the driven axle). The
# sonar's pings in the blind arc echo off it, quickly, exactly as on the robot (hardware/params.py).
ROOF_X0_M, ROOF_X1_M, ROOF_HW_M = -0.0735, 0.024, 0.0478


def sample(seed: int | None = None, run_idx: int = 0, n_runs: int = 10,
           build_seed: int | None = None) -> SimpleNamespace:
    """The parameters for one run. Values of kind `build` are drawn from build_seed, so
    they stay the same across a session. Values of kind `drift` are scaled by
    run_idx / n_runs."""
    r_run = random.Random(seed)
    r_build = random.Random(build_seed if build_seed is not None else seed)
    frac = 0.0 if n_runs <= 1 else run_idx / (n_runs - 1)

    out: dict[str, float] = {}
    for k, (lo, hi, kind, _d) in RANGES.items():
        if kind == "build":
            out[k] = r_build.uniform(lo, hi)
        elif kind == "drift":
            out[k] = r_build.uniform(lo, hi) * frac        # 0 at run 0, and the full value by the end
        else:                                              # run / world
            out[k] = r_run.uniform(lo, hi)
    return SimpleNamespace(**out)


# --------------------------------------------------------------------------- #
# helpers
# --------------------------------------------------------------------------- #
def _g(rng: random.Random, sigma: float) -> float:
    return rng.gauss(0.0, sigma) if sigma and sigma > 0 else 0.0


def latency_ms(cfg, rng: random.Random) -> float:
    v = cfg.control_latency_ms
    if rng.random() < cfg.latency_tail_prob:
        v *= rng.uniform(2.0, 4.0)
    return v


def scan_period_s(cfg) -> float:
    """How often the LiDAR refreshes, from its (randomly varied) head speed."""
    return 1.0 / max(cfg.lidar_scan_hz, 1.0)


def sonar_period_s(cfg, rng: random.Random) -> float:
    """The time for one turn of the spinning ultrasonic head, including the wobble in the continuous-turn servo's speed."""
    hz = cfg.sonar_spin_hz * (1.0 + _g(rng, cfg.sonar_spin_wobble))
    return 1.0 / max(hz, 0.3)


# --------------------------------------------------------------------------- #
# The post-processing of the sensors and the drive. The Webots controller and the ROS 2 node SHARE
# it, so the "physics layer" lives in exactly one place.
# --------------------------------------------------------------------------- #
CLEAR_CM = 1200.0
SONAR_MAX_CM = 400.0


def lidar_postprocess(pairs, cfg, moving: bool, rng: random.Random,
                      dark_bearing_deg: float | None = None):
    """`pairs` is a list of (angle in degrees, distance in cm) taken from the clean simulated
    LiDAR. It returns a new list with realistic noise, dropouts and shake applied."""
    out = []
    pitch = math.radians(cfg.lidar_pitch_err_deg)
    blind = FOV_BLIND_HALF_DEG                       # the shared field of view (covers the roof arc)
    for a, d in pairs:
        # The LD19 sees its own cable exit in this slice, so there is no return
        if blind and abs((a - FOV_BLIND_CENTER_DEG + 180) % 360 - 180) <= blind:
            out.append((a, CLEAR_CM))
            continue
        clear = d >= CLEAR_CM
        # a lost return
        p_drop = cfg.lidar_dropout_frac
        if (dark_bearing_deg is not None
                and abs((a - dark_bearing_deg + 180) % 360 - 180) <= 18.0):
            p_drop += cfg.lidar_dark_dropout
        if rng.random() < p_drop:
            out.append((a, CLEAR_CM))
            continue
        if clear:
            out.append((a, CLEAR_CM))
            continue
        # a bounce off a shiny surface: a real return reads falsely CLOSE
        if rng.random() < getattr(cfg, "lidar_misread_prob", 0.0):
            d *= rng.uniform(0.1, 0.6)
        # distance: sensor noise, plus vibration (only while moving), plus a tiny error from the tilt
        d = d / max(math.cos(pitch), 0.9)
        d += _g(rng, cfg.lidar_range_noise_m * 100.0)
        if moving:
            d += _g(rng, cfg.vib_range_noise_m * 100.0)
        # angle: the datasheet's shake, plus vibration wobble (decide() sorts the readings again by this angle)
        aa = a + _g(rng, cfg.lidar_angle_jitter_deg)
        if moving:
            aa += _g(rng, cfg.vib_angle_noise_deg)
        out.append((aa, max(d, 2.0)))
    return out


def sonar_postprocess(angle_meas_deg: float, dist_m, cfg, moving: bool,
                      rng: random.Random, *, hard_angled: bool = False,
                      soft: bool = False, no_echo: bool = False):
    """One HC-SR04 reading from the spinning head. `angle_meas_deg` is the angle from the
    angle sensor at the moment of the ping. dist_m may be None or a large number for "no echo".
    It returns (the angle actually used in degrees, the distance in cm)."""
    eff_angle = angle_meas_deg + _g(rng, cfg.encoder_angle_err_deg)
    if moving:
        eff_angle += _g(rng, cfg.vib_angle_noise_deg)

    _blind = FOV_BLIND_HALF_DEG                      # the shared field of view (covers the gantry and roof)
    lost = (no_echo or dist_m is None or dist_m >= 3.99
            or (hard_angled and rng.random() < getattr(cfg, "sonar_specular_dropout", 0.0))
            or (soft and rng.random() < cfg.sonar_absorb_dropout)
            # the blind slice: the angle-sensor gantry, a fixed arc behind the robot, in the robot's frame
            or (_blind and abs((angle_meas_deg - FOV_BLIND_CENTER_DEG + 180) % 360 - 180) <= _blind))
    if lost:
        # Ringing can still cause a false near reading just after a ping
        if rng.random() < cfg.sonar_multipath_prob * 0.4:
            return eff_angle, cfg.sonar_ring_min_cm + rng.uniform(0.0, 3.0)
        return eff_angle, SONAR_MAX_CM

    d_cm = dist_m * 100.0 * cfg.sos_temp_scale
    if rng.random() < cfg.sonar_multipath_prob:
        d_cm *= rng.uniform(1.3, 2.2) if rng.random() < 0.8 else rng.uniform(0.5, 0.8)
    d_cm += _g(rng, 0.3)                                  # about 3 mm of noise at best
    if moving:
        d_cm += _g(rng, cfg.vib_range_noise_m * 50.0)
    if d_cm < cfg.sonar_ring_min_cm:                      # inside the dead zone
        return eff_angle, SONAR_MAX_CM
    return eff_angle, max(d_cm, 2.0)


def drive_postprocess(lin_mps: float, ang_rps: float, cfg, run_frac: float,
                      rng: random.Random):
    """Applies battery sag and drift, small random changes from motor ripple, and a constant sideways pull."""
    gain = cfg.motor_gain * (1.0 - cfg.drift_battery * run_frac)
    lin = lin_mps * gain * (1.0 + _g(rng, cfg.motor_cog_noise))
    ang = ang_rps + _g(rng, cfg.motor_cog_noise * 2.0)
    if lin_mps > 0.0:
        ang += math.radians(cfg.heading_bias_deg_per_s)
    return lin, ang


def effective_friction(cfg, run_frac: float) -> float:
    return cfg.floor_friction * (1.0 - cfg.drift_friction * run_frac)


# --------------------------------------------------------------------------- #
# The fixed course, in metres: (ahead is +x, left is +y, direction in degrees). It matches docs/procedure.md
# --------------------------------------------------------------------------- #
COURSE = {
    "obstacle_A_box":   (0.60, 0.00, 0.0),
    "obstacle_B_foam":  (1.20, 0.30, 0.0),
    "obstacle_C_board": (1.60, -0.25, 35.0),
}
# Obstacle C is a dark clipboard. It reflects little light to the LiDAR, and it has a tilted, mirror-like face
DARK_OBSTACLE = "obstacle_C_board"
SOFT_OBSTACLE = "obstacle_B_foam"
ANGLED_OBSTACLE = "obstacle_C_board"


def beam_obstacle(rx, ry, ryaw_rad, sensor_angle_deg, course_abs,
                  half_angle_deg, max_m=2.5):
    """Works out which obstacle (if any) a sensor pointing at `sensor_angle_deg` (in the robot's
    frame, positive to the left) is looking at. It returns (name, distance in m), or (None, None)."""
    world_ang = ryaw_rad + math.radians(sensor_angle_deg)
    best = (None, None)
    for name, (ox, oy) in course_abs.items():
        dx, dy = ox - rx, oy - ry
        rng = math.hypot(dx, dy)
        if rng > max_m:
            continue
        bearing = math.atan2(dy, dx)
        off = abs((bearing - world_ang + math.pi) % (2 * math.pi) - math.pi)
        if math.degrees(off) <= half_angle_deg and (best[1] is None or rng < best[1]):
            best = (name, rng)
    return best


def randomized_course(cfg, seed: int | None = None) -> dict[str, tuple]:
    rng = random.Random(seed)
    out = {}
    for name, (x, y, yaw) in COURSE.items():
        out[name] = (
            x + rng.uniform(-cfg.obstacle_pos_noise_m, cfg.obstacle_pos_noise_m),
            y + rng.uniform(-cfg.obstacle_pos_noise_m, cfg.obstacle_pos_noise_m),
            yaw + rng.uniform(-cfg.obstacle_yaw_noise_deg, cfg.obstacle_yaw_noise_deg),
        )
    return out


# --------------------------------------------------------------------------- #
def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=0, help="print N random samples")
    ap.add_argument("--schema", action="store_true")
    args = ap.parse_args()

    if args.schema or args.n == 0:
        print(f"{'parameter':24s} {'low':>8s} {'high':>8s}  {'kind':6s} description")
        print("-" * 110)
        for k, (lo, hi, kind, d) in RANGES.items():
            print(f"{k:24s} {lo:8.3f} {hi:8.3f}  {kind:6s} {d}")
        print(f"\n{len(RANGES)} factors.  "
              f"run={sum(1 for v in RANGES.values() if v[2]=='run')}  "
              f"build={sum(1 for v in RANGES.values() if v[2]=='build')}  "
              f"drift={sum(1 for v in RANGES.values() if v[2]=='drift')}  "
              f"world={sum(1 for v in RANGES.values() if v[2]=='world')}")
        print("\nNOT modelled on purpose (a broken build, not physics): the Pi restarting "
              "from motor current, interference from a bad ground, loose connectors, a dead sensor, "
              "a wheel falling off, a battery below 7.2 V.")

    for i in range(args.n):
        c = sample(seed=i, run_idx=i % 10, n_runs=10, build_seed=i // 10)
        print(f"\n--- seed={i} (run {i % 10}/10, build {i // 10}) ---")
        for k in RANGES:
            print(f"  {k:24s} {getattr(c, k):+.4f}")


if __name__ == "__main__":
    main()
