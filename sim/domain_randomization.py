"""
domain_randomization.py -- close the real-to-sim gap for the companion study.

STATUS (2026-09-01): the scalar factor TABLE + sample()/PINNED + the postprocess
helpers (lidar_postprocess, sonar_postprocess, latency_ms, scan_period_s,
sonar_period_s) are CURRENT -- sim/rl/env.py consumes the factors directly, and
the Gazebo companion (sim/ros2_ws/.../avoider_node.py) calls the postprocess
helpers on its live readings.  The 3-obstacle COURSE helpers lower down
(randomized_course, beam_obstacle, COURSE, SOFT_OBSTACLE, ANGLED_OBSTACLE, and
the sonar_absorb_dropout factor) are LEGACY -- only the un-ported Webots
controller (sim/controllers/avoider/avoider.py) still calls them.  The hero
course is 14 identical cones: no soft/angled targets, so absorb_dropout is 0.

Philosophy (per the project owner): model **everything a correctly built, cheap
robot really does experience**, and model NOTHING that would only happen on a
broken or badly wired robot.

MODELLED (normal physics of $200 of hardware):
  - LiDAR: range noise, missed returns, angular error, rotor-speed (= latency)
    variation, low-reflectivity ("dark") surfaces eating the beam, a mast that
    isn't perfectly level
  - Ultrasonic: wide-beam min-of-cone, no-echo off angled surfaces, absorption
    by foam, multipath / ghost echoes, transducer ringing / dead-zone, servo
    backlash, speed-of-sound drift with room temperature
  - Body: chassis vibration smearing both sensors while moving, gear-cogging
    speed/heading micro-noise, a slight constant veer (wheel-diameter mismatch)
  - Timing: control-loop latency with occasional scheduler spikes
  - Setup: sensor mount height +-5 mm, start-heading error, residual mass
    mismatch within the +-10 g spec, obstacles not taped down perfectly
  - Drift WITHIN a session: battery sag fades motor power run-to-run; floor dust
    changes friction

NOT MODELLED on purpose (these mean the build is wrong -- fix the robot, not the
sim): Pi brown-outs / resets from motor current, EMI spikes on the echo line
from a bad ground, intermittent loose connectors, a wheel falling off, a dead
sensor, a battery below 7.2 V (the protocol forbids running it).

Usage:
    from domain_randomization import sample, PINNED, lidar_postprocess, \\
        sonar_postprocess, drive_postprocess, latency_ms, scan_period_s, \\
        sonar_period_s
    cfg = sample(seed=ep, run_idx=ep % 10, n_runs=10, build_seed=ep // 10)
    cfg = PINNED                                # the "perfect sim" baseline

    python sim/domain_randomization.py --schema
    python sim/domain_randomization.py --n 3
"""

from __future__ import annotations

import argparse
import math
import random
from types import SimpleNamespace

# name: (low, high, kind, description)
#   kind "run"   -> fresh every episode
#        "build" -> fixed for a block of runs with the same physical assembly (a session)
#        "drift" -> a trend applied across a session (0 -> value, scaled by run fraction)
#        "world" -> set once in the world file; vary between whole sim campaigns
RANGES: dict[str, tuple[float, float, str, str]] = {
    # ---- LiDAR: normal sensor physics ----
    "lidar_range_noise_m":     (0.005, 0.030, "run",   "gaussian sigma on each LiDAR return (m); datasheet std ~0.01, max 0.045"),
    "lidar_dropout_frac":      (0.005, 0.040, "run",   "fraction of LiDAR points with no return"),
    "lidar_misread_prob":      (0.005, 0.030, "run",   "P(a VALID return reads falsely CLOSE off a glossy/reflective surface: multipath). ghost = true range * U(0.1, 0.6)"),
    "lidar_dark_dropout":      (0.10,  0.55,  "run",   "EXTRA no-return prob for rays hitting a low-reflectivity (dark) obstacle"),
    "lidar_angle_jitter_deg":  (0.2,   2.0,   "run",   "per-scan angular error (deg); datasheet <= 2"),
    "lidar_scan_hz":           (7.0,   12.0,  "run",   "rotor speed (Hz); datasheet 5-13 -> sets the effective scan latency"),
    "lidar_pitch_err_deg":     (-1.5,  1.5,   "build", "printed mast not perfectly level -> scan plane tilt"),

    # ---- Ultrasonic: normal sensor physics ----
    "sonar_half_angle_deg":    (11.0,  18.0,  "run",   "HC-SR04 effective beam half-angle (deg)"),
    "sonar_absorb_dropout":    (0.10,  0.70,  "run",   "P(no echo) off the foam block  [LEGACY 3-obstacle course only]"),
    "sonar_multipath_prob":    (0.02,  0.12,  "run",   "P(ghost echo): reading lands 1.3-2.2x long (occasionally short)"),
    "sonar_ring_min_cm":       (3.0,   6.0,   "run",   "transducer ringing / dead-zone floor; closer than this is unreliable"),
    "sonar_spin_hz":           (0.9,   1.6,   "run",   "rotor speed (rev/s); CR servos hold speed poorly"),
    "sonar_spin_wobble":       (0.00,  0.15,  "run",   "fractional rev-to-rev period jitter of the CR servo"),
    "encoder_angle_err_deg":   (0.3,   3.0,   "run",   "AS5600 read + slip-ring wobble + latency -> rotor-angle error"),
    "sos_temp_scale":          (0.982, 1.018, "build", "speed-of-sound scale vs room temp (10-28 C); HC-SR04 assumes 20 C"),
    "sonar_blind_half_deg":    (3.2,   4.3,   "build", "encoder-post acoustic shadow, dead astern (deg, half-angle); CAD nominal 3.75, hardware/params.SONAR_BLIND_HALF_DEG + verify_fit"),

    # ---- LiDAR self-occlusion ----
    "lidar_blind_half_deg":    (0.0,   3.0,   "build", "LD19 ribbon-exit blind sector (deg, half-angle); small"),

    # ---- vibration: both sensors, only while the robot is moving ----
    "vib_range_noise_m":       (0.000, 0.010, "run",   "extra range jitter from chassis vibration when driving/turning"),
    "vib_angle_noise_deg":     (0.0,   1.5,   "run",   "sensor aim wobble from vibration when driving/turning"),

    # ---- drivetrain / body ----
    "motor_gain":              (0.93,  1.08,  "run",   "commanded-vs-actual speed multiplier -- CALIBRATED robot: residual build + battery-level spread only"),
    "motor_cog_noise":         (0.00,  0.06,  "run",   "TT-motor torque ripple: per-tick speed & heading micro-noise"),
    "heading_bias_deg_per_s":  (-0.6,  0.6,   "build", "residual constant veer AFTER the motors.py LEFT/RIGHT_TRIM calibration"),
    "floor_friction":          (0.55,  1.00,  "world", "wheel-ground friction; set in the world file, vary between campaigns"),
    "motor_deadband":          (0.04,  0.14,  "build", "per-wheel PWM duty below which the TT gearbox stiction eats the command (0..1 duty)"),
    "turn_stiction_radps":     (0.03,  0.14,  "build", "skid-steer: |yaw rate| below this won't break the tyres loose -> no rotation"),
    "turn_scrub_s_per_rad":    (0.03,  0.16,  "run",   "skid-steer: forward speed lost per rad/s of turn (tyre scrub), on top of the wheel-duty clip"),

    # ---- timing ----
    "control_latency_ms":      (20.0,  90.0,  "run",   "nominal scan -> decide -> act loop delay (ms)"),
    "latency_tail_prob":       (0.02,  0.10,  "run",   "P(a loop tick is 2-4x slower: Linux scheduler)"),

    # ---- setup tolerances (fixed per build) ----
    "sensor_mount_height_m":   (0.090, 0.100, "build", "actual sensor-plane height (m); nominal 0.095, print + assembly"),
    "lidar_fwd_offset_m":      (0.050, 0.060, "build", "LiDAR scan origin ahead of robot centre (mast at X[31,79]mm, FIT_REPORT)"),
    "sonar_fwd_offset_m":      (0.028, 0.040, "build", "spinning-sonar turret centre ahead of robot centre"),
    "sonar_arm_m":             (0.050, 0.060, "build", "HC-SR04 head radius from the turret spin axis -- the ping origin orbits this circle"),
    "start_yaw_noise_deg":     (0.0,   2.0,   "run",   "start-heading error in the jig (deg)"),
    "mass_delta_g":            (-10.0, 10.0,  "build", "residual LiDAR-build vs ultrasonic-build mass gap, within the +-10 g spec"),

    # ---- course ----
    "obstacle_pos_noise_m":    (0.00,  0.03,  "run",   "per-obstacle position jitter, each axis (m)"),
    "obstacle_yaw_noise_deg":  (0.0,   5.0,   "run",   "per-obstacle heading jitter (deg)"),

    # ---- venue: a sealed 12x20 ft coroplast arena. A wall on all four sides, right
    #      at the taped boundary. No openings. Only build slop varies the gap. ----
    "venue_wall_setback_m":    (0.0,   0.03,  "build", "gap from the taped edge to the coroplast wall (m) -- just build slop"),

    # ---- within-session drift (trend, scaled by run fraction 0..1) ----
    "drift_battery":           (0.00,  0.10,  "drift", "motor_gain fades by up to this fraction across a session"),
    "drift_friction":          (0.00,  0.08,  "drift", "floor friction drifts by up to this fraction across a session (dust)"),
}

# the "perfect sim" -- nominal values, zero noise
_PINNED = {
    "lidar_range_noise_m": 0.0, "lidar_dropout_frac": 0.0, "lidar_misread_prob": 0.0, "lidar_dark_dropout": 0.0,
    "lidar_angle_jitter_deg": 0.0, "lidar_scan_hz": 10.0, "lidar_pitch_err_deg": 0.0,
    "sonar_half_angle_deg": 14.0, "sonar_absorb_dropout": 0.0,
    "sonar_multipath_prob": 0.0, "sonar_ring_min_cm": 2.0,
    "sonar_spin_hz": 1.25, "sonar_spin_wobble": 0.0, "encoder_angle_err_deg": 0.0,
    "sos_temp_scale": 1.0,
    # self-occlusion is STRUCTURAL, not noise -> the nominal shadow stays ON even
    # in the "perfect sim" baseline (the encoder post physically exists in every run).
    "sonar_blind_half_deg": 3.75, "lidar_blind_half_deg": 0.0,
    "vib_range_noise_m": 0.0, "vib_angle_noise_deg": 0.0,
    "motor_gain": 1.0, "motor_cog_noise": 0.0, "heading_bias_deg_per_s": 0.0,
    "floor_friction": 0.9,
    "motor_deadband": 0.0, "turn_stiction_radps": 0.0, "turn_scrub_s_per_rad": 0.0,
    "control_latency_ms": 20.0, "latency_tail_prob": 0.0,
    "sensor_mount_height_m": 0.095, "start_yaw_noise_deg": 0.0, "mass_delta_g": 0.0,
    "lidar_fwd_offset_m": 0.055, "sonar_fwd_offset_m": 0.034, "sonar_arm_m": 0.055,
    "obstacle_pos_noise_m": 0.0, "obstacle_yaw_noise_deg": 0.0,
    "venue_wall_setback_m": 0.0,
    "drift_battery": 0.0, "drift_friction": 0.0,
}
PINNED = SimpleNamespace(**_PINNED)

# Body-frame centre of each sensor's self-occlusion arc. 180 deg = dead astern
# (toward the robot body, where the nearest real obstacle is farthest). The
# half-angle is a DR factor above; env.py + world2d.py null the beam inside it,
# and src/robot/sensors.py nulls the identical arc on hardware (RTSG).
SONAR_BLIND_CENTER_DEG = 180.0
LIDAR_BLIND_CENTER_DEG = 180.0


def sample(seed: int | None = None, run_idx: int = 0, n_runs: int = 10,
           build_seed: int | None = None) -> SimpleNamespace:
    """One episode's parameters. `build`-kind values are drawn from build_seed so
    they stay constant across a session; `drift`-kind values are scaled by
    run_idx / n_runs."""
    r_run = random.Random(seed)
    r_build = random.Random(build_seed if build_seed is not None else seed)
    frac = 0.0 if n_runs <= 1 else run_idx / (n_runs - 1)

    out: dict[str, float] = {}
    for k, (lo, hi, kind, _d) in RANGES.items():
        if kind == "build":
            out[k] = r_build.uniform(lo, hi)
        elif kind == "drift":
            out[k] = r_build.uniform(lo, hi) * frac        # 0 at run 0 -> full by end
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
    """LiDAR effective refresh from its (randomised) rotor speed."""
    return 1.0 / max(cfg.lidar_scan_hz, 1.0)


def sonar_period_s(cfg, rng: random.Random) -> float:
    """One rotor revolution of the spinning sonar, with CR-servo speed wobble."""
    hz = cfg.sonar_spin_hz * (1.0 + _g(rng, cfg.sonar_spin_wobble))
    return 1.0 / max(hz, 0.3)


# --------------------------------------------------------------------------- #
# sensor + actuator post-processing -- SHARED by the Webots controller and the
# ROS 2 node so the "physics layer" lives in exactly one place.
# --------------------------------------------------------------------------- #
CLEAR_CM = 1200.0
SONAR_MAX_CM = 400.0


def lidar_postprocess(pairs, cfg, moving: bool, rng: random.Random,
                      dark_bearing_deg: float | None = None):
    """pairs: list[(angle_deg, dist_cm)] sampled from the clean sim LiDAR.
    Returns a new list with realistic noise / dropout / jitter applied."""
    out = []
    pitch = math.radians(cfg.lidar_pitch_err_deg)
    blind = getattr(cfg, "lidar_blind_half_deg", 0.0)
    for a, d in pairs:
        # self-occlusion: the LD19's own ribbon-exit sector -> no return
        if blind and abs((a - LIDAR_BLIND_CENTER_DEG + 180) % 360 - 180) <= blind:
            out.append((a, CLEAR_CM))
            continue
        clear = d >= CLEAR_CM
        # dropped return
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
        # multipath off a glossy surface -> a real return reads falsely CLOSE
        if rng.random() < getattr(cfg, "lidar_misread_prob", 0.0):
            d *= rng.uniform(0.1, 0.6)
        # range: sensor noise + vibration (only moving) + tiny pitch cosine error
        d = d / max(math.cos(pitch), 0.9)
        d += _g(rng, cfg.lidar_range_noise_m * 100.0)
        if moving:
            d += _g(rng, cfg.vib_range_noise_m * 100.0)
        # angle: datasheet jitter + vibration wobble (decide() re-bins by this angle)
        aa = a + _g(rng, cfg.lidar_angle_jitter_deg)
        if moving:
            aa += _g(rng, cfg.vib_angle_noise_deg)
        out.append((aa, max(d, 2.0)))
    return out


def sonar_postprocess(angle_meas_deg: float, dist_m, cfg, moving: bool,
                      rng: random.Random, *, hard_angled: bool = False,
                      soft: bool = False, no_echo: bool = False):
    """One HC-SR04 reading from the spinning rotor. `angle_meas_deg` is the
    encoder / joint angle at the ping. dist_m may be None/large for 'no echo'.
    Returns (effective_angle_deg, distance_cm)."""
    eff_angle = angle_meas_deg + _g(rng, cfg.encoder_angle_err_deg)
    if moving:
        eff_angle += _g(rng, cfg.vib_angle_noise_deg)

    _blind = getattr(cfg, "sonar_blind_half_deg", 0.0)
    lost = (no_echo or dist_m is None or dist_m >= 3.99
            or (hard_angled and rng.random() < getattr(cfg, "sonar_specular_dropout", 0.0))
            or (soft and rng.random() < cfg.sonar_absorb_dropout)
            # self-occlusion: the encoder post, a fixed rear body-frame arc
            or (_blind and abs((angle_meas_deg - SONAR_BLIND_CENTER_DEG + 180) % 360 - 180) <= _blind))
    if lost:
        # ringing can still throw a bogus near reading right after firing
        if rng.random() < cfg.sonar_multipath_prob * 0.4:
            return eff_angle, cfg.sonar_ring_min_cm + rng.uniform(0.0, 3.0)
        return eff_angle, SONAR_MAX_CM

    d_cm = dist_m * 100.0 * cfg.sos_temp_scale
    if rng.random() < cfg.sonar_multipath_prob:
        d_cm *= rng.uniform(1.3, 2.2) if rng.random() < 0.8 else rng.uniform(0.5, 0.8)
    d_cm += _g(rng, 0.3)                                  # ~3 mm best-case noise
    if moving:
        d_cm += _g(rng, cfg.vib_range_noise_m * 50.0)
    if d_cm < cfg.sonar_ring_min_cm:                      # inside the dead-zone
        return eff_angle, SONAR_MAX_CM
    return eff_angle, max(d_cm, 2.0)


def drive_postprocess(lin_mps: float, ang_rps: float, cfg, run_frac: float,
                      rng: random.Random):
    """Apply battery sag + drift, torque-ripple micro-noise, and a constant veer."""
    gain = cfg.motor_gain * (1.0 - cfg.drift_battery * run_frac)
    lin = lin_mps * gain * (1.0 + _g(rng, cfg.motor_cog_noise))
    ang = ang_rps + _g(rng, cfg.motor_cog_noise * 2.0)
    if lin_mps > 0.0:
        ang += math.radians(cfg.heading_bias_deg_per_s)
    return lin, ang


def effective_friction(cfg, run_frac: float) -> float:
    return cfg.floor_friction * (1.0 - cfg.drift_friction * run_frac)


# --------------------------------------------------------------------------- #
# fixed course (metres): (ahead=+x, left=+y, yaw_deg) -- matches docs/procedure.md
# --------------------------------------------------------------------------- #
COURSE = {
    "obstacle_A_box":   (0.60, 0.00, 0.0),
    "obstacle_B_foam":  (1.20, 0.30, 0.0),
    "obstacle_C_board": (1.60, -0.25, 35.0),
}
# obstacle C is a dark clipboard: low LiDAR reflectivity + a tilted (specular) face
DARK_OBSTACLE = "obstacle_C_board"
SOFT_OBSTACLE = "obstacle_B_foam"
ANGLED_OBSTACLE = "obstacle_C_board"


def beam_obstacle(rx, ry, ryaw_rad, sensor_angle_deg, course_abs,
                  half_angle_deg, max_m=2.5):
    """Which obstacle (if any) a sensor pointed at `sensor_angle_deg` (robot frame,
    +left) is looking at. Returns (name, distance_m) or (None, None)."""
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
        print("\nNOT modelled on purpose (a broken build, not physics): Pi brown-out "
              "resets, EMI spikes from a bad ground, loose connectors, dead sensor, "
              "wheel loss, battery < 7.2 V.")

    for i in range(args.n):
        c = sample(seed=i, run_idx=i % 10, n_runs=10, build_seed=i // 10)
        print(f"\n--- seed={i} (run {i % 10}/10, build {i // 10}) ---")
        for k in RANGES:
            print(f"  {k:24s} {getattr(c, k):+.4f}")


if __name__ == "__main__":
    main()
