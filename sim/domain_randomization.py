"""
domain_randomization.py -- the "fuzziness" for the sim-to-real study.

The PHYSICAL experiment pins every one of these. The SIMULATION samples them
each episode so we get a *distribution* of outcomes per sensor instead of one
clean number, and can then ask how far the real 60 runs land from that
distribution (docs/simulation.md).

Usage:
    from domain_randomization import sample, PINNED
    cfg = sample(seed=42)                 # one episode's parameters
    cfg = PINNED                          # the "perfect sim" (no randomisation)

    python sim/domain_randomization.py --n 5      # preview a few samples
    python sim/domain_randomization.py --schema   # print the table
"""

from __future__ import annotations

import argparse
import json
import random
from dataclasses import dataclass, asdict, fields


# (low, high) uniform ranges. PINNED uses the low end (the clean / nominal value).
RANGES: dict[str, tuple[float, float, str]] = {
    # --- LiDAR ---
    "lidar_range_noise_m":      (0.000, 0.030, "gaussian sigma on each LiDAR return (m)"),
    "lidar_dropout_frac":       (0.00,  0.05,  "fraction of LiDAR points that read no return"),
    "lidar_angle_jitter_deg":   (0.0,   2.0,   "per-scan angular error (deg)"),
    # --- ultrasonic ---
    "sonar_half_angle_deg":     (10.0,  20.0,  "HC-SR04 beam half-angle (deg)"),
    "sonar_specular_dropout":   (0.00,  0.80,  "P(no echo) on a surface tilted >20 deg"),
    "sonar_absorb_dropout":     (0.00,  0.70,  "P(no echo) off the foam block"),
    "sonar_settle_ms":          (60.0,  140.0, "servo move + acoustic settle per step (ms)"),
    # --- world / robot ---
    "obstacle_pos_noise_m":     (0.00,  0.03,  "per-obstacle position jitter, each axis (m)"),
    "obstacle_yaw_noise_deg":   (0.0,   5.0,   "per-obstacle heading jitter (deg)"),
    "floor_friction":           (0.6,   1.0,   "wheel-ground friction coefficient"),
    "motor_gain":               (0.88,  1.12,  "commanded-vs-actual speed multiplier (battery sag)"),
    "sensor_mount_height_m":    (0.092, 0.098, "actual sensor plane height (m); nominal 0.095"),
    "control_latency_ms":       (20.0,  120.0, "scan -> decide -> act loop delay (ms)"),
    "start_yaw_noise_deg":      (0.0,   2.0,   "start heading error (deg)"),
}


@dataclass
class Config:
    lidar_range_noise_m: float
    lidar_dropout_frac: float
    lidar_angle_jitter_deg: float
    sonar_half_angle_deg: float
    sonar_specular_dropout: float
    sonar_absorb_dropout: float
    sonar_settle_ms: float
    obstacle_pos_noise_m: float
    obstacle_yaw_noise_deg: float
    floor_friction: float
    motor_gain: float
    sensor_mount_height_m: float
    control_latency_ms: float
    start_yaw_noise_deg: float

    def to_json(self) -> str:
        return json.dumps(asdict(self), indent=2)


PINNED = Config(**{k: lo for k, (lo, _hi, _d) in RANGES.items()})
PINNED.motor_gain = 1.0
PINNED.sensor_mount_height_m = 0.095
PINNED.floor_friction = 1.0


def sample(seed: int | None = None) -> Config:
    rng = random.Random(seed)
    return Config(**{k: rng.uniform(lo, hi) for k, (lo, hi, _d) in RANGES.items()})


# fixed course, metres, (ahead=+x, left=+y, yaw) -- must match docs/procedure.md
COURSE = {
    "obstacle_A_box":   (0.60, 0.00, 0.0),
    "obstacle_B_foam":  (1.20, 0.30, 0.0),
    "obstacle_C_board": (1.60, -0.25, 35.0),
}


def randomized_course(cfg: Config, seed: int | None = None) -> dict[str, tuple]:
    rng = random.Random(seed)
    out = {}
    for name, (x, y, yaw) in COURSE.items():
        out[name] = (
            x + rng.uniform(-cfg.obstacle_pos_noise_m, cfg.obstacle_pos_noise_m),
            y + rng.uniform(-cfg.obstacle_pos_noise_m, cfg.obstacle_pos_noise_m),
            yaw + rng.uniform(-cfg.obstacle_yaw_noise_deg, cfg.obstacle_yaw_noise_deg),
        )
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=0, help="print N random samples")
    ap.add_argument("--schema", action="store_true", help="print the range table")
    args = ap.parse_args()

    if args.schema or args.n == 0:
        print(f"{'parameter':26s} {'low':>8s} {'high':>8s}   description")
        print("-" * 88)
        for k, (lo, hi, d) in RANGES.items():
            print(f"{k:26s} {lo:8.3f} {hi:8.3f}   {d}")
        print(f"\nPINNED (perfect sim): {PINNED.to_json()}")

    for i in range(args.n):
        print(f"\n--- sample seed={i} ---\n{sample(i).to_json()}")
        print(f"course: {randomized_course(sample(i), i)}")


if __name__ == "__main__":
    main()
