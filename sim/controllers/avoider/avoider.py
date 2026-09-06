"""
avoider.py -- Webots controller for lekiwi_bot.

LEGACY (2026-09-01): still the pre-cone-course design -- the 3-obstacle course
and the reflex decide(), not the 14-cone hero course or the trained RL policy.
Same cone + 12-number-policy port TODO as the Gazebo node
(sim/ros2_ws/.../avoider_node.py header).  Optional secondary cross-check only.

Runs the REAL avoidance policy (src/robot/avoidance.decide) against Webots'
Lidar or DistanceSensor, so the decision logic is shared between sim and robot
exactly the way sensors.py is the only thing that differs between the two real
conditions.

Robot controllerArgs:
    --sensor lidar | ultrasonic      which sensor drives the policy
    --episodes N                     number of domain-randomised runs (default 50)
    --pinned                         use the perfect-sim config (no randomisation)

Appends one row per episode to sim/results/sim_runs.csv, SAME schema as
data/runs.csv, so analysis/analyze.py runs on it unchanged.

Tested structurally, not in a live Webots session -- if a device name or an
angle convention is off, it's a one-line fix flagged with  # CHECK IN WEBOTS.
"""

import csv
import math
import os
import sys
import time
import argparse
from pathlib import Path

from controller import Supervisor

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "sim"))

import random                                                      # noqa: E402
from src.robot.avoidance import decide, sectors                     # noqa: E402
import domain_randomization as dr                                   # noqa: E402

# (bug fix) sensors.py never exported an ANGLES_SORT constant -- this import
# always raised ImportError, so the module could not even load. A 2-deg
# resample grid across the full sweep is a reasonable stand-in: fine enough
# resolution to feed avoidance.sectors()'s FRONT_ARC/SIDE_MIN/SIDE_MAX bins
# (20 deg / 30-90 deg) without under-sampling any of them.
ANGLES = list(range(-180, 180, 2))

RESULTS = ROOT / "sim" / "results" / "sim_runs.csv"
FIELDS = ["run_id", "date", "session", "sensor", "lighting_lux", "battery_v_start",
          "robot_mass_g", "collision", "min_clearance_cm", "reaction_dist_cm",
          "time_s", "scan_latency_ms", "notes"]

CRUISE = 0.25          # m/s target, matches the real robot
WHEEL_R = 0.033
HALF_TRACK = 0.075
TIMEOUT_S = 40.0
FINISH_X = 0.95        # far edge of the 2 m arena, robot starts at x = -0.90

START_X = -0.90
OBST = {  # DEF name -> (half-x, half-y) footprint for collision / clearance
    "OBS_A": (0.10, 0.10),
    "OBS_B": (0.125, 0.06),
    "OBS_C": (0.125, 0.02),
}
DEF2NAME = {"OBS_A": "obstacle_A_box", "OBS_B": "obstacle_B_foam",
            "OBS_C": "obstacle_C_board"}


def _nearest(cloud, target, window=12.0):
    cands = [d for a, d in cloud if abs(((a - target + 180) % 360) - 180) <= window]
    return min(cands) if cands else float("inf")


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", choices=["lidar", "ultrasonic"], default="lidar")
    ap.add_argument("--episodes", type=int, default=50)
    ap.add_argument("--pinned", action="store_true")
    return ap.parse_args(sys.argv[1:])


class SimRobot:
    def __init__(self):
        self.sup = Supervisor()
        self.ts = int(self.sup.getBasicTimeStep())
        self.left = self.sup.getDevice("left_motor")
        self.right = self.sup.getDevice("right_motor")
        self.spin = self.sup.getDevice("spin_motor")     # continuous-rotation sonar rotor
        self.spin_pos = self.sup.getDevice("spin_pos")   # PositionSensor on the spin joint
        if self.spin_pos:
            self.spin_pos.enable(self.ts)
        for mtr in (self.left, self.right):
            mtr.setPosition(math.inf)
            mtr.setVelocity(0.0)
        if self.spin:
            self.spin.setPosition(math.inf)              # velocity mode
        self.lidar = self.sup.getDevice("lidar")
        self.lidar.enable(self.ts)
        self.sonar = self.sup.getDevice("sonar")
        self.sonar.enable(self.ts)
        self.self_node = self.sup.getSelf()
        self.tr = self.self_node.getField("translation")
        self.rot = self.self_node.getField("rotation")
        self.obst = {k: self.sup.getFromDef(k) for k in OBST}
        self._home_obst = {k: list(n.getField("translation").getSFVec3f())
                           for k, n in self.obst.items()}
        self.rng = random.Random()
        self.run_frac = 0.0
        self.course_abs = {}       # obstacle_* name -> (x, y)

    def _dark_bearing_deg(self):
        rx, ry, ryaw = self._pose_yaw()
        ox, oy = self.course_abs[dr.DARK_OBSTACLE]
        if math.hypot(ox - rx, oy - ry) > 2.5:
            return None
        return math.degrees(math.atan2(oy - ry, ox - rx) - ryaw)

    def _pose_yaw(self):
        x, y, _ = self.tr.getSFVec3f()
        r = self.rot.getSFRotation()          # axis-angle; z-axis -> yaw = angle
        yaw = r[3] if abs(r[2]) > 0.5 else 0.0
        return x, y, yaw

    # -- sensing (raw sim readings -> shared physics layer in dr) -------- #
    def scan_lidar(self, cfg) -> list[tuple[float, float]]:
        img = self.lidar.getRangeImage()          # metres, len = horizontalResolution
        n = len(img)
        fov = self.lidar.getFov()
        pairs = []
        for a in ANGLES:
            frac = (math.radians(a) + fov / 2) / fov            # CHECK IN WEBOTS
            idx = int(round(frac * (n - 1))) % n
            d = img[idx]
            if math.isinf(d) or d <= 0:
                d = dr.CLEAR_CM / 100.0
            pairs.append((float(a), min(d, dr.CLEAR_CM / 100.0) * 100.0))
        return dr.lidar_postprocess(pairs, cfg, moving=True, rng=self.rng,
                                    dark_bearing_deg=self._dark_bearing_deg())

    def scan_sonar(self, cfg) -> list[tuple[float, float]]:
        """One rotor revolution of the spinning sonar, resampled to ANGLES.
        The rotor spins continuously (set in reset()); here we just collect."""
        cloud, unwrapped, prev = [], 0.0, None
        t0 = time.perf_counter()
        while abs(unwrapped) < 362.0 and (time.perf_counter() - t0) < 5.0:
            self._step(self.ts)
            rx, ry, ryaw = self._pose_yaw()
            ang = math.degrees(self.spin_pos.getValue()) if self.spin_pos else 0.0
            ang = ((ang + 180) % 360) - 180
            name, _rng = dr.beam_obstacle(rx, ry, ryaw, ang, self.course_abs,
                                          cfg.sonar_half_angle_deg)
            eff_a, d_cm = dr.sonar_postprocess(
                ang, self.sonar.getValue(), cfg, moving=True, rng=self.rng,
                hard_angled=(name == dr.ANGLED_OBSTACLE),
                soft=(name == dr.SOFT_OBSTACLE))
            cloud.append((eff_a, d_cm))
            if prev is not None:
                unwrapped += ((ang - prev + 180) % 360) - 180
            prev = ang
        return [(float(t), _nearest(cloud, t)) for t in ANGLES]

    # -- driving -------------------------------------------------------- #
    def drive(self, action):
        base_lin = CRUISE if action == "forward" else 0.0
        base_ang = (2.0 if action == "left" else -2.0 if action == "right" else 0.0)
        lin, ang = dr.drive_postprocess(base_lin, base_ang, self.cfg,
                                        self.run_frac, self.rng)
        # differential-drive wheel speeds (rad/s)
        v = lin / WHEEL_R
        w = ang * HALF_TRACK / WHEEL_R
        self.left.setVelocity(v - w)
        self.right.setVelocity(v + w)

    def stop(self):
        self.left.setVelocity(0.0)
        self.right.setVelocity(0.0)

    # -- world state -------------------------------------------------- #
    def pose(self):
        return self.tr.getSFVec3f()

    def clearance_and_hit(self):
        rx, ry, _ = self.pose()
        rr = 0.12  # robot bounding radius
        worst = 1e9
        hit = False
        for k, (hx, hy) in OBST.items():
            ox, oy, _ = self.obst[k].getField("translation").getSFVec3f()
            gap = math.hypot(max(abs(rx - ox) - hx, 0), max(abs(ry - oy) - hy, 0)) - rr
            worst = min(worst, gap)
            if gap <= 0:
                hit = True
        return max(worst, 0.0) * 100.0, hit

    def reset(self, cfg, seed, run_frac):
        self.cfg = cfg
        self.run_frac = run_frac
        self.rng.seed(seed * 7919 + 13)
        self.stop()
        self.tr.setSFVec3f([START_X, 0.0, 0.045])
        yaw = math.radians(self.rng.uniform(-cfg.start_yaw_noise_deg,
                                            cfg.start_yaw_noise_deg))
        self.rot.setSFRotation([0, 0, 1, yaw])
        course = dr.randomized_course(cfg, seed)
        self.course_abs = {}
        for defname, key in DEF2NAME.items():
            ahead, left, cyaw = course[key]
            z = self._home_obst[defname][2]
            self.obst[defname].getField("translation").setSFVec3f(
                [START_X + ahead, left, z])
            self.obst[defname].getField("rotation").setSFRotation(
                [0, 0, 1, math.radians(cyaw)])
            self.course_abs[key] = (START_X + ahead, left)
        if self.spin:
            self.spin.setVelocity(2.0 * math.pi * cfg.sonar_spin_hz)   # spin the rotor
        self.self_node.resetPhysics()
        self._step(200)

    def _step(self, ms):
        for _ in range(max(1, ms // self.ts)):
            if self.sup.step(self.ts) == -1:
                raise SystemExit


def run_episode(rob: SimRobot, sensor: str, cfg, ep: int, n_per_session: int) -> dict:
    ridx = ep % n_per_session
    rob.reset(cfg, seed=ep, run_frac=ridx / max(n_per_session - 1, 1))
    t = 0.0
    min_clear = 1e9
    reaction = ""
    turning_started = False
    latencies = []
    while t < TIMEOUT_S:
        scan = (rob.scan_lidar(cfg) if sensor == "lidar" else rob.scan_sonar(cfg))
        latencies.append(dr.scan_period_s(cfg) * 1000.0 if sensor == "lidar"
                         else dr.sonar_period_s(cfg, rob.rng) * 1000.0)
        # (bug fix) decide() takes 3 scalars, not a list of pairs -- reduce with
        # sectors() first, same as the real robot's sensors.read() does internally.
        f_cm, l_cm, r_cm = sectors(scan)
        action = decide(f_cm, l_cm, r_cm)
        rob.drive(action)
        lat = dr.latency_ms(cfg, rob.rng)
        rob._step(int(lat) + rob.ts)
        t += (lat + rob.ts) / 1000.0

        clear, hit = rob.clearance_and_hit()
        min_clear = min(min_clear, clear)
        if action != "forward" and not turning_started:
            rx = rob.pose()[0]
            reaction = round((-0.30 - rx) * 100.0, 1)   # dist to obstacle A
            turning_started = True
        if hit:
            rob.stop()
            return _row(sensor, ep, 1, 0.0, reaction, t, latencies, "sim: contact")
        if rob.pose()[0] >= FINISH_X:
            rob.stop()
            return _row(sensor, ep, 0, min_clear, reaction, t, latencies, "sim: cleared")
    rob.stop()
    return _row(sensor, ep, 0, min_clear, reaction, t, latencies, "sim: timeout")


def _row(sensor, ep, coll, clear, reaction, t, lat, note):
    import datetime as dt
    return {
        "run_id": f"S{ep:03d}", "date": dt.date.today().isoformat(), "session": "sim",
        "sensor": sensor, "lighting_lux": 400, "battery_v_start": 7.6,
        "robot_mass_g": 1180, "collision": coll,
        "min_clearance_cm": round(clear, 1), "reaction_dist_cm": reaction,
        "time_s": round(t, 2), "scan_latency_ms": round(sum(lat) / len(lat), 1),
        "notes": note,
    }


def main():
    args = parse_args()
    rob = SimRobot()
    N = 10                              # runs per "session" (build-fixed params + drift)
    RESULTS.parent.mkdir(parents=True, exist_ok=True)
    new = not RESULTS.exists()
    with RESULTS.open("a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        for ep in range(args.episodes):
            cfg = (dr.PINNED if args.pinned else
                   dr.sample(seed=ep, run_idx=ep % N, n_runs=N, build_seed=ep // N))
            row = run_episode(rob, args.sensor, cfg, ep, N)
            w.writerow(row)
            f.flush()
            print(f"ep {ep:3d}  {args.sensor:10s}  "
                  f"collision={row['collision']}  clear={row['min_clearance_cm']}cm  "
                  f"t={row['time_s']}s")
    print(f"\nwrote {RESULTS}")


if __name__ == "__main__":
    main()
