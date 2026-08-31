"""
avoider.py -- Webots controller for lekiwi_bot.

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
import argparse
from pathlib import Path

from controller import Supervisor

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "sim"))

from src.robot.avoidance import decide, STOP_CM                     # noqa: E402
from src.robot.sensors import ANGLES_SORT as ANGLES                 # noqa: E402
import domain_randomization as dr                                   # noqa: E402

RESULTS = ROOT / "sim" / "results" / "sim_runs.csv"
FIELDS = ["run_id", "date", "session", "sensor", "lighting_lux", "battery_v_start",
          "robot_mass_g", "collision", "min_clearance_cm", "reaction_dist_cm",
          "time_s", "scan_latency_ms", "notes"]

CRUISE = 0.25          # m/s target, matches the real robot
WHEEL_R = 0.033
HALF_TRACK = 0.075
TIMEOUT_S = 40.0
FINISH_X = 0.95        # far edge of the 2 m arena, robot starts at x = -0.90

OBST = {  # DEF name -> (half-x, half-y) footprint for collision / clearance
    "OBS_A": (0.10, 0.10),
    "OBS_B": (0.125, 0.06),
    "OBS_C": (0.125, 0.02),
}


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
        self.pan = self.sup.getDevice("pan_motor")
        for mtr in (self.left, self.right):
            mtr.setPosition(math.inf)
            mtr.setVelocity(0.0)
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

    # -- sensing ---------------------------------------------------------- #
    def scan_lidar(self, cfg) -> list[tuple[float, float]]:
        img = self.lidar.getRangeImage()          # metres, len = horizontalResolution
        n = len(img)
        fov = self.lidar.getFov()
        out = []
        for a in ANGLES:
            # Webots ray i spans [-fov/2 .. +fov/2]; 0 deg = straight ahead (+x)
            frac = (math.radians(a) + fov / 2) / fov            # CHECK IN WEBOTS
            idx = int(round(frac * (n - 1))) % n
            d = img[idx]
            if math.isinf(d) or d <= 0:
                d = 12.0
            d += _gauss(cfg.lidar_range_noise_m)
            if _chance(cfg.lidar_dropout_frac):
                d = 12.0
            out.append((float(a), max(d, 0.02) * 100.0))
        return out

    def scan_sonar(self, cfg) -> list[tuple[float, float]]:
        out = []
        for a in ANGLES:
            self.pan.setPosition(math.radians(a))
            self._step(int(cfg.sonar_settle_ms))
            d = self.sonar.getValue()
            # extra failure modes the Webots sonar model doesn't capture
            if _chance(cfg.sonar_specular_dropout) and a in (-45, 45, -60, 60):
                d = 4.0
            if d <= 0 or d >= 3.99:
                d = 4.0
            out.append((float(a), d * 100.0))
        self.pan.setPosition(0.0)
        return out

    # -- driving -------------------------------------------------------- #
    def drive(self, action, gain):
        v = CRUISE * gain / WHEEL_R
        if action == "forward":
            l = r = v
        elif action == "left":
            l, r = -0.6 * v, 0.6 * v
        else:
            l, r = 0.6 * v, -0.6 * v
        self.left.setVelocity(l)
        self.right.setVelocity(r)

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

    def reset(self, cfg, seed):
        self.stop()
        self.tr.setSFVec3f([-0.90, 0.0, 0.045])
        yaw = math.radians(_gauss(cfg.start_yaw_noise_deg))
        self.rot.setSFRotation([0, 0, 1, yaw])
        course = dr.randomized_course(cfg, seed)
        for defname, key in (("OBS_A", "obstacle_A_box"),
                             ("OBS_B", "obstacle_B_foam"),
                             ("OBS_C", "obstacle_C_board")):
            ahead, left, cyaw = course[key]
            z = self._home_obst[defname][2]
            self.obst[defname].getField("translation").setSFVec3f(
                [-0.90 + ahead, left, z])
            self.obst[defname].getField("rotation").setSFRotation(
                [0, 0, 1, math.radians(cyaw)])
        self.self_node.resetPhysics()
        self._step(200)

    def _step(self, ms):
        for _ in range(max(1, ms // self.ts)):
            if self.sup.step(self.ts) == -1:
                raise SystemExit


def _gauss(sigma):
    import random
    return random.gauss(0, sigma) if sigma > 0 else 0.0


def _chance(p):
    import random
    return random.random() < p


def run_episode(rob: SimRobot, sensor: str, cfg, ep: int) -> dict:
    rob.reset(cfg, seed=ep)
    t = 0.0
    min_clear = 1e9
    reaction = ""
    turning_started = False
    latencies = []
    while t < TIMEOUT_S:
        scan = (rob.scan_lidar(cfg) if sensor == "lidar" else rob.scan_sonar(cfg))
        latencies.append(100.0 if sensor == "lidar" else 15 * cfg.sonar_settle_ms)
        action = decide(scan)
        rob.drive(action, cfg.motor_gain)
        rob._step(int(cfg.control_latency_ms) + rob.ts)
        t += (cfg.control_latency_ms + rob.ts) / 1000.0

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
    RESULTS.parent.mkdir(parents=True, exist_ok=True)
    new = not RESULTS.exists()
    with RESULTS.open("a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        for ep in range(args.episodes):
            cfg = dr.PINNED if args.pinned else dr.sample(ep)
            row = run_episode(rob, args.sensor, cfg, ep)
            w.writerow(row)
            f.flush()
            print(f"ep {ep:3d}  {args.sensor:10s}  "
                  f"collision={row['collision']}  clear={row['min_clearance_cm']}cm  "
                  f"t={row['time_s']}s")
    print(f"\nwrote {RESULTS}")


if __name__ == "__main__":
    main()
