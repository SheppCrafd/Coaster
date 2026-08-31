"""
avoider_node.py -- ROS 2 node for the LiDAR-vs-ultrasonic study in Gazebo Harmonic.

Runs the REAL decision function  src/robot/avoidance.decide  against either the
/scan (LiDAR) or /sonar (ultrasonic cone) topic, publishes /cmd_vel, and logs one
row per domain-randomised episode to sim/results/sim_runs.csv -- SAME columns as
data/runs.csv, so analysis/analyze.py runs on it unchanged.

Params:
    sensor   : "lidar" | "ultrasonic"   (default lidar)
    episodes : int                        (default 50)
    pinned   : bool  -- use the perfect-sim config, no randomisation
    out_csv  : str   -- override the output path

This node is structurally complete but has NOT been run in a live ROS 2 + Gazebo
session. Spots that depend on your exact Gazebo/ros_gz version are tagged
    # VERIFY ON UBUNTU
"""

from __future__ import annotations

import csv
import datetime as dt
import math
import os
import subprocess
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64


# ---- locate the repo so we can import the shared avoidance policy ---------- #
def _find_repo() -> Path | None:
    env = os.environ.get("LEKIWI_REPO")
    if env and (Path(env) / "src/robot/avoidance.py").exists():
        return Path(env)
    for base in (Path.cwd(), Path(__file__).resolve()):
        for p in [base, *base.parents]:
            if (p / "src/robot/avoidance.py").exists():
                return p
    return None


REPO = _find_repo()
if REPO is None:
    sys.exit("Cannot find src/robot/avoidance.py -- set  export LEKIWI_REPO=/path/to/lidar-vs-ultrasonic")
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "sim"))

from src.robot.avoidance import decide, STOP_CM            # noqa: E402
import domain_randomization as dr                          # noqa: E402

# sampling grid -- must match src/robot/sensors.ANGLES
ANGLES = [-90, -75, -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60, 75, 90]

CRUISE = 0.25              # m/s, matches the real robot
TURN_RATE = 1.4           # rad/s pivot
TIMEOUT_S = 45.0
START = (-0.90, 0.0)
FINISH_X = 0.95
ROBOT_RADIUS = 0.12

# fixed-course footprints (half-x, half-y) keyed to dr.COURSE names
FOOT = {"obstacle_A_box": (0.10, 0.10),
        "obstacle_B_foam": (0.125, 0.06),
        "obstacle_C_board": (0.125, 0.02)}
GZ_NAME = {"obstacle_A_box": "obstacle_A_box",
           "obstacle_B_foam": "obstacle_B_foam",
           "obstacle_C_board": "obstacle_C_board"}


class Avoider(Node):
    def __init__(self):
        super().__init__("avoider")
        self.declare_parameter("sensor", "lidar")
        self.declare_parameter("episodes", 50)
        self.declare_parameter("pinned", False)
        self.declare_parameter("out_csv", "")
        self.sensor = self.get_parameter("sensor").value
        self.episodes = int(self.get_parameter("episodes").value)
        self.pinned = bool(self.get_parameter("pinned").value)
        out = self.get_parameter("out_csv").value
        self.out_csv = Path(out) if out else REPO / "sim" / "results" / "sim_runs.csv"
        self.out_csv.parent.mkdir(parents=True, exist_ok=True)

        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pan = self.create_publisher(Float64, "/pan_cmd", 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/sonar", self._on_sonar, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)

        self.scan_msg: LaserScan | None = None
        self.sonar_msg: LaserScan | None = None
        self.pose = None                       # (x, y, yaw)

        self.ep = 0
        self.state = "BOOT"
        self.t0 = None
        self.min_clear = 1e9
        self.reaction = ""
        self.turned = False
        self.course = {}
        self.pan_idx = 0
        self.pan_readings: list[tuple[float, float]] = []
        self.pan_wait = 0

        self.dt = 0.05
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(f"avoider up: sensor={self.sensor} episodes={self.episodes} "
                               f"pinned={self.pinned} -> {self.out_csv}")

    # -- subscriptions ----------------------------------------------------- #
    def _on_scan(self, m): self.scan_msg = m
    def _on_sonar(self, m): self.sonar_msg = m

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    # -- sensing --------------------------------------------------------- #
    def _lidar_scan(self, cfg) -> list[tuple[float, float]]:
        m = self.scan_msg
        n = len(m.ranges)
        out = []
        for a in ANGLES:
            ang = math.radians(a)
            idx = int(round((ang - m.angle_min) / m.angle_increment)) % n
            d = m.ranges[idx]
            if not math.isfinite(d) or d <= 0:
                d = m.range_max
            d += _gauss(cfg.lidar_range_noise_m)
            if _chance(cfg.lidar_dropout_frac):
                d = m.range_max
            out.append((float(a), max(d, 0.02) * 100.0))
        return out

    def _sonar_min(self, cfg) -> float:
        m = self.sonar_msg
        if m is None:
            return 4.0
        vals = [d for d in m.ranges if math.isfinite(d) and d > 0]
        d = min(vals) if vals else m.range_max
        return d + _gauss(cfg.lidar_range_noise_m)

    # -- driving ------------------------------------------------------- #
    def _drive(self, action, gain):
        t = Twist()
        if action == "forward":
            t.linear.x = CRUISE * gain
        elif action == "left":
            t.angular.z = TURN_RATE
        else:
            t.angular.z = -TURN_RATE
        self.cmd.publish(t)

    def _halt(self):
        self.cmd.publish(Twist())

    # -- world reset via gz service (ros_gz has no clean wrapper for this) - #
    def _set_pose(self, name, x, y, z, yaw=0.0):
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        req = (f'name: "{name}" '
               f'position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{x: 0 y: 0 z: {qz} w: {qw}}}')
        try:                                             # VERIFY ON UBUNTU
            subprocess.run(
                ["gz", "service", "-s", "/world/arena/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "500", "--req", req],
                check=False, capture_output=True, timeout=5)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"set_pose failed for {name}: {e}")

    def _reset_episode(self):
        cfg = dr.PINNED if self.pinned else dr.sample(self.ep)
        self.cfg = cfg
        self.course = dr.randomized_course(cfg, self.ep)
        self._halt()
        self._set_pose("lekiwi_bot", START[0], START[1], 0.05,
                       math.radians(_gauss(cfg.start_yaw_noise_deg)))
        for key, (ahead, left, cyaw) in self.course.items():
            z = 0.10 if key == "obstacle_A_box" else 0.125
            self._set_pose(GZ_NAME[key], START[0] + ahead, left, z, math.radians(cyaw))
        self.t0 = self.get_clock().now()
        self.min_clear = 1e9
        self.reaction = ""
        self.turned = False
        self.pan_idx = 0
        self.pan_readings = []
        self.pan_wait = 0

    # -- collision / clearance from odom + known obstacle poses -------- #
    def _clearance_hit(self):
        if self.pose is None:
            return 1e9, False
        rx, ry, _ = self.pose
        worst, hit = 1e9, False
        for key, (ahead, left, _yaw) in self.course.items():
            ox, oy = START[0] + ahead, left
            hx, hy = FOOT[key]
            gap = math.hypot(max(abs(rx - ox) - hx, 0.0),
                             max(abs(ry - oy) - hy, 0.0)) - ROBOT_RADIUS
            worst = min(worst, gap)
            if gap <= 0.0:
                hit = True
        return max(worst, 0.0) * 100.0, hit

    # -- main state machine ------------------------------------------ #
    def _tick(self):
        if self.state == "BOOT":
            if self.pose is not None and (self.scan_msg or self.sonar_msg):
                self.state = "RESET"
            return

        if self.state == "RESET":
            self._reset_episode()
            self.state = "RUN"
            return

        if self.state == "DONE":
            return

        # RUN
        elapsed = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        clear, hit = self._clearance_hit()
        self.min_clear = min(self.min_clear, clear)

        # build the (angle, dist_cm) list
        if self.sensor == "lidar":
            scan = self._lidar_scan(self.cfg)
        else:
            # sweep: command the pan joint through ANGLES, one per few ticks
            target = ANGLES[self.pan_idx]
            self.pan.publish(Float64(data=math.radians(target)))
            self.pan_wait += 1
            settle_ticks = max(2, int(self.cfg.sonar_settle_ms / 1000 / self.dt))
            if self.pan_wait < settle_ticks:
                self._drive("forward", 0.0)          # hold still while sweeping
                return
            self.pan_wait = 0
            d = self._sonar_min(self.cfg)
            if _chance(self.cfg.sonar_specular_dropout) and abs(target) >= 40:
                d = 4.0
            self.pan_readings.append((float(target), max(d, 0.02) * 100.0))
            self.pan_idx += 1
            if self.pan_idx < len(ANGLES):
                return
            scan = self.pan_readings
            self.pan_idx, self.pan_readings = 0, []

        action = decide(scan)
        self._drive(action, self.cfg.motor_gain)
        if action != "forward" and not self.turned:
            self.reaction = round((START[0] - 0.30 - self.pose[0]) * 100.0, 1)
            self.turned = True

        done, note, coll = None, "", 0
        if hit:
            done, note, coll = True, "sim: contact", 1
        elif self.pose[0] >= FINISH_X:
            done, note = True, "sim: cleared"
        elif elapsed > TIMEOUT_S:
            done, note = True, "sim: timeout"

        if done:
            self._halt()
            self._log_row(coll, 0.0 if coll else self.min_clear, self.reaction,
                          elapsed, note)
            self.ep += 1
            if self.ep >= self.episodes:
                self.get_logger().info(f"done: {self.ep} episodes -> {self.out_csv}")
                self.state = "DONE"
                rclpy.shutdown()
            else:
                self.state = "RESET"

    # -- logging (schema == data/runs.csv) --------------------------- #
    def _log_row(self, coll, clear, reaction, t, note):
        new = not self.out_csv.exists()
        with self.out_csv.open("a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=[
                "run_id", "date", "session", "sensor", "lighting_lux",
                "battery_v_start", "robot_mass_g", "collision", "min_clearance_cm",
                "reaction_dist_cm", "time_s", "scan_latency_ms", "notes"])
            if new:
                w.writeheader()
            lat = 100.0 if self.sensor == "lidar" else 15 * self.cfg.sonar_settle_ms
            w.writerow({
                "run_id": f"S{self.ep:03d}", "date": dt.date.today().isoformat(),
                "session": "sim", "sensor": self.sensor, "lighting_lux": 400,
                "battery_v_start": 7.6, "robot_mass_g": 1180, "collision": coll,
                "min_clearance_cm": round(clear, 1), "reaction_dist_cm": reaction,
                "time_s": round(t, 2), "scan_latency_ms": round(lat, 1), "notes": note})
        self.get_logger().info(
            f"ep {self.ep:3d} {self.sensor:10s} collision={coll} "
            f"clear={clear:.1f}cm t={t:.1f}s")


def _gauss(sigma):
    import random
    return random.gauss(0.0, sigma) if sigma and sigma > 0 else 0.0


def _chance(p):
    import random
    return random.random() < p


def main(args=None):
    rclpy.init(args=args)
    node = Avoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._halt()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
