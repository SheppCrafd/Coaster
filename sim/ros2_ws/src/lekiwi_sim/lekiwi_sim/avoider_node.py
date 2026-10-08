"""
avoider_node.py -- the Gazebo Harmonic companion for the LiDAR-versus-ultrasonic study.

STATUS: It was written for an older controller based on a neural network, and that
controller has been retired. The file loads sim/rl/checkpoints/policy_<sensor>.onnx, which no longer
exists. It has never been run in a live ROS 2 and Gazebo session. Before you use it, it must be
changed to call the current src/robot/perception.py, localize.py and navigator.py, the way
sim/rl/eval.py does. See docs/simulation.md.

As written, it runs one simulated run at a time, each with random variations, on the standard
14-cone course (worlds/arena.sdf, made by sim/gen_arena_sdf.py). It adds one row per run to
sim/results/sim_runs.csv, with the same columns as data/runs.csv. The single-number random factors
(sim/domain_randomization.py) are applied to the sensor readings through lidar_postprocess and
sonar_postprocess.

Settings:
    sensor   : "lidar" or "ultrasonic"      (default lidar)
    policy   : the path to policy_<sensor>.onnx  (default sim/rl/checkpoints/policy_<sensor>.onnx)
    episodes : a whole number                (default 50)
    pinned   : true or false. True means the "perfect simulation" settings, with no random variation
    out_csv  : a path that replaces the default output path

It needs numpy and onnxruntime in the ROS 2 Python environment (pip install onnxruntime).

It has NOT yet been run in a live ROS 2 and Gazebo session. The places that depend on versions
are marked  # VERIFY ON UBUNTU. The main ones are the /odom frame (this assumes it is measured
from the middle of the course; if the drive plugin publishes it relative to the start, add
self.spawn_world back in) and the call to the Gazebo set_pose service.
"""

from __future__ import annotations

import csv
import datetime as dt
import math
import os
import random
import subprocess
import sys
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64


# ---- find the project folder, so we can import the shared course and random-variation modules ---- #
def _find_repo() -> Path | None:
    env = os.environ.get("LEKIWI_REPO")
    if env and (Path(env) / "src/robot/course.py").exists():
        return Path(env)
    for base in (Path.cwd(), Path(__file__).resolve()):
        for p in [base, *base.parents]:
            if (p / "src/robot/course.py").exists():
                return p
    return None


REPO = _find_repo()
if REPO is None:
    sys.exit("Cannot find src/robot/course.py -- set  export LEKIWI_REPO=/path/to/lidar-vs-ultrasonic")
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "sim"))

from src.robot import course                                   # noqa: E402
import domain_randomization as dr                              # noqa: E402

# These must match sim/rl/world2d.py and src/robot/policy_runner.py
HZ = 50.0
V_MAX = 0.30
W_MAX = 2.2
BEAM_MAX_M = 3.5
STREAM_SWEEP_DPS = 450.0
EP_LEN_S = 30.0
CONE_R = course.CONE_RADIUS_M
ROBOT_R = course.ROBOT_RADIUS_M
HOLD_STEPS = max(1, round(course.HOLD_S * HZ))

# In arena.sdf (made by sim/gen_arena_sdf.py), the course is centred on the world origin.
# src/robot/course.py measures from a corner, so add half the size of the course.
CX = course.COURSE_LEN_X / 2.0
CY = course.COURSE_WID_Y / 2.0


class Avoider(Node):
    def __init__(self):
        super().__init__("avoider")
        self.declare_parameter("sensor", "lidar")
        self.declare_parameter("policy", "")
        self.declare_parameter("episodes", 50)
        self.declare_parameter("pinned", False)
        self.declare_parameter("out_csv", "")
        self.sensor = self.get_parameter("sensor").value
        self.episodes = int(self.get_parameter("episodes").value)
        self.pinned = bool(self.get_parameter("pinned").value)
        sen_key = "ultrasonic" if self.sensor in ("ultrasonic", "sonar") else "lidar"
        pol = self.get_parameter("policy").value or str(
            REPO / "sim" / "rl" / "checkpoints" / f"policy_{sen_key}.onnx")
        out = self.get_parameter("out_csv").value
        self.out_csv = Path(out) if out else REPO / "sim" / "results" / "sim_runs.csv"
        self.out_csv.parent.mkdir(parents=True, exist_ok=True)

        import onnxruntime as ort
        self.sess = ort.InferenceSession(pol, providers=["CPUExecutionProvider"])
        self.hdim = int(self.sess.get_inputs()[1].shape[-1])

        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.spin = self.create_publisher(Float64, "/spin_cmd", 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/sonar", self._on_sonar, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)

        self.scan_msg = self.sonar_msg = None
        self.pose = None                 # (x, y, heading), measured from the corner of the course
        self.vel = (0.0, 0.0, 0.0)       # (vx, vy, turn rate) in the robot's own frame
        self.spin_angle_deg = 0.0

        self.ep = 0
        self.state = "BOOT"
        self.rng = random.Random()
        self.n_per_session = 10
        self.dt = 1.0 / HZ
        self.create_timer(self.dt, self._tick)
        self.get_logger().info(f"avoider up: sensor={self.sensor} policy={pol} "
                               f"episodes={self.episodes} pinned={self.pinned} -> {self.out_csv}")

    # -- incoming messages --------------------------------------------------- #
    def _on_scan(self, m): self.scan_msg = m
    def _on_sonar(self, m): self.sonar_msg = m

    def _on_joints(self, m):
        if "ultrasonic_spin_joint" in m.name:
            rad = m.position[m.name.index("ultrasonic_spin_joint")]
            self.spin_angle_deg = ((math.degrees(rad) + 180.0) % 360.0) - 180.0

    def _on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x + CX, p.y + CY, yaw)          # VERIFY ON UBUNTU: /odom is measured from the middle of the world
        t = m.twist.twist
        self.vel = (t.linear.x, t.linear.y, t.angular.z)

    # -- resetting the world with a Gazebo service ----------------------------------- #
    def _set_pose(self, name, x, y, z, yaw=0.0):
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        req = (f'name: "{name}" position {{x: {x} y: {y} z: {z}}} '
               f'orientation {{x: 0 y: 0 z: {qz} w: {qw}}}')
        try:                                             # VERIFY ON UBUNTU
            subprocess.run(
                ["gz", "service", "-s", "/world/arena/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "500", "--req", req],
                check=False, capture_output=True, timeout=5)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"set_pose failed for {name}: {e}")

    def _random_spawn(self):
        """A checked start position inside the course, at least 0.2 m from every cone and from the target."""
        for _ in range(400):
            x = self.rng.uniform(0.3, course.COURSE_LEN_X - 0.3)
            y = self.rng.uniform(0.3, course.COURSE_WID_Y - 0.3)
            if course.goal_dist(x, y) < course.GOAL_RADIUS_M + 0.2:
                continue
            if min(math.hypot(x - cx, y - cy) for cx, cy in course.CONES_XY) < CONE_R + 0.2:
                continue
            return x, y, self.rng.uniform(-math.pi, math.pi)
        return 1.35, 3.28, 0.0

    def _reset_episode(self):
        ridx = self.ep % self.n_per_session
        self.cfg = (dr.PINNED if self.pinned else
                    dr.sample(seed=self.ep, run_idx=ridx, n_runs=self.n_per_session,
                              build_seed=self.ep // self.n_per_session))
        self.rng.seed(self.ep * 7919 + 13)
        sx, sy, sh = self._random_spawn()
        self._halt()
        self._set_pose("lekiwi_bot", sx - CX, sy - CY, 0.05, sh)      # in the world frame
        self.spin.publish(Float64(data=2.0 * math.pi * self.cfg.sonar_spin_hz))

        self.h = np.zeros((1, 1, self.hdim), np.float32)
        self.prev = np.zeros(2, np.float32)
        self.sweep_deg = self.rng.uniform(-180.0, 180.0)
        self.hold = 0
        self.n = 0
        self.min_clear = 1e9
        self.reaction = ""
        self.turned = False
        self._infer_cd = 0
        self._last_act = np.zeros(2, np.float32)
        self.t0 = self.get_clock().now()

    # -- sensing: turns the sensor data into one (direction in degrees, distance in cm) ------------------------ #
    def _beam(self):
        if self.sensor == "lidar":
            m = self.scan_msg
            self.sweep_deg = ((self.sweep_deg + STREAM_SWEEP_DPS * self.dt + 180.0) % 360.0) - 180.0
            b = self.sweep_deg
            if m is None:
                return b, dr.CLEAR_CM
            n = len(m.ranges)
            best = BEAM_MAX_M
            for off in (-2.0, 0.0, 2.0):                 # a small window around the sweep direction
                idx = int(round((math.radians(b + off) - m.angle_min) / m.angle_increment)) % n
                d = m.ranges[idx]
                if math.isfinite(d) and 0 < d < best:
                    best = d
            pairs = dr.lidar_postprocess([(b, min(best, BEAM_MAX_M) * 100.0)], self.cfg,
                                         moving=True, rng=self.rng, dark_bearing_deg=None)
            return pairs[0]
        # Ultrasonic: the head's angle, and the smallest distance across the cone
        b = self.spin_angle_deg
        m = self.sonar_msg
        raw = 4.0
        if m is not None:
            vals = [d for d in m.ranges if math.isfinite(d) and d > 0]
            raw = min(vals) if vals else m.range_max
        eff_a, d_cm = dr.sonar_postprocess(b, raw, self.cfg, moving=True, rng=self.rng,
                                           hard_angled=True, soft=False)   # every cone is slanted plastic
        return eff_a, d_cm

    # -- driving ------------------------------------------------------ #
    def _drive(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd.publish(t)

    def _halt(self):
        self.cmd.publish(Twist())

    def _nearest_cone_gap(self):
        x, y, _ = self.pose
        return min(math.hypot(x - cx, y - cy) for cx, cy in course.CONES_XY) - CONE_R - ROBOT_R

    # -- the main loop ------------------------------------------------ #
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

        elapsed = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        x, y, yaw = self.pose
        vx, vy, om = self.vel
        gap = self._nearest_cone_gap()
        self.min_clear = min(self.min_clear, max(gap, 0.0) * 100.0)

        b_deg, r_cm = self._beam()
        r_cm = min(r_cm, BEAM_MAX_M * 100.0)
        valid = 0.0 if r_cm >= BEAM_MAX_M * 100.0 - 0.1 else 1.0

        # Model the delay of the scan, decide and act loop: only decide again every control_latency_ms
        if self._infer_cd > 0:
            self._infer_cd -= 1
            a = self._last_act
        else:
            obs = np.array([[b_deg / 180.0, r_cm / (BEAM_MAX_M * 100.0), valid,
                             x, y, math.cos(yaw), math.sin(yaw),
                             vx, vy, om, self.prev[0], self.prev[1]]], np.float32)
            act, self.h = self.sess.run(["action", "h_out"], {"obs": obs, "h_in": self.h})
            a = np.clip(act[0], -1.0, 1.0)
            self._last_act = a
            self._infer_cd = max(0, round(dr.latency_ms(self.cfg, self.rng) / 1000.0 / self.dt) - 1)
        self.prev = a
        v = (a[0] * 0.5 + 0.5) * V_MAX
        w = a[1] * W_MAX
        self._drive(v, w)
        self.n += 1

        if not self.turned and abs(w) > 0.8 and abs(vx) > 0.02 and gap < 0.6:
            self.reaction = round(gap * 100.0, 1)
            self.turned = True

        self.hold = self.hold + 1 if course.in_goal(x, y) else 0

        done, note, coll = None, "", 0
        if gap <= 0.0:
            done, note, coll = True, "sim: cone", 1
        elif course.out_of_bounds(x, y):
            done, note = True, "sim: off-course"
        elif self.hold >= HOLD_STEPS:
            done, note = True, "sim: cleared"
        elif elapsed >= EP_LEN_S:
            done, note = True, "sim: timeout"

        if done:
            self._halt()
            self._log_row(coll, 0.0 if coll else self.min_clear, self.reaction, elapsed, note)
            self.ep += 1
            if self.ep >= self.episodes:
                self.get_logger().info(f"done: {self.ep} episodes -> {self.out_csv}")
                self.state = "DONE"
                rclpy.shutdown()
            else:
                self.state = "RESET"

    # -- logging (the same columns as data/runs.csv) ------------------------ #
    def _log_row(self, coll, clear, reaction, t, note):
        new = not self.out_csv.exists()
        lat = (dr.scan_period_s(self.cfg) * 1000.0 if self.sensor == "lidar"
               else dr.sonar_period_s(self.cfg, self.rng) * 1000.0)
        with self.out_csv.open("a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=[
                "run_id", "date", "session", "sensor", "lighting_lux", "battery_v_start",
                "robot_mass_g", "collision", "min_clearance_cm", "reaction_dist_cm",
                "time_s", "scan_latency_ms", "notes"])
            if new:
                w.writeheader()
            w.writerow({
                "run_id": f"S{self.ep:03d}", "date": dt.date.today().isoformat(),
                "session": "sim_pinned" if self.pinned else "sim",
                "sensor": "ultrasonic" if self.sensor in ("ultrasonic", "sonar") else "lidar",
                "lighting_lux": 400, "battery_v_start": 7.6, "robot_mass_g": 1180,
                "collision": coll, "min_clearance_cm": round(clear, 1),
                "reaction_dist_cm": reaction, "time_s": round(t, 2),
                "scan_latency_ms": round(lat, 1), "notes": note})
        self.get_logger().info(f"ep {self.ep:3d} {self.sensor:10s} {note:14s} "
                               f"clear={clear:.1f}cm t={t:.1f}s")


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
