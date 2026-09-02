"""
policy_runner.py  --  run a trained RL policy on the real robot at 50 Hz.

Loads the exported ONNX actor (sim/rl/checkpoints/policy_<sensor>.onnx). Every
20 ms:

  1. read ONE (bearing, range) from the sensor stream
  2. dead-reckon the robot's pose: first-order-lag the commanded (v, omega) the
     same way world2d does (motor_tau), integrate a unicycle model from the
     given spawn.  The robot has no wheel encoders -- this open-loop odometry is
     exactly what the sim trained against (world2d.World.step + base_pose_2d).
  3. build the 12-number obs  (identical layout to sim/rl/env.py:_obs)
  4. ONNX forward, carrying the GRU hidden state
  5. (v, omega) -> motors

    from src.robot.policy_runner import run_policy
    run_policy("sim/rl/checkpoints/policy_lidar.onnx", "lidar",
               spawn=(1.35, 3.28, 0.0), timeout_s=45)

Needs onnxruntime + numpy (`pip install -r src/robot/requirements-pi.txt`).
"""

from __future__ import annotations

import math
import time
from collections import deque

import numpy as np

from . import course
from .motors import Drive

HZ = 50.0
V_MAX = 0.30
W_MAX = 2.2
BEAM_MAX_CM = 350.0        # must match sim/rl/world2d.BEAM_MAX_M * 100
MOTOR_TAU = 0.12           # must match world2d.Dynamics.motor_tau nominal
CLOUD_PTS = 24             # must match sim/rl/env.CLOUD_PTS -- rolling local obstacle cloud
# scan origin ahead of robot centre (nominal; sim spans a DR range around these)
LIDAR_FWD_M = 0.055
SONAR_FWD_M = 0.034
SONAR_ARM_M = 0.055       # HC-SR04 head radius from the turret spin axis


def run_policy(onnx_path: str, sensor_name: str, *, spawn=None, timeout_s: float = 45.0,
               on_step=None) -> dict:
    import onnxruntime as ort
    from .sensors import make_sensor

    sx, sy, sh_deg = spawn if spawn is not None else course.EXAMPLE_SPAWN

    sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    h_shape = sess.get_inputs()[1].shape                # (n_gru_layers, 1, hidden)
    n_layers, hidden = int(h_shape[0]), int(h_shape[-1])
    h = np.zeros((n_layers, 1, hidden), np.float32)
    prev = np.zeros(2, np.float32)
    cloud: deque = deque(maxlen=CLOUD_PTS)          # rolling local obstacle point cloud (odom frame)
    BEAM_MAX_M = BEAM_MAX_CM / 100.0
    _sonar = sensor_name == "ultrasonic"
    S_FWD = SONAR_FWD_M if _sonar else LIDAR_FWD_M
    S_ARM = SONAR_ARM_M if _sonar else 0.0

    sensor = make_sensor(sensor_name)
    drive = Drive(simulate=(sensor_name == "fake"))

    # dead-reckoned pose + lagged velocity estimate (mirrors world2d.World.step)
    x, y, yaw = float(sx), float(sy), math.radians(sh_deg)
    v_est = w_est = 0.0

    dt = 1.0 / HZ
    t0 = time.perf_counter()
    nxt = t0
    steps = 0
    lat = []
    hold = 0
    hold_req = max(1, round(course.HOLD_S * HZ))
    outcome = "timeout"
    try:
        while time.perf_counter() - t0 < timeout_s:
            b_deg, r_cm = sensor.read_stream(dt)
            lat.append(sensor.last_scan_latency_ms)
            r_cm = min(r_cm, BEAM_MAX_CM)
            r_m = r_cm / 100.0
            b_n = b_deg / 180.0
            r_n = r_cm / BEAM_MAX_CM
            valid = 0.0 if r_cm >= BEAM_MAX_CM - 0.1 else 1.0

            # a valid hit -> its point in the odometry frame, from the SCAN origin
            # (mast/turret fwd offset + sonar head arm); then project every stored
            # point into the CURRENT odometry-body frame
            if valid:
                wa = yaw + math.radians(b_deg)
                sx = x + S_FWD * math.cos(yaw) + S_ARM * math.cos(wa)
                sy = y + S_FWD * math.sin(yaw) + S_ARM * math.sin(wa)
                cloud.append((sx + r_m * math.cos(wa), sy + r_m * math.sin(wa)))
            cy_, sy_ = math.cos(yaw), math.sin(yaw)
            pts = []
            for hx, hy in cloud:
                dx, dy = hx - x, hy - y
                pts.append((( dx * cy_ + dy * sy_) / BEAM_MAX_M,
                            (-dx * sy_ + dy * cy_) / BEAM_MAX_M, 1.0))
            pts += [(0.0, 0.0, 0.0)] * (CLOUD_PTS - len(pts))

            obs = np.array([[
                b_n, r_n, valid,
                x, y, cy_, sy_,
                v_est, 0.0, w_est,
                prev[0], prev[1],
                *[u for p in pts for u in p],
            ]], np.float32)

            action, h = sess.run(["action", "h_out"], {"obs": obs, "h_in": h})
            a = np.clip(action[0], -1.0, 1.0)
            prev = a
            v_cmd = (a[0] * 0.5 + 0.5) * V_MAX
            w_cmd = a[1] * W_MAX
            drive.velocity(float(v_cmd), float(w_cmd))

            # integrate the same lagged unicycle the sim uses
            k = dt / MOTOR_TAU
            v_est += k * (v_cmd - v_est)
            w_est += k * (w_cmd - w_est)
            yaw = (yaw + w_est * dt + math.pi) % (2 * math.pi) - math.pi
            x += v_est * math.cos(yaw) * dt
            y += v_est * math.sin(yaw) * dt

            hold = hold + 1 if course.in_goal(x, y) else 0
            if on_step:
                on_step((b_deg, r_cm), (v_cmd, w_cmd), (x, y, yaw))
            steps += 1

            if hold >= hold_req:
                outcome = "cleared"; break
            if course.out_of_bounds(x, y):
                outcome = "out_of_bounds"; break

            nxt += dt
            now = time.perf_counter()
            # a scheduler hiccup can leave nxt far in the past; catching that backlog
            # up would fire a burst of near-zero-dt commands at the motors. Cap the
            # slip at a few periods and resync instead.
            if nxt < now - 5 * dt:
                nxt = now
            slack = nxt - now
            if slack > 0:
                time.sleep(slack)
    except KeyboardInterrupt:
        outcome = "interrupted"
    finally:
        drive.stop()
        sensor.close()

    elapsed = time.perf_counter() - t0
    return {
        "elapsed_s": round(elapsed, 2),
        "scan_latency_ms": round(sum(lat) / len(lat), 1) if lat else 0.0,
        "turns": 0,
        "hz": round(steps / elapsed, 1) if elapsed else 0.0,
        "outcome": outcome,
        "pose_est": (round(x, 3), round(y, 3), round(math.degrees(yaw), 1)),
        "goal_dist_m": round(course.goal_dist(x, y), 3),
    }
