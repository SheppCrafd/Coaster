"""
policy_runner.py  --  run a trained RL policy on the real robot at 50 Hz.

Loads the exported ONNX actor (sim/rl/checkpoints/policy_<sensor>.onnx), and every
20 ms: read ONE (bearing, range) from the sensor stream -> build the 5-number obs
(2 sensor + last command + valid flag, exactly as in training) -> ONNX forward
(carrying the GRU hidden state) -> (v, omega) -> motors.

    from src.robot.policy_runner import run_policy
    run_policy("sim/rl/checkpoints/policy_lidar.onnx", "lidar", timeout_s=30)

Needs onnxruntime (`pip install -r src/robot/requirements-pi.txt`). ~0.3 ms/step
on a Pi 4 -> 50 Hz with margin.
"""

from __future__ import annotations

import time

import numpy as np

from .motors import Drive, V_REF

HZ = 50.0
V_MAX = 0.30
W_MAX = 2.2
BEAM_MAX_CM = 350.0        # must match sim/rl/world2d.BEAM_MAX_M * 100


def run_policy(onnx_path: str, sensor_name: str, *, timeout_s: float = 30.0,
               on_step=None) -> dict:
    import onnxruntime as ort
    from .sensors import make_sensor, BIG_CM

    sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    hidden = int(sess.get_inputs()[1].shape[-1])
    h = np.zeros((1, 1, hidden), np.float32)
    prev = np.zeros(2, np.float32)

    sensor = make_sensor(sensor_name)
    drive = Drive(simulate=(sensor_name == "fake"))
    dt = 1.0 / HZ
    t0 = time.perf_counter()
    nxt = t0
    steps = 0
    lat = []
    try:
        while time.perf_counter() - t0 < timeout_s:
            b_deg, r_cm = sensor.read_stream(dt)
            lat.append(sensor.last_scan_latency_ms)
            valid = 0.0 if r_cm >= BIG_CM else 1.0
            obs = np.array([[b_deg / 180.0,
                             min(r_cm, BEAM_MAX_CM) / BEAM_MAX_CM,
                             prev[0], prev[1], valid]], np.float32)
            action, h = sess.run(["action", "h_out"], {"obs": obs, "h_in": h})
            a = np.clip(action[0], -1.0, 1.0)
            prev = a
            v = (a[0] * 0.5 + 0.5) * V_MAX
            w = a[1] * W_MAX
            drive.velocity(float(v), float(w))
            if on_step:
                on_step((b_deg, r_cm), (v, w))
            steps += 1
            nxt += dt
            slack = nxt - time.perf_counter()
            if slack > 0:
                time.sleep(slack)
    except KeyboardInterrupt:
        pass
    finally:
        drive.stop()
        sensor.close()
    elapsed = time.perf_counter() - t0
    return {
        "elapsed_s": round(elapsed, 2),
        "scan_latency_ms": round(sum(lat) / len(lat), 1) if lat else 0.0,
        "turns": 0,
        "hz": round(steps / elapsed, 1) if elapsed else 0.0,
    }
