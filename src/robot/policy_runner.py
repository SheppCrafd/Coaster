"""
policy_runner.py  --  run a trained RL policy on the real robot at 50 Hz.

Loads the exported ONNX actor (sim/rl/checkpoints/policy_<sensor>.onnx). Every
20 ms:

  1. read ONE (bearing, range) from the sensor stream
  2. dead-reckon the robot's pose: first-order-lag the commanded (v, omega) the
     same way world2d does (motor_tau), integrate a unicycle model from the
     given spawn.  The robot has no wheel encoders -- this open-loop odometry is
     exactly what the sim trained against (world2d.World.step).
  3. record the hit in a PERSISTENT episode obstacle map (odometry frame, from
     the scan origin) -- every point measured this run is kept until the run
     ends; a re-measured point updates in place
  4. build the 84-number obs via the shared src/robot/obs_spec.build_obs:
     current beam(3) + odom pose(4) + body vel(3) + last cmd(2) + the 24 map
     points nearest the robot, in the body frame (24x3)
  5. ONNX forward, carrying the 2-layer GRU hidden state
  6. (v, omega) -> motors

    from src.robot.policy_runner import run_policy
    run_policy("sim/rl/checkpoints/policy_lidar.onnx", "lidar",
               timeout_s=45)   # plop it anywhere, any rotation -- no power-on input needed

Needs onnxruntime + numpy (`pip install -r src/robot/requirements-pi.txt`).
"""

from __future__ import annotations

import math
import time
from collections import deque

import numpy as np

from . import course
from .motors import Drive
from .odometry import Odometry
from .navigator import Navigator, pose_from_loc
from .obs_spec import build_obs, new_scan, BEAM_MAX_M

HZ = 50.0                  # loop-rate TARGET (pacing only)
DT_NOM = 1.0 / HZ
DT_MIN, DT_MAX = 1.0e-3, 0.10   # clamp on the measured per-step dt -- SAME as sim/rl/world2d
V_MAX = 0.30
W_MAX = 2.2
BEAM_MAX_CM = BEAM_MAX_M * 100.0
MOTOR_TAU = 0.12           # must match world2d.Dynamics.motor_tau nominal / MOTOR_TAU_ODO
# scan origin: MEASURE on the built robot (tape from the wheel-axle centreline to
# the LiDAR window / to the sonar turret spin axis) and set it in obs_spec.py.


def run_policy(onnx_path: str, sensor_name: str, *, spawn=(0.0, 0.0, 0.0),
               timeout_s: float = 45.0, on_step=None) -> dict:
    import onnxruntime as ort
    from .sensors import make_sensor
    from .localize import (SpinLocalizer, SPIN_SECONDS,           # (Change 41) SHARED with eval.py
                           TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)

    # FULLY BLIND deploy (Change 28's human-supplied heading was REVERTED 9/5 --
    # see sim/rl/ladder_log.md "PLAN LOCKED"). The robot is plopped ANYWHERE, any
    # rotation, no operator input. `spawn` is ignored except as the pre-localiser
    # odom origin (always (0,0,0)). On power-on the robot holds still ~SPIN_SECONDS
    # while the sensor head sweeps; SpinLocalizer scan-matches that sparse stream
    # against the known room + 14-cone map and resolves the start pose, which then
    # seeds odom. env.py runs the byte-identical routine in sim -> RTSG zero.
    sx, sy, sh_deg = spawn

    sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    h_shape = sess.get_inputs()[1].shape                # (n_gru_layers, 1, hidden)
    n_layers, hidden = int(h_shape[0]), int(h_shape[-1])
    h = np.zeros((n_layers, 1, hidden), np.float32)
    prev = np.zeros(2, np.float32)
    scan = new_scan()                              # rolling range scan (odom-world frame)

    sensor = make_sensor(sensor_name)
    drive = Drive(simulate=(sensor_name == "fake"))
    odo = Odometry(simulate=(sensor_name == "fake"))   # (Change 35) IMU gyro + wheel encoders
    nav = Navigator()                                  # (Change 40) shared A* + pure-pursuit
    nav.new_episode()
    # (Change 41) continuous bounded local scan-match pose tracker -- corrects the
    # ~0.3 m odom drift that accumulates over the traverse. SAME class + driver as
    # sim/rl/eval.py. beam_half_deg matches the sim sonar cone (pinned 14 deg).
    _bh = 14.0 if sensor_name in ("sonar", "ultrasonic") else 0.5
    tracker = TrackingLocalizer(beam_half_deg=_bh)
    _T = (0.0, 0.0, 0.0)                               # odom->room correction transform

    # dead-reckoned pose + velocity estimate. HEADING integrates the measured gyro
    # yaw rate, POSITION the measured encoder speed -- byte-identical recurrence to
    # sim/rl/world2d.World.step (Change 35). w_est is the command low-pass only
    # (obs telemetry slot, == world2d.ow).
    x, y, yaw = float(sx), float(sy), math.radians(sh_deg)
    v_est = w_est = 0.0

    # ---- startup localisation: hold still ~SPIN_SECONDS, sweep, scan-match ---- #
    loc = SpinLocalizer()
    _ts = time.perf_counter()
    _pt = _ts - DT_NOM
    drive.velocity(0.0, 0.0)
    odo.calibrate()                               # robot is dead still -> null the gyro bias
    while time.perf_counter() - _ts < SPIN_SECONDS:
        _n0 = time.perf_counter()
        _dt = min(max(_n0 - _pt, DT_MIN), DT_MAX)
        _pt = _n0
        _b, _r = sensor.read_stream(_dt)
        loc.feed(_b, _r, yaw, x, y)               # yaw,x,y still 0 here -- blind
        _slack = DT_NOM - (time.perf_counter() - _n0)
        if _slack > 0:
            time.sleep(_slack)
    _est = loc.solve()
    loc_conf = 0.0
    if _est is not None:
        x, y, yaw, loc_conf = _est               # resolved room pose seeds odom

    t0 = time.perf_counter()
    nxt = t0 + DT_NOM
    prev_t = t0 - DT_NOM          # so the first step's measured dt is ~DT_NOM, not ~0
    steps = 0
    lat = []
    hold = 0
    hold_req = max(1, round(course.HOLD_S / DT_NOM))
    outcome = "timeout"
    try:
        while time.perf_counter() - t0 < timeout_s:
            # REAL elapsed time since the last iteration -- odometry + the virtual
            # LiDAR sweep advance by this, exactly as world2d.World.step does with
            # its own true dt. There is no privileged fixed rate.
            now0 = time.perf_counter()
            dt = min(max(now0 - prev_t, DT_MIN), DT_MAX)
            prev_t = now0

            b_deg, r_cm = sensor.read_stream(dt)
            lat.append(sensor.last_scan_latency_ms)

            # exactly the same builder the training env runs (src/robot/obs_spec)
            obs = np.asarray([build_obs(b_deg, r_cm, x, y, yaw, v_est, w_est,
                                        prev, scan)], np.float32)

            # (Change 40) HYBRID: the net is a SLAM front end -- take its `loc`
            # (room<->odom transform estimate), correct the dead-reckoned pose,
            # and let the SHARED navigator (A* on the known cone map + pure-pursuit,
            # src/robot/navigator.py -- the SAME file sim/rl/eval.py runs) drive.
            # `action` is still exported but unused here (end-to-end learned nav
            # would not clear the field). RTSG zero: same loc, same navigator.
            _act, h, loc = sess.run(["action", "h_out", "loc"], {"obs": obs, "h_in": h})
            # (Change 41) net sign-flip -> bounded local scan-match tracker -> nav.
            # Byte-identical to sim/rl/eval.py's hybrid branch. RTSG zero.
            _lr = np.asarray(loc).reshape(-1)
            fx, fy, fyaw = pose_from_loc(x, y, yaw, _lr)
            _T = track_step(tracker, _T, (b_deg, r_cm), (fx, fy, fyaw), steps, loc_row=_lr)
            px, py, pyaw = apply_T(fx, fy, fyaw, _T)          # drift-corrected room pose
            _cap = speed_cap_from_conf(tracker.conf)          # localisation-health governor (SHARED)
            a = np.asarray(nav.action(px, py, pyaw, beam=(b_deg, r_cm), speed_cap=_cap), np.float32)
            prev = a

            v_cmd = (a[0] * 0.5 + 0.5) * V_MAX
            w_cmd = a[1] * W_MAX
            drive.velocity(float(v_cmd), float(w_cmd))

            # (Change 35) integrate the MEASURED gyro yaw rate + encoder speed --
            # byte-identical to sim/rl/world2d.World.step: yaw first, then x,y with
            # the updated yaw. w_est is the command low-pass (obs slot only).
            gyro_w, enc_v, w_est = odo.update(dt, v_cmd, w_cmd)
            v_est = enc_v
            yaw = (yaw + gyro_w * dt + math.pi) % (2 * math.pi) - math.pi
            x += enc_v * math.cos(yaw) * dt
            y += enc_v * math.sin(yaw) * dt

            cx, cy, cyaw = apply_T(*pose_from_loc(x, y, yaw, np.asarray(loc).reshape(-1)), _T)  # corrected
            hold = hold + 1 if course.in_goal(cx, cy, cyaw) else max(0, hold - 1)
            if on_step:
                on_step((b_deg, r_cm), (v_cmd, w_cmd), (x, y, yaw))
            steps += 1

            if hold >= hold_req:
                outcome = "cleared"; break
            if course.out_of_bounds(cx, cy):
                outcome = "out_of_bounds"; break

            nxt += DT_NOM
            now = time.perf_counter()
            # a scheduler hiccup can leave nxt far in the past; catching that backlog
            # up would fire a burst of near-zero-dt commands at the motors. Cap the
            # slip at a few periods and resync instead.
            if nxt < now - 5 * DT_NOM:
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
        "loc_conf": round(loc_conf, 3),
    }


if __name__ == "__main__":
    # pipeline smoke test on the Pi -- confirms the ONNX loads, the 84-number obs is
    # the right shape, inference runs and the loop holds ~50 Hz. Use --sensor fake
    # first (no hardware), then the real sensor with the wheels off the ground.
    #   python -m src.robot.policy_runner sim/rl/checkpoints/policy_lidar.onnx fake
    import sys
    onnx = sys.argv[1] if len(sys.argv) > 1 else "sim/rl/checkpoints/policy_lidar.onnx"
    name = sys.argv[2] if len(sys.argv) > 2 else "fake"
    tele = run_policy(onnx, name, timeout_s=float(sys.argv[3]) if len(sys.argv) > 3 else 6.0)
    print(f"  loop {tele['hz']} Hz   scan {tele['scan_latency_ms']} ms   -> {tele['outcome']}")
    print(f"  pose_est {tele['pose_est']}   goal_dist {tele['goal_dist_m']} m")
    if tele["hz"] < 45:
        print("  !! loop below 45 Hz -- widen sim/rl/env ctrl_hz to match, or trim the net")
