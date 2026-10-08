"""
policy_runner.py  --  run the classical perception -> localize -> plan pipeline
on the real robot at a 50 Hz TARGET rate.

No neural network, no ONNX. The planner starts from the known hero cone map
(course.CONES_XY) seeded into perception.ConeMap at t=0 -- collision-free
against the full known course from step one -- and keeps accepting NEW
detections during the run (perception.classify_scan on a rolling window), so
anything not on the known map (a real-world stress-test object, a build-
tolerance-shifted cone) still gets picked up and avoided. Every control step:
  1. read ONE (bearing, range) sample from the sensor stream
  2. dead-reckon pose (byte-identical recurrence to sim/rl/world2d.World.step:
     integrate the MEASURED gyro yaw rate + encoder speed using the REAL
     elapsed dt, not an assumed fixed one -- a slipped tick still integrates
     correctly, it just contributes a slightly different dt)
  3. feed the sample to perception.ConeMap (rolling-window cone detection,
     merged into a persistent room-frame cone list) and to the continuous
     TrackingLocalizer (wall-only scan-match drift correction)
  4. Navigator.action(pose, cones, beam) -> (v, w) -- A* on the room rectangle
     inflated by the live cone list, replanned every step, backed by the
     beam-reactive layer for anything not yet classified
  5. (v, w) -> motors

Startup (once per run): the robot holds still ~SPIN_SECONDS while the sensor
head sweeps; localize.SpinLocalizer scan-matches that sweep against the known
room rectangle + the known 14-cone map. A wall-only match is exactly symmetric
under a 180deg rotation and CANNOT be broken by any self-generated motion
(proved, not just measured -- see localize.py's module docstring); the known
cone layout is not symmetric, so folding it into the same match resolves
orientation directly. This is the classical replacement for the old NN
sign-classifier head; see docs/how-it-works.md.

50 Hz is a TARGET, not a hard guarantee -- a stock Linux kernel on the Pi is
not a real-time OS. Two things keep a missed tick from silently corrupting the run:
  * every step uses the REAL measured dt for the odometry integral (see
    point 2 above), so an occasional slipped tick does not desync the pose
    estimate from wall-clock reality.
  * on start, best-effort request a real-time (SCHED_FIFO) scheduling
    priority to cut down scheduling jitter -- silently a no-op if not
    permitted (needs root, or a `chrt`-capable setup); this REDUCES jitter,
    it does not eliminate it.

    from src.robot.policy_runner import run_policy
    run_policy("lidar")   # place it anywhere, at any rotation

Needs numpy only (no onnxruntime any more; see requirements-pi.txt).
"""
from __future__ import annotations

import math
import time

from . import course
from .motors import Drive
from .odometry import Odometry
from .navigator import Navigator
from .perception import ConeMap
from .localize import (SpinLocalizer, SPIN_SECONDS, STARTUP_CONF_MIN, STARTUP_MAX_WINDOWS,
                       STARTUP_MAX_TURNS, STARTUP_TURN_DEG, STARTUP_TURN_RATE, STARTUP_TURN_MAX_S,
                       STARTUP_SETTLE_S, carry_pose,
                       TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)

HZ = 50.0                  # loop-rate TARGET (pacing only -- see module docstring)
DT_NOM = 1.0 / HZ
DT_MIN, DT_MAX = 1.0e-3, 0.10   # clamp on the measured per-step dt -- SAME as sim/rl/world2d
V_MAX = 0.30
W_MAX = 2.2
MOTOR_TAU = 0.12           # must match world2d.Dynamics.motor_tau nominal / MOTOR_TAU_ODO


def _boost_priority() -> None:
    """Best-effort real-time scheduling to cut scheduling jitter on the loop
    below. Silently does nothing if unsupported/unprivileged -- this REDUCES
    jitter, it is not a hard 50 Hz guarantee (see module docstring)."""
    try:
        import os
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(10))
    except Exception:
        pass


def _spin_acquire(sensor, drive, odo, sensor_name, spin_seconds=SPIN_SECONDS, loc=None):
    """Hold still, sweep, accumulate raw samples against the known hero map
    (the real robot only ever runs the hero course -- SpinLocalizer's default
    `known_cones=None` already matches it). -> SpinLocalizer."""
    if loc is None:
        loc = SpinLocalizer(beam_half_deg=course.match_beam_half_deg(sensor_name))
    drive.velocity(0.0, 0.0)
    ts = time.perf_counter()
    pt = ts - DT_NOM
    while time.perf_counter() - ts < spin_seconds:
        n0 = time.perf_counter()
        dt = min(max(n0 - pt, DT_MIN), DT_MAX)
        pt = n0
        b, r = sensor.read_stream(dt)
        loc.feed(b, r, 0.0, 0.0, 0.0)              # blind: odom held at (0,0,0) through the spin
        slack = DT_NOM - (time.perf_counter() - n0)
        if slack > 0:
            time.sleep(slack)
    return loc


def _scan_from_here(sensor, drive, odo, sensor_name):
    """Up to STARTUP_MAX_WINDOWS stationary sweeps from one heading -> best solve."""
    loc = _spin_acquire(sensor, drive, odo, sensor_name)
    best = loc.solve()
    for _ in range(STARTUP_MAX_WINDOWS - 1):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        loc = _spin_acquire(sensor, drive, odo, sensor_name, loc=loc)   # stay still, add another sweep
        s = loc.solve()
        if s is not None and (best is None or s[3] > best[3]):
            best = s
    return best


def _turn_in_place(sensor, drive, odo):
    """Turn left by STARTUP_TURN_DEG on the gyro, then settle. -> odom displacement.
    Same command sequence and odometry integration as sim/rl/eval._turn_in_place."""
    x = y = yaw = 0.0
    target = math.radians(STARTUP_TURN_DEG)

    def tick(w_cmd, pt):
        n0 = time.perf_counter()
        dt = min(max(n0 - pt, DT_MIN), DT_MAX)
        sensor.read_stream(dt)                        # the stream keeps flowing, unused
        drive.velocity(0.0, w_cmd)
        gyro_w, enc_v, _ = odo.update(dt, 0.0, w_cmd)
        nonlocal x, y, yaw
        yaw = (yaw + gyro_w * dt + math.pi) % (2 * math.pi) - math.pi
        x += enc_v * math.cos(yaw) * dt
        y += enc_v * math.sin(yaw) * dt
        slack = DT_NOM - (time.perf_counter() - n0)
        if slack > 0:
            time.sleep(slack)
        return n0

    pt = time.perf_counter() - DT_NOM
    for _ in range(int(round(STARTUP_TURN_MAX_S / DT_NOM))):
        if abs(yaw) >= target:
            break
        pt = tick(STARTUP_TURN_RATE, pt)
    for _ in range(int(round(STARTUP_SETTLE_S / DT_NOM))):
        pt = tick(0.0, pt)
    drive.velocity(0.0, 0.0)
    return x, y, yaw


def _resolve_startup_pose(sensor, drive, odo, sensor_name):
    """-> (x, y, yaw, conf) or None (localization failed)."""
    # Null the gyro bias ONCE, while the robot is still dead still from being placed.
    # Re-measuring it after a startup turn would bake the motors' coast-down into the
    # bias for the whole run (the sim's gyro bias is likewise fixed for the episode).
    drive.velocity(0.0, 0.0)
    odo.calibrate()
    best = _scan_from_here(sensor, drive, odo, sensor_name)
    for _ in range(STARTUP_MAX_TURNS):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        d = _turn_in_place(sensor, drive, odo)
        if best is not None:
            best = (*carry_pose(best[:3], d), best[3])
        s = _scan_from_here(sensor, drive, odo, sensor_name)
        if s is not None and (best is None or s[3] > best[3]):
            best = s
    return best


def run_policy(sensor_name: str, *, timeout_s: float = course.EPISODE_TIMEOUT_S, on_step=None) -> dict:
    from .sensors import make_sensor

    _boost_priority()
    sensor = make_sensor(sensor_name)
    drive = Drive(simulate=(sensor_name == "fake"))
    odo = Odometry(simulate=(sensor_name == "fake"))

    resolved = _resolve_startup_pose(sensor, drive, odo, sensor_name)
    if resolved is None:
        drive.stop()
        sensor.close()
        return {"outcome": "localization_failed", "elapsed_s": 0.0, "hz": 0.0,
                "scan_latency_ms": 0.0, "turns": 0}
    x, y, yaw, loc_conf = resolved

    nav = Navigator(sensor_name)
    nav.new_episode()
    cone_map = ConeMap(bounds=(0.0, course.COURSE_LEN_X, 0.0, course.COURSE_WID_Y))
    for cx, cy in course.CONES_XY:          # known hero map -- exact, room frame already
        cone_map.seed(cx, cy, course.CONE_RADIUS_M, known=True)

    tracker = TrackingLocalizer(beam_half_deg=course.match_beam_half_deg(sensor_name))
    _T = (0.0, 0.0, 0.0)                               # odom->room correction transform

    v_est = w_est = 0.0
    # The timeout counts from when the robot starts driving, after startup
    # (docs/procedure.md#the-course, "Timeout"); the sim's AvoidEnv.start_clock() does the same.
    t0 = time.perf_counter()
    nxt = t0 + DT_NOM
    prev_t = t0 - DT_NOM
    steps = 0
    lat = []
    hold = 0
    hold_req = max(1, round(course.HOLD_S / DT_NOM))
    outcome = "timeout"
    try:
        while time.perf_counter() - t0 < timeout_s:
            now0 = time.perf_counter()
            dt = min(max(now0 - prev_t, DT_MIN), DT_MAX)
            prev_t = now0

            b_deg, r_cm = sensor.read_stream(dt)
            lat.append(sensor.last_scan_latency_ms)

            _T = track_step(tracker, _T, (b_deg, r_cm), (x, y, yaw), steps)
            px, py, pyaw = apply_T(x, y, yaw, _T)          # drift-corrected room pose
            cone_map.feed(b_deg, r_cm, px, py, pyaw)
            _cap = speed_cap_from_conf(tracker.conf)       # localisation-health governor

            a = nav.action(px, py, pyaw, cones=cone_map.as_list(),
                          beam=(b_deg, r_cm), speed_cap=_cap)

            v_cmd = (a[0] * 0.5 + 0.5) * V_MAX
            w_cmd = a[1] * W_MAX
            drive.velocity(float(v_cmd), float(w_cmd))

            # integrate the MEASURED gyro yaw rate + encoder speed -- byte-identical
            # to sim/rl/world2d.World.step: yaw first, then x,y with the updated yaw.
            gyro_w, enc_v, w_est = odo.update(dt, v_cmd, w_cmd)
            v_est = enc_v
            yaw = (yaw + gyro_w * dt + math.pi) % (2 * math.pi) - math.pi
            x += enc_v * math.cos(yaw) * dt
            y += enc_v * math.sin(yaw) * dt

            cx, cy, cyaw = apply_T(x, y, yaw, _T)          # corrected
            hold = hold + 1 if course.in_goal(cx, cy, cyaw, sensor_name) else max(0, hold - 1)
            if on_step:
                on_step((b_deg, r_cm), (v_cmd, w_cmd), (x, y, yaw))
            steps += 1

            if hold >= hold_req:
                outcome = "cleared"; break
            if course.out_of_bounds(cx, cy, cyaw, sensor_name):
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
    # pipeline smoke test on the Pi -- confirms the loop holds ~50 Hz with no
    # net to load. Use --sensor fake first (no hardware).
    #   python -m src.robot.policy_runner fake
    import sys
    name = sys.argv[1] if len(sys.argv) > 1 else "fake"
    tele = run_policy(name, timeout_s=float(sys.argv[2]) if len(sys.argv) > 2 else 6.0)
    print(f"  loop {tele.get('hz', 0)} Hz   scan {tele.get('scan_latency_ms', 0)} ms   -> {tele['outcome']}")
    if "pose_est" in tele:
        print(f"  pose_est {tele['pose_est']}   goal_dist {tele.get('goal_dist_m')} m")
    if tele.get("hz", 50) and tele["hz"] < 45:
        print("  !! loop below 45 Hz -- check CPU load / SCHED_FIFO permission")
