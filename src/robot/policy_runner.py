"""
policy_runner.py  --  runs the whole robot program on the real robot, aiming for 50 updates a second.
The steps are: see (perception), find its position (localize), and plan and steer (navigator).

It uses no neural network. The planner starts with the measured wall-and-cone map of the
selected course, so it avoids every cone from the first step. The live sensor dots only make
small, bounded corrections to that existing geometry; a close-range reflex handles anything
that is not in the course map. On every control step it does this:
  1. Read ONE (direction, distance) reading from the sensor.
  2. Update the position estimate by dead reckoning. This uses exactly the same steps as
     sim/rl/world2d.World.step. It adds up the MEASURED turn rate (gyro) and wheel speed
     (wheel sensors), using the REAL time since the last step, not an assumed fixed time.
     A late step still adds up correctly. It just uses a slightly different time.
  3. Give the reading to WorldMap and to the continuous TrackingLocalizer (which matches
     walls and cones to correct drift). FittedCourseMap turns confirmed dots back into
     fitted wall lines and equal-radius cone circles.
  4. Navigator.action(pose, cones, walls, beam) returns (v, w). It plans a path on the
     fitted geometry, re-plans every step, and is backed by the close-range safety layer.
  5. Send (v, w) to the motors.

At the start (once per run), the robot stands still for about SPIN_SECONDS while the sensor head
sweeps. localize.SpinLocalizer compares that sweep with the known room rectangle and the known
14-cone map. Matching against the walls alone gives the same answer after a half-turn (180
degrees), and no movement the robot makes by itself can settle which is which. The known cone layout is not
symmetric, so including it in the match settles the direction straight away. The implementation
is rule-based; see docs/how-it-works.md.

50 per second is a TARGET, not a guarantee. A standard Linux system on the Pi is not
a "real-time" system. Two things stop a late step from quietly spoiling the run:
  * Every step uses the REAL measured time for the position sum (see step 2 above). So an
    occasional late step does not put the position estimate out of step with the real clock.
  * At the start, the program asks for a real-time (SCHED_FIFO) scheduling priority, as a best
    effort, to cut down delays. It silently does nothing if that is not allowed (it
    needs root, or a setup that supports `chrt`). This REDUCES delays; it does not remove them.

    from src.robot.policy_runner import run_policy
    run_policy("lidar")   # put the robot down anywhere, facing any direction

This needs only numpy (onnxruntime is no longer needed; see requirements-pi.txt).

IN SHORT (two paragraphs)
-------------------------
This is the program the real robot runs from switch-on to the end of a run. It starts by
working out where it is: it stands still, sweeps its sensor round, and matches what it sees
against the known room and cone map (localize.py). If it is not sure enough, it sweeps again,
and if that still fails it turns 70 degrees on the spot and tries from a new angle. Once it
knows where it is, it starts the clock and enters its main loop, which aims to run 50 times a
second. Each time round it reads one distance, corrects its position estimate slightly
    against the walls and cones, redraws its persistent raw-dot world map from the corrected
IMU-and-wheel pose, fits the existing wall-and-cone map to those dots, asks the navigator for
a speed and a turn, sends those to the motors, and adds the measured movement (gyro and wheel
ticks) to its position.

The run ends when the robot has stayed inside the goal circle long enough, when it touches
the edge of the arena, or when time runs out. Every step uses the real time that has passed
since the last one, not an assumed 1/50 s, so a late step on the Pi (which is not built
for exact timing) does not throw the position out. The simulation (sim/rl/eval.py) runs
exactly the same steps with the same shared code, which is how the sim's results carry
over to the real robot.

WORDS USED BELOW
  * "pose": position and heading together, (x, y, yaw).
  * "yaw": heading, the direction the robot faces, in radians (0 = along the room's x axis).
  * "dead reckoning": adding up measured turns and distances to keep track of the position.
  * "SCHED_FIFO": a Linux setting that lets this program jump ahead of others for CPU time.
"""
from __future__ import annotations

import logging

_LOG = logging.getLogger('robot.policy_runner')

import math
import time

from . import course
from .motors import Drive
from .odometry import Odometry
from .navigator import Navigator
from .perception import FittedCourseMap, WorldMap
from .sensor_timing import RawStop, raw_stop_cm
from .localize import (SpinLocalizer, SPIN_SECONDS, STARTUP_CONF_MIN, STARTUP_MAX_WINDOWS,
                       STARTUP_MAX_TURNS, STARTUP_TURN_DEG, STARTUP_TURN_RATE, STARTUP_TURN_MAX_S,
                       STARTUP_SETTLE_S, carry_pose,
                       TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)

HZ = 50.0                  # the TARGET number of steps per second (it only sets the pace; see the description at the top)
DT_NOM = 1.0 / HZ
DT_MIN, DT_MAX = 1.0e-3, 0.10   # the lowest and highest time per step we accept. This is the SAME as sim/rl/world2d
V_MAX = 0.15     # the top forward speed (0.15 m/s: the data speed, Micah 2026-12-03); MUST match world2d.V_MAX and navigator._V_MAX
W_MAX = 2.2
MOTOR_TAU = 0.12           # this MUST match world2d.Dynamics.motor_tau (the usual value) and MOTOR_TAU_ODO


def _boost_priority() -> None:
    """Asks for real-time scheduling, as a best effort, to cut delays in the loop
    below. It silently does nothing if that is not supported or not allowed. This REDUCES
    delays; it is not a promise of 50 steps a second (see the description at the top)."""
    try:
        import os
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(10))
    except Exception:
        pass


def _spin_acquire(sensor, drive, odo, sensor_name, spin_seconds=SPIN_SECONDS, loc=None,
                  course_spec=None, odom=(0.0, 0.0, 0.0)):
    """Stand still, sweep, and collect raw readings to match against the known standard
    map. (The real robot only ever runs the standard course, which is what SpinLocalizer's
    default `known_cones=None` already matches.) Returns the SpinLocalizer."""
    course_spec = course_spec or course.STANDARD_COURSE
    if loc is None:
        loc = SpinLocalizer(
            beam_half_deg=course.match_beam_half_deg(sensor_name),
            known_cones=course_spec.cones_xy,
            cone_radius=course_spec.cone_radius_m,
            room_size=(course_spec.length_m, course_spec.width_m),
        )
    drive.velocity(0.0, 0.0)
    ts = time.perf_counter()
    pt = ts - DT_NOM
    _LOG.info("STARTUP sweep started | duration=%.2fs", spin_seconds)
    while time.perf_counter() - ts < spin_seconds:
        n0 = time.perf_counter()
        dt = min(max(n0 - pt, DT_MIN), DT_MAX)
        pt = n0
        b, r = sensor.read_stream(dt)
        loc.feed(b, r, odom[2], odom[0], odom[1])  # where the counter says it is, since start-up began
        slack = DT_NOM - (time.perf_counter() - n0)
        if slack > 0:
            time.sleep(slack)
    _LOG.info(
        "STARTUP sweep finished | elapsed=%.3fs returns=%d",
        time.perf_counter() - ts, loc.n_returns,
    )
    return loc


def _scan_from_here(sensor, drive, odo, sensor_name, course_spec=None, loc=None,
                    odom=(0.0, 0.0, 0.0)):
    """Takes up to STARTUP_MAX_WINDOWS sweeps while standing still into `loc` (the start-up's
    one shared scan map), and returns the best solve of everything seen so far: where the
    robot was when start-up BEGAN (odometry (0, 0, 0))."""
    loc = _spin_acquire(sensor, drive, odo, sensor_name, course_spec=course_spec, loc=loc, odom=odom)
    best = loc.solve()
    _LOG.info("STARTUP first solve | result=%s", best)
    for _ in range(STARTUP_MAX_WINDOWS - 1):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        loc = _spin_acquire(sensor, drive, odo, sensor_name, loc=loc,
                            course_spec=course_spec, odom=odom)   # stay still and add another sweep
        s = loc.solve()
        _LOG.info("STARTUP additional solve | result=%s", s)
        if s is not None and (best is None or s[3] > best[3]):
            best = s
    _LOG.info("STARTUP scan sequence finished | best=%s", best)
    return best


def _turn_in_place(sensor, drive, odo, loc=None, odom=(0.0, 0.0, 0.0)):
    """Turns left by STARTUP_TURN_DEG, measured by the gyro, then stands still for a moment.
    Returns how far the robot's own position counter moved. It uses the same commands and the
    same position sums as sim/rl/eval._turn_in_place."""
    x = y = yaw = 0.0
    target = math.radians(STARTUP_TURN_DEG)
    turn_started = time.perf_counter()
    _LOG.info("STARTUP turn started | target=%.1fdeg", STARTUP_TURN_DEG)

    def tick(w_cmd, pt):
        nonlocal x, y, yaw
        n0 = time.perf_counter()
        dt = min(max(n0 - pt, DT_MIN), DT_MAX)
        b, r = sensor.read_stream(dt)
        if loc is not None:                           # the turn shows fresh directions: add them to the map
            cx, cy, cyaw = carry_pose(odom, (x, y, yaw))
            loc.feed(b, r, cyaw, cx, cy)
        drive.velocity(0.0, w_cmd)
        gyro_w, enc_v, _ = odo.update(dt, 0.0, w_cmd)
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
        if getattr(drive, "fault", None) is not None:
            break

    if getattr(drive, "fault", None) is None:
        for _ in range(int(round(STARTUP_SETTLE_S / DT_NOM))):
            pt = tick(0.0, pt)
    drive.velocity(0.0, 0.0)
    _LOG.info(
        "STARTUP turn finished | elapsed=%.3fs odometry=(%.3f, %.3f, %.1fdeg)",
        time.perf_counter() - turn_started, x, y, math.degrees(yaw),
    )
    return x, y, yaw


def _show_startup(view, loc, guess, odom) -> None:
    """RANGE 3D: the start-up map placed by the current best guess, and the robot where that
    guess puts it now. Each new solve moves and turns the whole map to the new guess."""
    if view is None or guess is None:
        return
    view.world_map(loc.room_points(guess[:3]))
    view.pose(*carry_pose(guess[:3], odom), guess[3])
    view.status(f"finding its position · confidence {guess[3]:.2f}")


def _resolve_startup_pose(sensor, drive, odo, sensor_name, course_spec=None, view=None):
    """Returns (x, y, yaw, confidence), or None if the robot could not find where it is.

    The start-up routine in plain words: measure the gyro's offset while still; take a sweep
    and one confirming sweep; if still unsure, turn 70 degrees and try a fresh view (up to 2
    turns). The most confident complete scan match wins."""
    # Measure the gyro's constant offset ONCE, while the robot is perfectly still from being
    # put down. Measuring it again after a start-up turn would build the motors' coasting to a
    # stop into the offset for the whole run. (The simulation's gyro offset is also fixed for the whole run.)
    _LOG.info("STARTUP pose resolution started")
    drive.velocity(0.0, 0.0)
    calibration_started = time.perf_counter()
    odo.calibrate()
    _LOG.info(
        "STARTUP gyro calibration finished | elapsed=%.3fs",
        time.perf_counter() - calibration_started,
    )
    # ONE scan map for the whole start-up. Every reading goes in at the position the robot's
    # counter gives for it (since start-up began), including while it turns, so a robot that
    # starts facing a wall keeps adding what it sees until the walls and cones settle where it is.
    course_spec = course_spec or course.STANDARD_COURSE
    loc = SpinLocalizer(beam_half_deg=course.match_beam_half_deg(sensor_name),
                        known_cones=course_spec.cones_xy, cone_radius=course_spec.cone_radius_m,
                        room_size=(course_spec.length_m, course_spec.width_m))
    odom = (0.0, 0.0, 0.0)
    best = _scan_from_here(sensor, drive, odo, sensor_name, course_spec, loc=loc, odom=odom)
    _show_startup(view, loc, best, odom)
    _LOG.info("STARTUP initial pose estimate | result=%s", best)
    for _ in range(STARTUP_MAX_TURNS):
        _LOG.info("STARTUP turn decision | current_best=%s", best)
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        d = _turn_in_place(sensor, drive, odo, loc=loc, odom=odom)
        if getattr(drive, "fault", None) is not None:
            _LOG.error("Startup turn stopped by motor feedback fault: %s", drive.fault)
            return None
        odom = carry_pose(odom, d)
        _LOG.info("STARTUP rescanning after turn | odometry=%s", odom)
        s = _scan_from_here(sensor, drive, odo, sensor_name, course_spec, loc=loc, odom=odom)
        if s is not None:
            best = s                                  # the solve of EVERYTHING seen so far
        _show_startup(view, loc, best, odom)
    if best is not None:
        best = (*carry_pose(best[:3], odom), best[3])  # from where start-up began to where it is now
    _LOG.info("STARTUP pose resolution finished | result=%s", best)
    # Still unsure after the last turn: drive on the best guess, exactly as the simulation does
    # (sim/rl/eval._resolve_startup_pose). It used to refuse here, so the robot and the sim
    # followed different rules; a guess that is wrong shows up as a failed run, for either sensor.
    return best


def run_policy(
    sensor_name: str,
    *,
    timeout_s: float | None = None,
    on_step=None,
    view=None,
    sensor_override=None,
    drive_override=None,
    odometry_override=None,
    motor_feedback: bool = True,
    course_spec=None,
) -> dict:
    from .sensors import make_sensor

    _boost_priority()
    course_spec = course_spec or course.STANDARD_COURSE
    sensor = (sensor_override if sensor_override is not None else (make_sensor(sensor_name)))
    drive = drive_override if drive_override is not None else Drive(simulate=(sensor_name == "fake"))
    odo = odometry_override if odometry_override is not None else Odometry(simulate=(sensor_name == "fake"))

    # Enable independent wheel feedback on physical runs only.
    if motor_feedback and drive_override is None and sensor_name != "fake":
        from .motor_feedback import MotorFeedbackDrive
        drive = MotorFeedbackDrive(drive, odo)

    if sensor_override is not None:
        sensor = sensor_override

    resolved = _resolve_startup_pose(sensor, drive, odo, sensor_name, course_spec, view=view)
    motor_fault = getattr(drive, "fault", None)
    if resolved is None or motor_fault is not None:
        try:
            drive.stop()
        finally:
            try:
                sensor.close()
            finally:
                odo.close()

        return {
            "outcome": "motor_fault" if motor_fault else "localization_failed",
            "motor_fault": motor_fault,
            "elapsed_s": 0.0,
            "hz": 0.0,
            "scan_latency_ms": 0.0,
            "turns": 0,
        }
    x, y, yaw, loc_conf = resolved

    nav = Navigator(sensor_name, room_size=(course_spec.length_m, course_spec.width_m),
                    goal_xy=course_spec.goal_xy)
    nav.new_episode()
    world_map = WorldMap(sensor_name, bounds=(0.0, course_spec.length_m, 0.0, course_spec.width_m))
    fitted_map = FittedCourseMap(
        (0.0, course_spec.length_m, 0.0, course_spec.width_m),
        [(cx, cy, course_spec.cone_radius_m) for cx, cy in course_spec.cones_xy],
    )
    if view is not None:
        # Show the robot's believed course map immediately; remembered dots fill in as it reads.
        view.fitted_map(fitted_map.walls(), fitted_map.cones())

    tracker = TrackingLocalizer(
        beam_half_deg=course.match_beam_half_deg(sensor_name),
        known_cones=course_spec.cones_xy, cone_radius=course_spec.cone_radius_m,
        room_size=(course_spec.length_m, course_spec.width_m),
    )
    _T = (0.0, 0.0, 0.0)                               # the correction that turns the robot's own counting frame into the room frame

    v_est = w_est = 0.0
    # Physical trials run until the operator stops them. An explicit --timeout remains
    # available for supervised tests, but an estimated map boundary or goal never ends a
    # real run: neither is a physical measurement.
    t0 = time.perf_counter()
    nxt = t0 + DT_NOM
    prev_t = t0 - DT_NOM
    steps = 0
    lat = []
    outcome = "timeout" if timeout_s is not None else "interrupted"
    try:
        raw_stop = RawStop(sensor_name)
        while timeout_s is None or time.perf_counter() - t0 < timeout_s:
            # How much real time passed since the last step (kept between 1 ms and 100 ms).
            now0 = time.perf_counter()
            dt = min(max(now0 - prev_t, DT_MIN), DT_MAX)
            prev_t = now0

            # 1. Read one (direction, distance) from the sensor.
            b_deg, r_cm = sensor.read_stream(dt)
            lat.append(sensor.last_scan_latency_ms)

            # This is the real last-resort stop: unlike a map or odometry estimate,
            # it comes straight from the sensor that is seeing the obstacle now.
            if raw_stop.update(r_cm):                     # the same rule as sim/rl/eval.py
                outcome = "sensor_too_close"
                _LOG.warning("Ending run: raw sensor range %.1f cm is at or below %.0f cm for %d readings in a row",
                             r_cm, raw_stop_cm(sensor_name), raw_stop.run)
                drive.stop()
                break

            # 2. Nudge the position correction toward what the walls and cones say, then add
            #    the reading to the persistent dot map and refit the course geometry.
            _T = track_step(tracker, _T, (b_deg, r_cm), (x, y, yaw), steps)
            px, py, pyaw = apply_T(x, y, yaw, _T)          # the position in the room, with drift corrected
            world_map.feed(b_deg, r_cm, px, py, pyaw)
            # No re-fit while driving: the planner uses the pre-made cones and walls exactly, so live
            # readings can never add or move an obstacle. They only correct the position estimate.
            _cap = speed_cap_from_conf(tracker.conf)       # a speed limit that depends on how sure we are of the position

            # 3. Ask the navigator what to do, and send it to the motors. The navigator's -1..+1
            #    speed becomes 0..V_MAX m/s (-1 = stopped), and its turn becomes ±W_MAX rad/s.
            a = nav.action(px, py, pyaw, cones=fitted_map.cones(), walls=fitted_map.walls(),
                           beam=(b_deg, r_cm), speed_cap=_cap)

            v_cmd = (a[0] * 0.5 + 0.5) * V_MAX
            w_cmd = a[1] * W_MAX
            drive.velocity(float(v_cmd), float(w_cmd))

            # 4. Add up the MEASURED turn rate (gyro) and wheel speed. These are exactly the same
            # steps as sim/rl/world2d.World.step: the heading first, then x and y with the new heading.
            gyro_w, enc_v, w_est = odo.update(dt, v_cmd, w_cmd)

            if getattr(drive, "fault", None) is not None:
                outcome = "motor_fault"
                _LOG.error("Ending run after motor feedback fault: %s", drive.fault)
                break

            v_est = enc_v
            yaw = (yaw + gyro_w * dt + math.pi) % (2 * math.pi) - math.pi
            x += enc_v * math.cos(yaw) * dt
            y += enc_v * math.sin(yaw) * dt

            # 5. Keep telemetry for the live view and log. The goal and estimated bounds do
            #    not stop a physical run; the operator or the raw 9 cm sensor stop does.
            cx, cy, cyaw = apply_T(x, y, yaw, _T)          # the corrected position
            if on_step:
                on_step((b_deg, r_cm), (v_cmd, w_cmd), (x, y, yaw))
            if view is not None:                           # the RANGE 3D view (src/robot/range_view.py)
                if steps == 0:
                    view.status("driving")
                view.pose(cx, cy, cyaw, tracker.conf)
                view.beam(b_deg, r_cm)
                view.drive(v_cmd, w_cmd)
                if steps % 10 == 0:
                    view.cones_seen(fitted_map.cones())
                    view.world_map(world_map.points())
                    view.fitted_map(fitted_map.walls(), fitted_map.cones())
                    view.plan(nav.plan_view())
            steps += 1

            # 6. Wait out the rest of this 1/50 s before the next step.
            nxt += DT_NOM
            now = time.perf_counter()
            # A delay in the system can leave `nxt` far in the past. Catching up on all of it
            # would send a burst of commands, with almost no time between them, to the motors.
            # Instead, limit the lag to a few steps and restart the timing from now.
            if nxt < now - 5 * DT_NOM:
                nxt = now
            slack = nxt - now
            if slack > 0:
                time.sleep(slack)
    except KeyboardInterrupt:
        outcome = "interrupted"
    finally:
        try:
            drive.stop()
        finally:
            try:
                sensor.close()
            finally:
                odo.close()

    elapsed = time.perf_counter() - t0
    return {
        "elapsed_s": round(elapsed, 2),
        "scan_latency_ms": round(sum(lat) / len(lat), 1) if lat else 0.0,
        "turns": 0,
        "hz": round(steps / elapsed, 1) if elapsed else 0.0,
        "outcome": outcome,
        "pose_est": (round(x, 3), round(y, 3), round(math.degrees(yaw), 1)),
        "goal_dist_m": round(course_spec.goal_dist(x, y), 3),
        "loc_conf": round(loc_conf, 3),
    }


if __name__ == "__main__":
    # A quick test of the whole pipeline on the Pi. It confirms that the loop holds about 50
    # steps a second. Use the fake sensor first (it needs no hardware).
    #   python -m src.robot.policy_runner fake
    import sys
    name = sys.argv[1] if len(sys.argv) > 1 else "fake"
    tele = run_policy(name, timeout_s=float(sys.argv[2]) if len(sys.argv) > 2 else 6.0)
    print(f"  loop {tele.get('hz', 0)} Hz   scan {tele.get('scan_latency_ms', 0)} ms   -> {tele['outcome']}")
    if "pose_est" in tele:
        print(f"  pose_est {tele['pose_est']}   goal_dist {tele.get('goal_dist_m')} m")
    if tele.get("hz", 50) and tele["hz"] < 45:
        print("  !! loop below 45 Hz -- check CPU load / SCHED_FIFO permission")
