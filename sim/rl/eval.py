"""
eval.py  --  runs the robot's whole program (see, find its position, plan) for N
             simulated runs. It is rule-based, so the same settings give the same
             results. It writes the results in the SAME columns as data/runs.csv, so
             analysis/analyze.py can read them.

`AvoidEnv` provides the physics, the random variations, and the course
(`localize_on_reset=False`: this script does its own start-up position finding, as
the robot does). The input values and rewards that AvoidEnv produces are not used.

The known rectangle of the room AND the known 14-cone map (course.CONES_XY) are used
directly. They are used to find the position (the lopsided layout of the cones is what
settles which end of the room is which, which the walls alone cannot do; see the description
at the top of localize.py). They also fill in the planner's map of obstacles, so the plan
avoids the whole known course from step 0, not just the parts the robot has passed. Live
sensor dots can make only five small scale/rotation/translation corrections to that known
geometry before the fitted wall lines and equal-radius cone circles reach A*.

    python sim/rl/eval.py --sensor lidar --course random --episodes 200
    python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

--course random: the standard layout, with the robot started anywhere by the rule for
placing it (the real procedure). --course hero: one fixed start position. --course heldout:
layouts the robot has not seen, as a stress test.
Output: sim/results/rl_eval.csv  (rows are added at the end; the sensor column says lidar or ultrasonic)

IN SHORT (two paragraphs)
-------------------------
This is the test bench. It runs the robot's real program, the same navigator.py,
perception.py and localize.py files the Pi runs, against the simulated world in world2d.py,
over and over, hundreds of runs without ever carrying the robot back to the start. Each run uses a different random seed, so the simulated robot gets a
different start spot, slightly different motors, sensor noise and so on (see env.py). The
loop is a mirror of policy_runner.run_policy: find the position at the start, then read,
correct, map, plan and drive, one step at a time.

The only difference from the real robot is where the numbers come from: here the sensor
reading and the wheel and gyro measurements come from the simulation instead of real
hardware. The simulation also knows the TRUE position, which the robot never sees; it is
used only for scoring (did it touch a cone, how close did it get, did it park in the goal).
Each run's result is written as one row in the same format as the real trials'
data/runs.csv, so analysis/analyze.py can compare sim and real side by side. "seed" below
means the number that sets up a run's random choices; the same seed always gives the
same run.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                                          # noqa: E402
from env import AvoidEnv                                    # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))
import course                                                 # noqa: E402
from logging_config import add_logging_arguments, configure_logging  # noqa: E402
from navigator import Navigator                              # noqa: E402  (SHARED with policy_runner)
from perception import FittedCourseMap, WorldMap             # noqa: E402  (SHARED too)
from localize import (STARTUP_CONF_MIN, STARTUP_MAX_WINDOWS, STARTUP_MAX_TURNS, STARTUP_TURN_DEG,
                      STARTUP_TURN_RATE, STARTUP_TURN_MAX_S, STARTUP_SETTLE_S, carry_pose, SpinLocalizer, SPIN_SECONDS,           # noqa: E402  (SHARED too)
                      TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)
from world2d import DT_NOM                                   # noqa: E402
from sensor_timing import RawStop                            # noqa: E402  (shared with policy_runner)


def _known_cones_xy(w):
    """The nominal map available to the robot, never a simulated true-state shortcut."""
    if w.course_mode == "hero":
        return list(course.STANDARD_COURSE.cones_xy)
    if w.course_mode == "mini":
        return list(course.MINI_COURSE.cones_xy)
    # random/heldout are synthetic stress layouts. They are kept separate from the Pi-parity
    # Hero/Mini modes until a matching physical layout-file workflow exists on the robot.
    return [(cn.x, cn.y) for cn in w.layout.cones]


def _known_cone_radius(w):
    """The one measured cone radius used by the robot's corresponding course mode."""
    if w.course_mode == "hero":
        return course.STANDARD_COURSE.cone_radius_m
    if w.course_mode == "mini":
        return course.MINI_COURSE.cone_radius_m
    return w.layout.cones[0].radius


def _planner_cones(w):
    """Nominal planner circles. Hero/Mini are byte-for-byte the Pi's shared map."""
    radius = _known_cone_radius(w)
    return [(x, y, radius) for x, y in _known_cones_xy(w)]


def _spin_acquire(w, known_cones, spin_seconds=SPIN_SECONDS, loc=None, odom=(0.0, 0.0, 0.0)):
    """A sweep while standing still, collected into a SpinLocalizer. The robot's own position
    counter is held fixed during the sweep, matching what the real robot does (it measures
    the gyro's offset, then holds still)."""
    if loc is None:
        loc = SpinLocalizer(
            beam_half_deg=course.match_beam_half_deg(w.sen.kind),
            known_cones=known_cones,
            cone_radius=_known_cone_radius(w),
            room_size=(w.layout.length_m, w.layout.width_m),
        )
    o0 = (w.ox, w.oy, w.oyaw)
    n = int(round(spin_seconds / DT_NOM))
    for _ in range(n):
        w.step(0.0, 0.0)
        b_deg, r_cm = w.beam_reading()
        loc.feed(b_deg, r_cm, odom[2], odom[0], odom[1])   # as policy_runner: the counter since start-up began
    w.ox, w.oy, w.oyaw = o0
    return loc


def _scan_from_here(w, known_cones, loc=None, odom=(0.0, 0.0, 0.0)):
    """Takes up to STARTUP_MAX_WINDOWS sweeps while standing still into the start-up's one shared
    scan map, and returns the best solve of everything seen so far (policy_runner._scan_from_here)."""
    loc = _spin_acquire(w, known_cones, loc=loc, odom=odom)
    best = loc.solve()
    for _ in range(STARTUP_MAX_WINDOWS - 1):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        loc = _spin_acquire(w, known_cones, loc=loc, odom=odom)   # stay still and add another sweep
        s = loc.solve()
        if s is not None and (best is None or s[3] > best[3]):
            best = s
    return best


def _turn_in_place(w, loc=None, odom=(0.0, 0.0, 0.0)):
    """Turns left by STARTUP_TURN_DEG, measured by the gyro, then stands still for a moment.
    Returns how far the robot's own position counter moved."""
    w.ox, w.oy, w.oyaw = 0.0, 0.0, 0.0
    target = math.radians(STARTUP_TURN_DEG)
    for _ in range(int(round(STARTUP_TURN_MAX_S / DT_NOM))):
        if abs(w.oyaw) >= target:
            break
        w.step(0.0, STARTUP_TURN_RATE)
        _feed_turn(w, loc, odom)
    for _ in range(int(round(STARTUP_SETTLE_S / DT_NOM))):
        w.step(0.0, 0.0)
        _feed_turn(w, loc, odom)
    d = (w.ox, w.oy, w.oyaw)
    w.ox, w.oy, w.oyaw = 0.0, 0.0, 0.0
    return d


def _feed_turn(w, loc, odom) -> None:
    """A reading during the start-up turn, added to the map as policy_runner._turn_in_place does."""
    b, r = w.beam_reading()
    if loc is not None:
        cx, cy, cyaw = carry_pose(odom, (w.ox, w.oy, w.oyaw))
        loc.feed(b, r, cyaw, cx, cy)


def _resolve_startup_pose(w, known_cones):
    """Returns (x, y, yaw, confidence), or None if the robot could not find its position. The
    lopsided layout of the known cone map settles which end of the room is which (a half-turn
    of 180 degrees), which a match against the walls alone cannot do. See the description at the
    top of localize.py."""
    loc = SpinLocalizer(beam_half_deg=course.match_beam_half_deg(w.sen.kind), known_cones=known_cones,
                        cone_radius=_known_cone_radius(w), room_size=(w.layout.length_m, w.layout.width_m))
    odom = (0.0, 0.0, 0.0)                              # ONE scan map for the whole start-up, as policy_runner
    best = _scan_from_here(w, known_cones, loc=loc, odom=odom)
    for _ in range(STARTUP_MAX_TURNS):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        d = _turn_in_place(w, loc=loc, odom=odom)
        odom = carry_pose(odom, d)
        s = _scan_from_here(w, known_cones, loc=loc, odom=odom)
        if s is not None:
            best = s
    if best is not None:
        best = (*carry_pose(best[:3], odom), best[3])
    return best


SOFT_FREE_MB = 2000      # below this much free memory, give memory back and slow down in proportion
MIN_FREE_MB = 800        # below this much free memory, wait for other programs to free some


def _be_polite() -> None:
    """Runs at low priority, so whatever else is open stays quick to respond."""
    try:
        import psutil
        psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS if os.name == "nt" else 10)
    except Exception:
        pass


def _trim_memory() -> None:
    """Gives back the memory this program is not using right now."""
    import gc
    gc.collect()
    if os.name == "nt":
        try:
            import ctypes
            k32 = ctypes.windll.kernel32
            k32.GetCurrentProcess.restype = ctypes.c_void_p
            k32.SetProcessWorkingSetSize(ctypes.c_void_p(k32.GetCurrentProcess()),
                                         ctypes.c_size_t(-1), ctypes.c_size_t(-1))
        except Exception:
            pass


_pressure = ""


def _announce(state: str) -> None:
    """Prints a line to the live log, but only when the memory state changes."""
    global _pressure
    if state.split(":")[0] != _pressure.split(":")[0]:
        print(f"  memory {state.split(':')[0] or 'ok, full speed'}"
              + (f" ({state.split(':', 1)[1].strip()})" if ':' in state else ""), flush=True)
    _pressure = state


def _wait_for_memory() -> None:
    """Eases off as memory gets short, and pauses (never stops for good) when it is nearly gone.
    Between SOFT_FREE_MB and MIN_FREE_MB: it gives back memory and slows down in proportion.
    Below MIN_FREE_MB: it waits for other programs to free some. It does nothing without psutil."""
    try:
        import psutil
    except ImportError:
        return
    free = psutil.virtual_memory().available / 2 ** 20
    if MIN_FREE_MB <= free < SOFT_FREE_MB:
        _trim_memory()
        _announce(f"slowed: {free:.0f} MB free")
        time.sleep(0.2 * (SOFT_FREE_MB - free) / (SOFT_FREE_MB - MIN_FREE_MB))
    elif free >= SOFT_FREE_MB:
        _announce("")
    while psutil.virtual_memory().available < MIN_FREE_MB * 2 ** 20:
        _announce(f"waiting: under {MIN_FREE_MB} MB free")
        time.sleep(2.0)


# The same columns as FIELDS in src/robot/run_trial.py, so analysis/analyze.py reads both.
FIELDS = ["run_id", "date", "session", "sensor", "controller", "lighting_lux",
          "battery_v_start", "robot_mass_g", "outcome", "robot_outcome", "collision",
          "min_clearance_cm", "reaction_dist_cm", "time_s", "scan_latency_ms", "notes"]
OUT = Path(__file__).resolve().parents[2] / "sim" / "results" / "rl_eval.csv"


def _positive_int(text: str) -> int:
    n = int(text)
    if n < 1:
        raise argparse.ArgumentTypeError("must be 1 or more")
    return n


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", choices=["lidar", "sonar", "ultrasonic"], required=True)
    ap.add_argument("--episodes", type=_positive_int, default=200)
    ap.add_argument("--pinned", action="store_true")
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--mini-course", action="store_true",
                    help="use the fixed 10 by 6 ft, seven-cone practice arena")
    ap.add_argument("--seed0", type=int, default=10_000)
    ap.add_argument("--out", default=str(OUT))
    ap.add_argument("--view", action="store_true", help="show the live simulation in RANGE 3D")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--motors", action="store_true", help="also send simulation commands to the physical motors")
    ap.add_argument("--wheels-up", action="store_true", help="confirm the robot is supported with its wheels clear of the floor")
    ap.add_argument("--max-v", type=float, default=0.06, help="physical motor speed limit in m/s")
    ap.add_argument("--max-w", type=float, default=0.35, help="physical turn-rate limit in rad/s")
    add_logging_arguments(ap)
    args = ap.parse_args()
    if args.mini_course and args.course != "hero":
        ap.error("--mini-course cannot be combined with --course random or --course heldout")
    course_mode = "mini" if args.mini_course else args.course
    logger = configure_logging(level=args.log_level, log_file=args.log_file)
    logger.info("simulation evaluation started | sensor=%s course=%s episodes=%d seed0=%d",
                args.sensor, course_mode, args.episodes, args.seed0)

    import atexit
    import time
    from world2d import V_MAX, W_MAX

    if args.motors:
        if not args.view:
            ap.error("--motors requires --view")
        if not args.wheels_up:
            ap.error("--motors requires --wheels-up for the first test")
        if args.episodes != 1:
            ap.error("--motors requires --episodes 1")
        if not (0 < args.max_v <= 0.10):
            ap.error("--max-v must be greater than 0 and at most 0.10")
        if not (0 < args.max_w <= 0.60):
            ap.error("--max-w must be greater than 0 and at most 0.60")
    elif args.wheels_up:
        ap.error("--wheels-up is only used with --motors")

    sensor = "sonar" if args.sensor in ("sonar", "ultrasonic") else "lidar"
    outp = Path(args.out)
    outp.parent.mkdir(parents=True, exist_ok=True)
    new = not outp.exists() or outp.stat().st_size == 0
    if not new:
        with outp.open(newline="", encoding="utf-8-sig") as f:
            header = next(csv.reader(f), [])
        if header != FIELDS:
            sys.exit(f"{outp} was written with different columns; appending would misalign "
                     "them. Pass a new --out file (or delete the old one).")
    rows = []

    # Reuse the same RANGE 3D viewer used by run_trial.py --view.
    view = None
    drive = None

    if args.view:
        import sys
        repo_root = Path(__file__).resolve().parents[2]
        if str(repo_root) not in sys.path:
            sys.path.insert(0, str(repo_root))
        from src.robot.range_view import RangeView
        view = RangeView(sensor)
        view.status("simulation · initializing")
        view.serve(args.port)
        atexit.register(view.close)

    if args.motors:
        from src.robot.motors import Drive
        drive = Drive()
        drive.stop()
        # Always stop the physical motors if the process exits unexpectedly.
        atexit.register(drive.stop)
        print(f"[HIL] Physical motors enabled: max-v={args.max_v:.3f} m/s, "
              f"max-w={args.max_w:.3f} rad/s", flush=True)

    env = AvoidEnv(sensor, pinned=args.pinned, course_mode=course_mode,
                   localize_on_reset=False)   # this script does its own start-up position finding, and settles which end is which
    _be_polite()
    for ep in range(args.episodes):
        _wait_for_memory()
        env.reset(seed=args.seed0 + ep)
        w = env.world
        nav = Navigator(sensor, room_size=(w.layout.length_m, w.layout.width_m),
                        goal_xy=(w.goal_x, w.goal_y))
        nav.new_episode()

        if view is not None:
            view.clear()
            view.arena(
                (w.layout.length_m, w.layout.width_m),
                # The orange scene is the simulator's physical ground truth.  The cyan
                # fitted-map overlay below deliberately starts from the separate robot map.
                list(zip((float(x) for x in w._ccx), (float(y) for y in w._ccy))),
                w.layout.cones[0].radius if w.layout.cones else 0.0508,
                (w.goal_x, w.goal_y, w.goal_r),
            )
            view.truth(w.x, w.y, w.yaw)
            view.status("simulation · finding its position")

        known_cones = _known_cones_xy(w)
        resolved = _resolve_startup_pose(w, known_cones)
        if resolved is None:
            if view is not None:
                view.status("simulation · localization failed")
            rows.append({
                "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
                "session": f"rl_{course_mode}" + ("_pinned" if args.pinned else ""),
                "sensor": sensor, "controller": "policy", "lighting_lux": 400,
                "battery_v_start": 7.6, "robot_mass_g": 975,
                "outcome": "localization_failed", "robot_outcome": "localization_failed",
                "collision": 0, "min_clearance_cm": "",          # it never drove, so there is no clearance
                "reaction_dist_cm": "", "time_s": 0.0, "scan_latency_ms": 0.0,
                "notes": "rl localization_failed",
            })
            print(f"[{ep + 1}/{args.episodes}] seed {args.seed0 + ep}  localization_failed", flush=True)
            logger.warning("episode finished | episode=%d seed=%d outcome=localization_failed",
                           ep + 1, args.seed0 + ep)
            continue
        x, y, yaw, _loc_conf = resolved
        w.ox, w.oy, w.oyaw = x, y, yaw     # set the world's own position counter to the position that was found.
                                           # The loop below reads w.ox, w.oy and w.oyaw back as the
                                           # estimated position, exactly like the real robot's
                                           # odometry.Odometry does after policy_runner sets it.
        env.start_clock()                  # the time limit counts from here, as on the robot
        control_dt = 1.0 / max(1.0, float(w.dyn.ctrl_hz))

        if view is not None:
            view.status("simulation · driving" +
                        (" · physical motors active" if drive is not None else ""))

        world_map = WorldMap(sensor, bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
        planner_cones = _planner_cones(w)
        fitted_map = FittedCourseMap(
            (0.0, w.layout.length_m, 0.0, w.layout.width_m),
            planner_cones,
        )
        if view is not None:
            view.fitted_map(fitted_map.walls(), fitted_map.cones())

        tracker = TrackingLocalizer(
            beam_half_deg=course.match_beam_half_deg(sensor), known_cones=known_cones,
            cone_radius=_known_cone_radius(w),
            room_size=(w.layout.length_m, w.layout.width_m),
        )
        _T = (0.0, 0.0, 0.0)
        done = False
        min_clear = 1e9
        reaction = ""
        info = {}
        _step = 0
        raw_stop = RawStop(sensor)
        # The main loop: the same steps, in the same order, as policy_runner.run_policy.
        #   read -> correct the position -> redraw/fix the geometry map -> plan -> drive.
        while not done:
            tick_start = time.monotonic()
            b_deg, r_cm = w.beam_reading()
            if raw_stop.update(r_cm):               # the robot's last-resort stop (policy_runner), here too
                info = dict(info, outcome="sensor_too_close", t_s=w.t - env._t_drive0)
                break
            _T = track_step(tracker, _T, (b_deg, r_cm), (x, y, yaw), _step)
            px, py, pyaw = apply_T(x, y, yaw, _T)
            world_map.feed(b_deg, r_cm, px, py, pyaw)
            # No re-fit while driving: the planner uses the pre-made cones and walls exactly, so live
            # readings can never add or move an obstacle. They only correct the position estimate.
            _cap = speed_cap_from_conf(tracker.conf)
            act = np.asarray(nav.action(px, py, pyaw,
                                        cones=fitted_map.cones(), walls=fitted_map.walls(),
                                        beam=(b_deg, r_cm), speed_cap=_cap), np.float32)

            # Convert the simulator's normalized action into physical SI commands.
            cmd_v = (float(act[0]) * 0.5 + 0.5) * V_MAX
            cmd_w = float(act[1]) * W_MAX
            sim_act = act

            if drive is not None:
                # Conservative first test: limit the real motors, then advance
                # the existing physics with those same limited commands.
                cmd_v = min(max(cmd_v, 0.0), args.max_v)
                cmd_w = min(max(cmd_w, -args.max_w), args.max_w)

                sim_act = np.asarray([
                    2.0 * (cmd_v / V_MAX) - 1.0,
                    cmd_w / W_MAX,
                ], dtype=np.float32)

                drive.velocity(cmd_v, cmd_w)

            _o, _r, term, trunc, info = env.step(sim_act)
            if w.wheel_ctrl is not None and w.wheel_ctrl.fault is not None:   # policy_runner: "motor_fault"
                info = dict(info, outcome="motor_fault", t_s=w.t - env._t_drive0)
                break
            # Keep the estimated (x, y, yaw) moving forward the SAME way the real robot's
            # position tracking adds up its own movements. (world2d already moved its own
            # w.ox, w.oy and w.oyaw in exactly the same way, so reuse them.)
            x, y, yaw = w.ox, w.oy, w.oyaw
            done = term or trunc
            _step += 1

            if view is not None:
                view.pose(px, py, pyaw, tracker.conf)
                view.beam(b_deg, r_cm, at=(px, py, pyaw))
                view.truth(w.x, w.y, w.yaw)
                view.drive(cmd_v, cmd_w)
                if _step % 10 == 0:
                    view.cones_seen(fitted_map.cones())
                    view.world_map(world_map.points())
                    view.fitted_map(fitted_map.walls(), fitted_map.cones())
                    view.plan(nav.plan_view())

            # The simulator normally runs as fast as the CPU allows.
            # A live viewer / physical motor run must use real control timing.
            if not done and (view is not None or drive is not None):
                remaining = control_dt - (time.monotonic() - tick_start)
                if remaining > 0:
                    time.sleep(remaining)

            if _step % 100 == 0:
                _wait_for_memory()
            # Scoring only, from the simulation's TRUE position: the closest the robot ever got
            # to a cone, and how close it was the first time something came within 60 cm.
            min_clear = min(min_clear, info["min_clearance_cm"])
            if reaction == "" and w.v > 0.02 and info["min_clearance_cm"] < 60:
                reaction = round(info["min_clearance_cm"], 1)
        if drive is not None:
            drive.stop()

        outcome = info.get("outcome", "?")
        if view is not None:
            view.status(f"simulation · {outcome}" +
                        (" · physical motors stopped" if drive is not None else ""))

        coll = 1 if outcome == "collision" else 0
        rows.append({
            "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
            "session": f"rl_{course_mode}" + ("_pinned" if args.pinned else ""),
            "sensor": sensor, "controller": "policy", "lighting_lux": 400,
            "battery_v_start": 7.6, "robot_mass_g": 975,
            "outcome": outcome, "robot_outcome": outcome, "collision": coll,
            "min_clearance_cm": 0.0 if coll else round(min_clear, 1),
            "reaction_dist_cm": reaction,
            "time_s": round(info.get("t_s", 0.0), 2),
            "scan_latency_ms": round(1000.0 / w.dyn.ctrl_hz, 1),
            "notes": f"rl {outcome}",
        })
        ok = sum(1 for r in rows if r["outcome"] == "cleared")
        print(f"[{ep + 1}/{args.episodes}] seed {args.seed0 + ep}  {outcome:<10} "
              f"{info.get('t_s', 0.0):5.1f} s  clear {rows[-1]['min_clearance_cm']} cm  "
              f"running {ok}/{len(rows)}", flush=True)
        logger.info("episode finished | episode=%d seed=%d outcome=%s elapsed_s=%.2f",
                    ep + 1, args.seed0 + ep, outcome, info.get("t_s", 0.0))

    with outp.open("a", newline="", encoding="utf-8") as f:
        wtr = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            wtr.writeheader()
        wtr.writerows(rows)

    n = len(rows)
    cleared = sum(1 for r in rows if r["notes"] == "rl cleared")
    coll = sum(r["collision"] for r in rows)
    oob = sum(1 for r in rows if r["notes"] == "rl out_of_bounds")
    to = sum(1 for r in rows if r["notes"] == "rl timeout")
    locf = sum(1 for r in rows if r["notes"] == "rl localization_failed")
    print(f"{n} eps  sensor={sensor}  course={course_mode}  pinned={args.pinned}\n"
          f"  cleared {cleared/n:.1%}  collision {coll/n:.1%}  "
          f"out-of-bounds {oob/n:.1%}  timeout {to/n:.1%}  "
          f"localization_failed {locf/n:.1%}  -> {outp}")
    logger.info("simulation evaluation saved | output=%s episodes=%d cleared=%d collisions=%d",
                outp, n, cleared, coll)


if __name__ == "__main__":
    main()
