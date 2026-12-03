"""
run_trial.py  --  do ONE run and add ONE row to data/runs.csv (run this on the Pi).

    python -m src.robot.run_trial --sensor lidar --session 3 --run 07 --lighting-lux 410

The columns outcome, collision, min_clearance_cm and reaction_dist_cm are left EMPTY
here on purpose. You fill them in later from the overhead video, without knowing which
sensor was used (see docs/procedure.md). This script records only what the robot and the
operator can measure during the run, including what the robot itself reported
(robot_outcome).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
from pathlib import Path

from . import course
from .logging_config import add_logging_arguments, configure_logging

CSV_PATH = Path(__file__).resolve().parents[2] / "data" / "runs.csv"
FIELDS = ["run_id", "date", "session", "sensor", "controller", "lighting_lux",
          "battery_v_start", "robot_mass_g", "outcome", "robot_outcome", "collision",
          "min_clearance_cm", "reaction_dist_cm", "time_s", "scan_latency_ms", "notes"]
BATTERY_MIN_V = 7.2
BATTERY_MAX_V = 8.0


def battery_voltage_in_range(voltage: float) -> bool:
    return BATTERY_MIN_V <= voltage <= BATTERY_MAX_V


def header_problem(path: Path) -> str | None:
    """Returns None if the file is missing, empty, or starts with exactly the column names
    in FIELDS. Otherwise it returns the reason. Adding rows under a different header would
    put every value in the wrong column."""
    if not path.exists() or path.stat().st_size == 0:
        return None
    with path.open(newline="", encoding="utf-8-sig") as f:
        header = next(csv.reader(f), [])
    if header == FIELDS:
        return None
    return (f"{path} has a different header than this script writes.\n"
            f"  file:   {','.join(header)}\n  script: {','.join(FIELDS)}\n"
            "  Add the missing columns to the file (empty values are fine), then re-run.")


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic", "fake"])
    ap.add_argument("--session", required=True)
    ap.add_argument("--run", required=True)
    ap.add_argument("--lighting-lux", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=None,
                    help="optional physical-run time limit in seconds (default: run until Ctrl-C or sensor stop)")
    ap.add_argument("--controller", choices=["reflex", "policy"], default="policy")
    ap.add_argument("--view", action="store_true", help="serve the RANGE 3D view on port 8080 during the run")
    ap.add_argument("--no-motor-feedback", action="store_true",
                    help="disable encoder-based left/right motor correction")
    ap.add_argument("--mini-course", action="store_true",
                    help="use the 10 by 6 ft practice arena with seven cones")
    add_logging_arguments(ap)
    return ap


def main(args: argparse.Namespace | None = None) -> None:
    parser = build_parser()
    args = args or parser.parse_args()
    logger = configure_logging(level=args.log_level, log_file=args.log_file)
    if args.mini_course and args.controller != "policy":
        parser.error("--mini-course currently requires --controller policy")
    course_spec = course.get_course("mini" if args.mini_course else "hero")

    from . import calibration
    missing = calibration.unmeasured()
    if missing:
        print("  !! never measured on this robot (still the starting guesses): " + ", ".join(missing))
        print("     run `python -m src.robot.calibrate` first; its numbers are saved in src/robot/calibration.json")
        logger.warning("uncalibrated values | %s", ",".join(missing))

    problem = header_problem(CSV_PATH)
    if problem:
        logger.error("trial data header rejected | %s", problem.replace("\n", " "))
        print("  !! " + problem)
        return

    batt = input("motor-pack voltage now (must be 7.2-8.0): ").strip()
    try:
        if not battery_voltage_in_range(float(batt)):
            print("  !! outside protocol band — charge/swap the pack, then re-run")
            return
    except ValueError:
        print("  !! not a number"); return
    mass = input("robot mass now in grams (match target within 10 g): ").strip()

    from src.robot.sensors import make_sensor, BIG_CM

    # Before the run, take one reading. This catches a dead LiDAR or a stuck turning head.
    _s = make_sensor(args.sensor)
    live = 0
    try:
        f, l, r = _s.read()
        live = sum(1 for v in (f, l, r) if v < BIG_CM)
        print(f"  pre-check: front={f:.0f} left={l:.0f} right={r:.0f} cm  "
              f"({live}/3 sectors, {_s.last_scan_latency_ms:.0f} ms)")
    finally:
        _s.close()
    if live == 0 and args.sensor != "fake":
        logger.error("sensor pre-check returned no live sectors | sensor=%s", args.sensor)
        print("  !! sensor returned nothing -- check the wiring / spin, then re-run")
        return

    input(f"run {args.run}: press ENTER to start (say the run id out loud for the video)")
    if args.controller == "policy":
        from src.robot.policy_runner import run_policy
        # The robot never has a known start position. SpinLocalizer works it out from the
        # stored map of the room and the cones (see docs/how-it-works.md). Nothing to pass in.
        view = None
        if getattr(args, "view", False):
            from .range_view import RangeView
            view = RangeView(args.sensor, course_spec=course_spec)
            view.status("finding its position")
            view.serve(8080)
        try:
            tele = run_policy(
                args.sensor,
                timeout_s=args.timeout,
                view=view,
                motor_feedback=not args.no_motor_feedback,
                course_spec=course_spec,
            )
        finally:
            if view is not None:
                view.close()
        print(f"  controller ran at {tele.get('hz', '?')} Hz  ->  {tele.get('outcome', '?')}  "
              f"(odometry pose {tele.get('pose_est')}, goal dist {tele.get('goal_dist_m')} m)")
    else:
        from src.robot.motors import Drive
        from src.robot.avoidance import run
        sensor = make_sensor(args.sensor)
        drive = Drive(simulate=(args.sensor == "fake"))
        try:
            tele = run(sensor, drive,
                       timeout_s=args.timeout if args.timeout is not None else float("inf"))
        finally:
            sensor.close(); drive.close()

    print(f"  elapsed {tele['elapsed_s']}s  mean scan latency {tele['scan_latency_ms']}ms  "
          f"turns {tele['turns']}")
    notes = input("operator notes (wheel slip / oscillation / missed obstacle / ...): ").strip()

    row = {
        "run_id": args.run, "date": dt.date.today().isoformat(), "session": args.session,
        "sensor": args.sensor, "controller": args.controller,
        "lighting_lux": args.lighting_lux,
        "battery_v_start": batt, "robot_mass_g": mass,
        "outcome": "", "robot_outcome": tele.get("outcome", ""),
        "collision": "", "min_clearance_cm": "", "reaction_dist_cm": "",
        "time_s": tele["elapsed_s"], "scan_latency_ms": tele["scan_latency_ms"],
        "notes": notes,
    }
    new = not CSV_PATH.exists()
    with CSV_PATH.open("a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)
    print(f"  appended to {CSV_PATH}")
    logger.info("trial row appended | output=%s outcome=%s elapsed_s=%s",
                CSV_PATH, row["robot_outcome"], row["time_s"])


def logged_main() -> None:
    """Add trial-wide logging without changing the existing trial workflow."""
    args = build_parser().parse_args()

    logger = configure_logging(level=args.log_level, log_file=args.log_file)
    logger.info(
        "TRIAL START | session=%s run=%s sensor=%s controller=%s",
        args.session, args.run, args.sensor, args.controller,
    )
    logger.info(
        "Configuration | timeout=%s lighting=%d lux",
        "unlimited" if args.timeout is None else f"{args.timeout:.2f}s",
        args.lighting_lux,
    )

    try:
        main(args)
    except KeyboardInterrupt:
        logger.warning("TRIAL INTERRUPTED | KeyboardInterrupt")
        raise
    except Exception:
        logger.exception("TRIAL FAILED | Unhandled exception")
        raise
    finally:
        logger.info("TRIAL PROCESS EXIT")


if __name__ == "__main__":
    logged_main()
