"""
run_trial.py  --  run ONE trial and append ONE row to data/runs.csv (on the Pi).

    python -m src.robot.run_trial --sensor lidar --session 3 --run 07 --lighting-lux 410

collision / min_clearance_cm / reaction_dist_cm are left BLANK here on purpose --
they are scored later from the overhead video, blind to the sensor label
(docs/procedure.md). This script only records what the robot and operator can
measure at run time.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
from pathlib import Path

CSV_PATH = Path(__file__).resolve().parents[2] / "data" / "runs.csv"
FIELDS = ["run_id", "date", "session", "sensor", "lighting_lux", "battery_v_start",
          "robot_mass_g", "collision", "min_clearance_cm", "reaction_dist_cm",
          "time_s", "scan_latency_ms", "notes"]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic", "fake"])
    ap.add_argument("--session", required=True)
    ap.add_argument("--run", required=True)
    ap.add_argument("--lighting-lux", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--controller", choices=["reflex", "policy"], default="reflex")
    ap.add_argument("--policy", default=None, help="path to policy_<sensor>.onnx (for --controller policy)")
    ap.add_argument("--spawn", default=None,
                    help="OPTIONAL, policy controller only: X,Y,HEADING_DEG to seed policy_runner's "
                         "odometry with instead of its blind (0,0,0) power-on default. The trained "
                         "policy expects a BLIND plop (no known start pose) -- normally omit this.")
    args = ap.parse_args()

    spawn = None
    if args.spawn:
        try:
            sx, sy, sh = (float(v) for v in args.spawn.split(","))
            spawn = (sx, sy, sh)
        except ValueError:
            print("  !! --spawn must be X,Y,HEADING_DEG  e.g. --spawn 1.35,3.28,0"); return

    batt = input("motor-pack voltage now (must be 7.2-8.0): ").strip()
    try:
        if not (7.2 <= float(batt) <= 8.0):
            print("  !! outside protocol band — charge/swap the pack, then re-run")
            return
    except ValueError:
        print("  !! not a number"); return
    mass = input("robot mass now in grams (match target within 10 g): ").strip()

    from src.robot.sensors import make_sensor, BIG_CM

    # pre-check: one read to catch a dead LiDAR / stuck rotor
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
        print("  !! sensor returned nothing -- check the wiring / spin, then re-run")
        return

    input(f"run {args.run}: press ENTER to start (say the run id out loud for the video)")
    if args.controller == "policy":
        if not args.policy:
            print("  !! --controller policy needs --policy <path to .onnx>"); return
        from src.robot.policy_runner import run_policy
        # spawn stays None -> run_policy's own blind (0,0,0) default applies; only
        # override it if --spawn was actually given (was: always passed spawn=None,
        # which crashed run_policy's `sx, sy, sh_deg = spawn` unpack).
        kw = {"spawn": spawn} if spawn is not None else {}
        tele = run_policy(args.policy, args.sensor, timeout_s=args.timeout, **kw)
        print(f"  policy ran at {tele.get('hz', '?')} Hz  ->  {tele.get('outcome', '?')}  "
              f"(odometry pose {tele.get('pose_est')}, goal dist {tele.get('goal_dist_m')} m)")
    else:
        from src.robot.motors import Drive
        from src.robot.avoidance import run
        sensor = make_sensor(args.sensor)
        drive = Drive(simulate=(args.sensor == "fake"))
        try:
            tele = run(sensor, drive, timeout_s=args.timeout)
        finally:
            sensor.close(); drive.close()

    print(f"  elapsed {tele['elapsed_s']}s  mean scan latency {tele['scan_latency_ms']}ms  "
          f"turns {tele['turns']}")
    notes = input("operator notes (wheel slip / oscillation / missed obstacle / ...): ").strip()

    row = {
        "run_id": args.run, "date": dt.date.today().isoformat(), "session": args.session,
        "sensor": args.sensor, "lighting_lux": args.lighting_lux,
        "battery_v_start": batt, "robot_mass_g": mass,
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


if __name__ == "__main__":
    main()
