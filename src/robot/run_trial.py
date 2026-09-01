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
    args = ap.parse_args()

    batt = input("motor-pack voltage now (must be 7.2-8.0): ").strip()
    try:
        if not (7.2 <= float(batt) <= 8.0):
            print("  !! outside protocol band — charge/swap the pack, then re-run")
            return
    except ValueError:
        print("  !! not a number"); return
    mass = input("robot mass now in grams (match target within 10 g): ").strip()

    from src.robot.sensors import make_sensor, CLEAR_CM
    from src.robot.motors import Drive
    from src.robot.avoidance import run

    sensor = make_sensor(args.sensor)
    drive = Drive(simulate=(args.sensor == "fake"))

    # sanity: one scan before we commit -- catch a dead LiDAR / stuck rotor
    probe = sensor.scan()
    live = sum(1 for _, d in probe if d < CLEAR_CM)
    print(f"  pre-check: {live}/{len(probe)} angles returning, "
          f"scan latency {sensor.last_scan_latency_ms:.0f} ms")
    if live == 0 and args.sensor != "fake":
        print("  !! sensor returned nothing -- check the wiring / spin, then re-run")
        sensor.close(); drive.close(); return

    input(f"run {args.run}: press ENTER to start (say the run id out loud for the video)")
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
