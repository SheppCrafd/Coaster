"""
calibration.py  --  the robot's measured numbers, kept in ONE file: calibration.json.

`python -m src.robot.calibrate <step>` measures a number on the real robot and SAVES it here
(it used to only print it, for someone to paste into the code by hand, and the numbers got lost).
odometry.py, sensors.py and motors.py read their calibrated values from this file when they load,
and the simulation reads them through those same modules, so the robot and the simulation can
never disagree about them.

After calibrating on the Pi, copy the file to the laptop and commit it, so the next `git pull`
keeps it (see docs/build-guide.md):
    scp -i ~/.ssh/id_ed25519_robot sheppcrafd@<pi>:robot/src/robot/calibration.json src/robot/

`_measured` records the date each value was last measured on the robot. A value without a date is
still the starting guess, and run_trial.py warns about it.
"""
from __future__ import annotations

import datetime as _dt
import json
from pathlib import Path

PATH = Path(__file__).with_name("calibration.json")
# Values a trial needs measured on the real robot before its data can be trusted.
REQUIRED = ("ENC_CPR", "ENC_LEFT_SIGN", "ENC_RIGHT_SIGN", "GYRO_SIGN", "LIDAR_FORWARD_OFFSET_DEG",
            "SONAR_FORWARD_OFFSET_DEG", "SONAR_SPIN_VALUE", "SONAR_SPIN_SIGN", "DRIVE_SPEED",
            "LEFT_TRIM", "RIGHT_TRIM")


def load(path: Path = PATH) -> dict:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}


def get(name: str, default):
    """The saved value of `name`, or `default` if it has never been saved."""
    v = load().get(name, default)
    return type(default)(v) if isinstance(default, (int, float)) and not isinstance(default, bool) else v


def save(updates: dict, path: Path = PATH) -> Path:
    """Saves measured values (and today's date for each) into the file, keeping the others."""
    data = load(path)
    measured = data.get("_measured", {})
    today = _dt.date.today().isoformat()
    for k, v in updates.items():
        data[k] = v
        measured[k] = today
    data["_measured"] = dict(sorted(measured.items()))
    out = {k: data[k] for k in sorted(k for k in data if not k.startswith("_"))}
    out["_measured"] = data["_measured"]
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return path


def unmeasured(path: Path = PATH) -> list[str]:
    """The required values that have never been measured on the robot."""
    m = load(path).get("_measured", {})
    return [k for k in REQUIRED if k not in m]
