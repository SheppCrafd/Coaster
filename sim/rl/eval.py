"""
eval.py  --  run the classical perception -> localize -> plan pipeline for N
             episodes in the 2-D sim, deterministic, and write results in the
             SAME schema as data/runs.csv so analysis/analyze.py works on them.

`AvoidEnv` provides the physics, domain randomisation, and course
(`localize_on_reset=False`: this script does its own startup localisation, as
the robot does). Its observation and reward outputs are not used.

The known room rectangle AND the known 14-cone map (course.CONES_XY) are used
directly: for localization (the cone layout's asymmetry is what resolves the
180deg ambiguity a wall-only match can't -- see localize.py's docstring) and
to seed the planner's obstacle map (so the plan is collision-free against the
full known course from step 0, not just what's been driven past). The
perception.ConeMap this seeds into ALSO keeps accepting new detections during
the run, so anything not on the known map (a real-world stress-test object,
or a build-tolerance-shifted cone) still gets picked up and avoided.

    python sim/rl/eval.py --sensor lidar --course random --episodes 200
    python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

--course random: the hero layout, started anywhere by the placement rule (the
real protocol). --course hero: one fixed start pose. --course heldout: unseen
layouts, a stress test.
Output: sim/results/rl_eval.csv  (append; sensor column = lidar | ultrasonic)
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import math
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                                          # noqa: E402
from env import AvoidEnv                                    # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))
import course                                                 # noqa: E402
from navigator import Navigator                              # noqa: E402  (SHARED with policy_runner)
from perception import ConeMap                               # noqa: E402  (SHARED)
from localize import (SpinLocalizer, SPIN_SECONDS,           # noqa: E402  (SHARED)
                      TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)
from world2d import DT_NOM                                   # noqa: E402


def _known_cones_xy(w):
    """THIS episode's actual cone layout (hero/random/heldout), as (x, y)
    pairs -- what the localizer must match against, NOT the hardcoded hero
    course.CONES_XY constant (only correct for --course hero)."""
    return [(cn.x, cn.y) for cn in w.layout.cones]


def _spin_acquire(w, known_cones, spin_seconds=SPIN_SECONDS):
    """Stationary sweep -> SpinLocalizer. Odom held fixed across the spin,
    matching the real robot's calibrate-then-hold behaviour."""
    bh = w.sen.beam_half_deg if w.sen.beam_half_deg > 2.0 else 0.5
    loc = SpinLocalizer(beam_half_deg=bh, known_cones=known_cones)
    o0 = (w.ox, w.oy, w.oyaw)
    n = int(round(spin_seconds / DT_NOM))
    for _ in range(n):
        w.step(0.0, 0.0)
        b_deg, r_cm = w.beam_reading()
        loc.feed(b_deg, r_cm, o0[2], o0[0], o0[1])
    w.ox, w.oy, w.oyaw = o0
    return loc


def _resolve_startup_pose(w, known_cones):
    """-> (x, y, yaw, conf) or None (localization failed -- couldn't resolve
    even with a retry). The known cone map's asymmetry resolves the 180deg
    ambiguity a wall-only match can't; see localize.py's module docstring."""
    loc = _spin_acquire(w, known_cones)
    solved = loc.solve()
    if solved is None:
        loc = _spin_acquire(w, known_cones)   # one retry -- a fresh sample of the same static scan
        solved = loc.solve()
    return solved


FIELDS = ["run_id", "date", "session", "sensor", "lighting_lux", "battery_v_start",
          "robot_mass_g", "collision", "min_clearance_cm", "reaction_dist_cm",
          "time_s", "scan_latency_ms", "notes"]
OUT = Path(__file__).resolve().parents[2] / "sim" / "results" / "rl_eval.csv"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", choices=["lidar", "sonar", "ultrasonic"], required=True)
    ap.add_argument("--episodes", type=int, default=200)
    ap.add_argument("--pinned", action="store_true")
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--seed0", type=int, default=10_000)
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args()

    sensor = "sonar" if args.sensor in ("sonar", "ultrasonic") else "lidar"
    outp = Path(args.out)
    outp.parent.mkdir(parents=True, exist_ok=True)
    new = not outp.exists()
    rows = []

    env = AvoidEnv(sensor, pinned=args.pinned, course_mode=args.course,
                   localize_on_reset=False)   # this script does its own startup + disambiguation
    nav = Navigator(sensor)
    for ep in range(args.episodes):
        env.reset(seed=args.seed0 + ep)
        w = env.world
        nav.new_episode()

        known_cones = _known_cones_xy(w)
        resolved = _resolve_startup_pose(w, known_cones)
        if resolved is None:
            rows.append({
                "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
                "session": f"rl_{args.course}" + ("_pinned" if args.pinned else ""),
                "sensor": sensor, "lighting_lux": 400, "battery_v_start": 7.6,
                "robot_mass_g": 1180, "collision": 0, "min_clearance_cm": 0.0,
                "reaction_dist_cm": "", "time_s": 0.0, "scan_latency_ms": 0.0,
                "notes": "rl localization_failed",
            })
            continue
        x, y, yaw, _loc_conf = resolved
        w.ox, w.oy, w.oyaw = x, y, yaw     # seed the world's own odom with the resolved pose --
                                           # the per-step loop below reads w.ox/oy/oyaw back as
                                           # the dead-reckoned pose, exactly like the real robot's
                                           # odometry.Odometry does after policy_runner seeds it.
        cone_map = ConeMap(bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
        for cn in w.layout.cones:            # THIS episode's actual known layout (hero/random/heldout)
            cone_map.seed(cn.x, cn.y, cn.radius, known=True)

        _bh = w.sen.beam_half_deg if sensor == "sonar" else 0.5
        tracker = TrackingLocalizer(beam_half_deg=_bh, known_cones=known_cones)
        _T = (0.0, 0.0, 0.0)
        done = False
        min_clear = 1e9
        reaction = ""
        info = {}
        _step = 0
        while not done:
            b_deg, r_cm = w.beam_reading()
            _T = track_step(tracker, _T, (b_deg, r_cm), (x, y, yaw), _step)
            px, py, pyaw = apply_T(x, y, yaw, _T)
            cone_map.feed(b_deg, r_cm, px, py, pyaw)
            _cap = speed_cap_from_conf(tracker.conf)
            act = np.asarray(nav.action(px, py, pyaw, cones=cone_map.as_list(),
                                        beam=(b_deg, r_cm), speed_cap=_cap), np.float32)
            _o, _r, term, trunc, info = env.step(act)
            # keep the dead-reckoned (x, y, yaw) walking forward the SAME way
            # the real robot's odometry integrates its own commands (world2d
            # already advanced its own w.ox/oy/oyaw the identical way -- reuse it).
            x, y, yaw = w.ox, w.oy, w.oyaw
            done = term or trunc
            _step += 1
            min_clear = min(min_clear, info["min_clearance_cm"])
            if reaction == "" and w.v > 0.02 and info["min_clearance_cm"] < 60:
                reaction = round(info["min_clearance_cm"], 1)
        outcome = info.get("outcome", "?")
        coll = 1 if outcome == "collision" else 0
        rows.append({
            "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
            "session": f"rl_{args.course}" + ("_pinned" if args.pinned else ""),
            "sensor": sensor, "lighting_lux": 400, "battery_v_start": 7.6,
            "robot_mass_g": 1180, "collision": coll,
            "min_clearance_cm": 0.0 if coll else round(min_clear, 1),
            "reaction_dist_cm": reaction,
            "time_s": round(info.get("t_s", 0.0), 2),
            "scan_latency_ms": round(1000.0 / w.dyn.ctrl_hz, 1),
            "notes": f"rl {outcome}",
        })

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
    print(f"{n} eps  sensor={sensor}  course={args.course}  pinned={args.pinned}\n"
          f"  cleared {cleared/n:.1%}  collision {coll/n:.1%}  "
          f"out-of-bounds {oob/n:.1%}  timeout {to/n:.1%}  "
          f"localization_failed {locf/n:.1%}  -> {outp}")


if __name__ == "__main__":
    main()
