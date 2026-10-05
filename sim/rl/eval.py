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
import time
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                                          # noqa: E402
from env import AvoidEnv                                    # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))
import course                                                 # noqa: E402
from navigator import Navigator                              # noqa: E402  (SHARED with policy_runner)
from perception import ConeMap                               # noqa: E402  (SHARED)
from localize import (STARTUP_CONF_MIN, STARTUP_MAX_WINDOWS, STARTUP_MAX_TURNS, STARTUP_TURN_DEG,
                      STARTUP_TURN_RATE, STARTUP_TURN_MAX_S, STARTUP_SETTLE_S, carry_pose, SpinLocalizer, SPIN_SECONDS,           # noqa: E402  (SHARED)
                      TrackingLocalizer, track_step, apply_T, speed_cap_from_conf)
from world2d import DT_NOM                                   # noqa: E402


def _known_cones_xy(w):
    """THIS episode's actual cone layout (hero/random/heldout), as (x, y)
    pairs -- what the localizer must match against, NOT the hardcoded hero
    course.CONES_XY constant (only correct for --course hero)."""
    return [(cn.x, cn.y) for cn in w.layout.cones]


def _spin_acquire(w, known_cones, spin_seconds=SPIN_SECONDS, loc=None):
    """Stationary sweep -> SpinLocalizer. Odom held fixed across the spin,
    matching the real robot's calibrate-then-hold behaviour."""
    if loc is None:
        loc = SpinLocalizer(beam_half_deg=course.match_beam_half_deg(w.sen.kind),
                            known_cones=known_cones)
    o0 = (w.ox, w.oy, w.oyaw)
    n = int(round(spin_seconds / DT_NOM))
    for _ in range(n):
        w.step(0.0, 0.0)
        b_deg, r_cm = w.beam_reading()
        loc.feed(b_deg, r_cm, o0[2], o0[0], o0[1])
    w.ox, w.oy, w.oyaw = o0
    return loc


def _scan_from_here(w, known_cones):
    """Up to STARTUP_MAX_WINDOWS stationary sweeps from one heading -> best solve."""
    loc = _spin_acquire(w, known_cones)
    best = loc.solve()
    for _ in range(STARTUP_MAX_WINDOWS - 1):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        loc = _spin_acquire(w, known_cones, loc=loc)   # stay still, add another sweep
        s = loc.solve()
        if s is not None and (best is None or s[3] > best[3]):
            best = s
    return best


def _turn_in_place(w):
    """Turn left by STARTUP_TURN_DEG on the gyro, then settle. -> odom displacement."""
    w.ox, w.oy, w.oyaw = 0.0, 0.0, 0.0
    target = math.radians(STARTUP_TURN_DEG)
    for _ in range(int(round(STARTUP_TURN_MAX_S / DT_NOM))):
        if abs(w.oyaw) >= target:
            break
        w.step(0.0, STARTUP_TURN_RATE)
        w.beam_reading()                                # the stream keeps flowing, unused
    for _ in range(int(round(STARTUP_SETTLE_S / DT_NOM))):
        w.step(0.0, 0.0)
        w.beam_reading()
    d = (w.ox, w.oy, w.oyaw)
    w.ox, w.oy, w.oyaw = 0.0, 0.0, 0.0
    return d


def _resolve_startup_pose(w, known_cones):
    """-> (x, y, yaw, conf) or None (localization failed). The known cone map's
    asymmetry resolves the 180deg ambiguity a wall-only match can't; see
    localize.py's module docstring."""
    best = _scan_from_here(w, known_cones)
    for _ in range(STARTUP_MAX_TURNS):
        if best is not None and best[3] >= STARTUP_CONF_MIN:
            break
        d = _turn_in_place(w)
        if best is not None:
            best = (*carry_pose(best[:3], d), best[3])
        s = _scan_from_here(w, known_cones)
        if s is not None and (best is None or s[3] > best[3]):
            best = s
    return best


# The same columns as src/robot/run_trial.FIELDS, so analysis/analyze.py reads both.
SOFT_FREE_MB = 2000      # below this much free RAM, trim and slow down in proportion
MIN_FREE_MB = 800        # below this much free RAM, wait for other programs to give some back


def _be_polite() -> None:
    """Run at low priority so whatever else is open stays responsive."""
    try:
        import psutil
        psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS if os.name == "nt" else 10)
    except Exception:
        pass


def _trim_memory() -> None:
    """Hand back what this process isn't using right now."""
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
    """Print a live-log line only when the memory state changes."""
    global _pressure
    if state.split(":")[0] != _pressure.split(":")[0]:
        print(f"  memory {state.split(':')[0] or 'ok, full speed'}"
              + (f" ({state.split(':', 1)[1].strip()})" if ':' in state else ""), flush=True)
    _pressure = state


def _wait_for_memory() -> None:
    """Ease off as RAM gets short, and pause (never abort) when it is nearly gone.
    Between SOFT_FREE_MB and MIN_FREE_MB: trim this process and slow down in proportion.
    Below MIN_FREE_MB: wait for other programs to give some back. No-op without psutil."""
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
    ap.add_argument("--seed0", type=int, default=10_000)
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args()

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

    env = AvoidEnv(sensor, pinned=args.pinned, course_mode=args.course,
                   localize_on_reset=False)   # this script does its own startup + disambiguation
    nav = Navigator(sensor)
    _be_polite()
    for ep in range(args.episodes):
        _wait_for_memory()
        env.reset(seed=args.seed0 + ep)
        w = env.world
        nav.new_episode()

        known_cones = _known_cones_xy(w)
        resolved = _resolve_startup_pose(w, known_cones)
        if resolved is None:
            rows.append({
                "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
                "session": f"rl_{args.course}" + ("_pinned" if args.pinned else ""),
                "sensor": sensor, "controller": "policy", "lighting_lux": 400,
                "battery_v_start": 7.6, "robot_mass_g": 1180,
                "outcome": "localization_failed", "robot_outcome": "localization_failed",
                "collision": 0, "min_clearance_cm": "",          # never drove: no clearance
                "reaction_dist_cm": "", "time_s": 0.0, "scan_latency_ms": 0.0,
                "notes": "rl localization_failed",
            })
            print(f"[{ep + 1}/{args.episodes}] seed {args.seed0 + ep}  localization_failed", flush=True)
            continue
        x, y, yaw, _loc_conf = resolved
        w.ox, w.oy, w.oyaw = x, y, yaw     # seed the world's own odom with the resolved pose --
                                           # the per-step loop below reads w.ox/oy/oyaw back as
                                           # the dead-reckoned pose, exactly like the real robot's
                                           # odometry.Odometry does after policy_runner seeds it.
        env.start_clock()                  # the timeout counts from here, as on the robot
        cone_map = ConeMap(bounds=(0.0, w.layout.length_m, 0.0, w.layout.width_m))
        for cn in w.layout.cones:            # THIS episode's actual known layout (hero/random/heldout)
            cone_map.seed(cn.x, cn.y, cn.radius, known=True)

        tracker = TrackingLocalizer(beam_half_deg=course.match_beam_half_deg(sensor),
                                    known_cones=known_cones)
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
            if _step % 100 == 0:
                _wait_for_memory()
            min_clear = min(min_clear, info["min_clearance_cm"])
            if reaction == "" and w.v > 0.02 and info["min_clearance_cm"] < 60:
                reaction = round(info["min_clearance_cm"], 1)
        outcome = info.get("outcome", "?")
        coll = 1 if outcome == "collision" else 0
        rows.append({
            "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
            "session": f"rl_{args.course}" + ("_pinned" if args.pinned else ""),
            "sensor": sensor, "controller": "policy", "lighting_lux": 400,
            "battery_v_start": 7.6, "robot_mass_g": 1180,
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
