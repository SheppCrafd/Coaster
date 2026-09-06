"""
eval.py  --  run a trained policy for N episodes in the 2-D sim, deterministic,
             and write results in the SAME schema as data/runs.csv so
             analysis/analyze.py works on them.

    python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt --episodes 200
    python sim/rl/eval.py --policy ...policy_lidar.pt --pinned --episodes 50     # perfect-sim baseline
    python sim/rl/eval.py --policy ...policy_lidar.pt --course heldout           # unseen course seeds

Default course is the HERO course (the 12x20 ft physical build) -- so the file is
a pre-registered prediction of the real 60 runs.  --course random / heldout
spread over the generator's seed space instead.

Output: sim/results/rl_eval.csv  (append; sensor column = lidar | ultrasonic)
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                       # noqa: E402
import torch                             # noqa: E402
from net import RecurrentActorCritic     # noqa: E402
from env import AvoidEnv                 # noqa: E402

FIELDS = ["run_id", "date", "session", "sensor", "lighting_lux", "battery_v_start",
          "robot_mass_g", "collision", "min_clearance_cm", "reaction_dist_cm",
          "time_s", "scan_latency_ms", "notes"]
OUT = Path(__file__).resolve().parents[2] / "sim" / "results" / "rl_eval.csv"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--episodes", type=int, default=200)
    ap.add_argument("--pinned", action="store_true")
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args()

    ck = torch.load(args.policy, map_location="cpu", weights_only=True)
    sensor = ck.get("sensor", "lidar")
    ac = RecurrentActorCritic(ck["hidden"])
    ac.load_state_dict(ck["state_dict"])
    ac.eval()

    outp = Path(args.out)
    outp.parent.mkdir(parents=True, exist_ok=True)
    new = not outp.exists()
    rows = []
    # one env, reseeded per episode via reset(seed=...) -- env.reset() already does
    # self.rng.seed(seed) when a seed is passed, so this is exactly equivalent to
    # constructing a fresh AvoidEnv per episode, just without reallocating the whole
    # env/world object 200-300 times.
    env = AvoidEnv("sonar" if sensor in ("sonar", "ultrasonic") else "lidar",
                   pinned=args.pinned, course_mode=args.course)
    for ep in range(args.episodes):
        o, _ = env.reset(seed=10_000 + ep)
        h = ac.initial_state(1)
        done = False
        min_clear = 1e9
        reaction = ""
        info = {}
        while not done:
            with torch.no_grad():
                mean, _, _, h = ac.act(torch.as_tensor(o, dtype=torch.float32).unsqueeze(0),
                                       h, deterministic=True)
            o, _r, term, trunc, info = env.step(mean.squeeze(0).numpy())
            done = term or trunc
            min_clear = min(min_clear, info["min_clearance_cm"])
            if reaction == "" and env.world.v > 0.02 and info["min_clearance_cm"] < 60:
                reaction = round(info["min_clearance_cm"], 1)
        outcome = info.get("outcome", "?")
        coll = 1 if outcome == "collision" else 0          # cone contact only
        rows.append({
            "run_id": f"RL{ep:04d}", "date": dt.date.today().isoformat(),
            "session": f"rl_{args.course}" + ("_pinned" if args.pinned else ""),
            "sensor": "ultrasonic" if sensor in ("sonar", "ultrasonic") else "lidar",
            "lighting_lux": 400, "battery_v_start": 7.6, "robot_mass_g": 1180,
            "collision": coll,
            "min_clearance_cm": 0.0 if coll else round(min_clear, 1),
            "reaction_dist_cm": reaction,
            "time_s": round(info.get("t_s", 0.0), 2),
            "scan_latency_ms": round(1000.0 / env.world.dyn.ctrl_hz, 1),
            "notes": f"rl {outcome}",
        })

    with outp.open("a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerows(rows)

    n = len(rows)
    cleared = sum(1 for r in rows if r["notes"] == "rl cleared")
    coll = sum(r["collision"] for r in rows)
    oob = sum(1 for r in rows if r["notes"] == "rl out_of_bounds")
    to = sum(1 for r in rows if r["notes"] == "rl timeout")
    print(f"{n} eps  sensor={rows[0]['sensor']}  course={args.course}  pinned={args.pinned}\n"
          f"  cleared {cleared/n:.1%}  collision {coll/n:.1%}  "
          f"out-of-bounds {oob/n:.1%}  timeout {to/n:.1%}  -> {outp}")


if __name__ == "__main__":
    main()
