"""
view_web.py  --  render a trained policy's rollouts as a self-contained web page.

Runs the policy through the real AvoidEnv for a few episodes, then bakes the
per-step trace into  sim/rl/viewer.html  -- a single file you can open straight
off disk (no server) or hand to someone.

    python sim/rl/view_web.py                                   # default: policy_lidar.pt, 4 hero episodes
    python sim/rl/view_web.py --policy sim/rl/checkpoints/policy_ultrasonic.pt
    python sim/rl/view_web.py --episodes 6 --course heldout --seed 700123
    python sim/rl/view_web.py --curriculum 0.3                  # preview an early curriculum stage

The live desktop view is  view2d.py  (pygame).
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                                      # noqa: E402

import rollout                                          # noqa: E402
from world2d import V_MAX, W_MAX, BEAM_MAX_M            # noqa: E402


def _jsonable(o):
    if isinstance(o, np.floating):
        return round(float(o), 5)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(f"{type(o).__name__} not serialisable")

HERE = Path(__file__).parent
TEMPLATE = HERE / "viewer_template.html"
DEFAULT_POLICY = HERE / "checkpoints" / "policy_lidar.pt"
DEFAULT_OUT = HERE / "viewer.html"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=str(DEFAULT_POLICY))
    ap.add_argument("--episodes", type=int, default=4)
    ap.add_argument("--seed", type=int, default=None,
                    help="base seed; episode k uses seed+k (default: 10000 hero / 700000 heldout)")
    ap.add_argument("--course", choices=["hero", "random", "heldout"], default="hero")
    ap.add_argument("--pinned", action="store_true", help="perfect sim -- all noise off")
    ap.add_argument("--curriculum", type=float, default=1.0,
                    help="0..1 course-difficulty stage to preview (1 = full course)")
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    args = ap.parse_args()

    if not TEMPLATE.exists():
        sys.exit(f"missing {TEMPLATE}")
    if not Path(args.policy).exists():
        sys.exit(f"no checkpoint at {args.policy} -- train one first, or pass --policy")

    ac, sensor = rollout.load_policy(args.policy)
    base = args.seed if args.seed is not None else (700_000 if args.course == "heldout" else 10_000)

    episodes = []
    tally: dict[str, int] = {}
    for k in range(args.episodes):
        seed = base + k
        sc, frames, outcome, ret = rollout.episode(
            ac, sensor, seed, course=args.course,
            pinned=args.pinned, curriculum=args.curriculum)
        tally[outcome] = tally.get(outcome, 0) + 1
        episodes.append({"seed": seed, "outcome": outcome,
                         "ret": round(ret, 2), "scene": sc, "frames": frames})
        print(f"  ep {k+1}: seed {seed}  {outcome:14s}  return {ret:7.2f}  {len(frames)} frames")

    trace = {
        "meta": {
            "sensor": "ultrasonic" if sensor == "sonar" else "lidar",
            "policy": os.path.basename(args.policy),
            "hidden": ac.hidden,
            "seed": base,
            "course": args.course,
            "pinned": args.pinned,
            "curriculum": args.curriculum,
            "v_max": V_MAX, "w_max": W_MAX, "beam_max_m": BEAM_MAX_M,
            "generated": dt.datetime.now().strftime("%Y-%m-%d %H:%M"),
        },
        "episodes": episodes,
    }

    scene_js = (HERE / "range_scene.js").read_text(encoding="utf-8")
    html = (TEMPLATE.read_text(encoding="utf-8")
            .replace("/*__RANGE_SCENE_JS__*/", scene_js)
            .replace("/*__TRACE__*/", json.dumps(trace, separators=(",", ":"), default=_jsonable)))
    outp = Path(args.out)
    outp.write_text(html, encoding="utf-8")

    summ = "  ".join(f"{v}×{k}" for k, v in sorted(tally.items()))
    kb = outp.stat().st_size / 1024
    print(f"\n{args.episodes} episodes ({summ})  ->  {outp}   [{kb:.0f} KB]")
    print(f"open it:  start {outp}" if os.name == "nt" else f"open it:  open {outp}")


if __name__ == "__main__":
    main()
