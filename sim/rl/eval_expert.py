"""
eval_expert.py  --  measure the privileged A* + pure-pursuit expert's ceiling.

The expert (expert.ExpertPlanner) is the behaviour-cloning teacher. Two things
matter before spending a night on BC:

  * TRUE-pose clear rate  -- the ceiling. If A* + pure-pursuit itself can't clear
    ~90% on hero + heldout, tune expert.py before cloning it.
  * EST-pose clear rate   -- what BC actually clones (the expert tracking the
    localiser-seeded drifting pose the policy observes). The gap to TRUE-pose is
    the localiser-flip tax; BC + the PPO finetune have to make some of it back.

    python sim/rl/eval_expert.py --sensor lidar --episodes 300
    python sim/rl/eval_expert.py --sensor lidar --episodes 300 --course heldout

TRAINING-ONLY diagnostic. Never touches the deploy path.
"""
from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))

from env import AvoidEnv                                  # noqa: E402
from expert import ExpertPlanner                          # noqa: E402


def run(sensor: str, course: str, episodes: int, mode: str, seed0: int) -> dict:
    """mode: 'true' = privileged true pose every step (ceiling);
             'est'  = the localiser-seeded drifting odom pose (what BC clones)."""
    import math as _m
    sen = "sonar" if sensor in ("sonar", "ultrasonic") else "lidar"
    e = AvoidEnv(sen, course_mode=course)
    planner = ExpertPlanner(replan_every=1)
    tally = {"cleared": 0, "collision": 0, "out_of_bounds": 0, "timeout": 0}
    good = {"n": 0, "cleared": 0}          # among episodes whose startup seed heading err < 12 deg
    for k in range(episodes):
        e.reset(seed=seed0 + k)
        planner.new_episode()
        w = e.world
        seed_herr = abs((w.oyaw - w.yaw + _m.pi) % (2 * _m.pi) - _m.pi)
        info = {}
        done = False
        while not done:
            w = e.world
            pose = None if mode == "true" else (w.ox, w.oy, w.oyaw)
            v, om = planner.action(w, pose=pose)
            _o, _r, term, trunc, info = e.step((v, om))
            done = term or trunc
        oc = info.get("outcome", "timeout")
        tally[oc] += 1
        if seed_herr < _m.radians(12):
            good["n"] += 1
            good["cleared"] += (oc == "cleared")
    tally["_good"] = good
    return tally


def _fmt(tag: str, t: dict, n: int) -> str:
    g = t.get("_good", {"n": 0, "cleared": 0})
    gtxt = (f"   | good-seed(<12deg) {g['n']}/{n}: cleared {g['cleared']/max(1,g['n']):.0%}"
            if g["n"] else "")
    return (f"{tag:16s} cleared {t['cleared']/n:6.1%}   collision {t['collision']/n:6.1%}   "
            f"out-of-bounds {t['out_of_bounds']/n:6.1%}   timeout {t['timeout']/n:6.1%}   ({n} ep){gtxt}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic", "sonar"])
    ap.add_argument("--course", default="hero", choices=["hero", "heldout", "random"])
    ap.add_argument("--episodes", type=int, default=300)
    ap.add_argument("--seed0", type=int, default=9000)
    args = ap.parse_args()

    print(f"[expert eval] sensor={args.sensor}  course={args.course}  n={args.episodes}", flush=True)
    t_true = run(args.sensor, args.course, args.episodes, mode="true", seed0=args.seed0)
    print(_fmt("TRUE pose", t_true, args.episodes), flush=True)
    t_est = run(args.sensor, args.course, args.episodes, mode="est", seed0=args.seed0)
    print(_fmt("EST pose (BC)", t_est, args.episodes), flush=True)


if __name__ == "__main__":
    main()
