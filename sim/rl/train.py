"""
train.py  --  train one obstacle-avoidance policy on one sensor, on the laptop CPU.

    python sim/rl/train.py --sensor lidar     --steps 1000000
    python sim/rl/train.py --sensor ultrasonic --steps 1000000 --hidden 128 --tb runs/tb

Writes  sim/rl/checkpoints/policy_<sensor>.pt  and  .onnx  (for the Pi).
~30 min - 2 h per run on an i7-1355U. No GPU.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(__file__))

from ppo import PPOConfig, train          # noqa: E402
from export_onnx import export            # noqa: E402

CKPT = Path(__file__).parent / "checkpoints"


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic"])
    ap.add_argument("--steps", type=int, default=1_000_000)
    ap.add_argument("--hidden", type=int, default=128)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--envs", type=int, default=8)
    ap.add_argument("--tb", default=None, help="tensorboard log dir")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    CKPT.mkdir(exist_ok=True)
    sen = "sonar" if args.sensor == "ultrasonic" else "lidar"   # env uses "sonar"
    out_pt = args.out or str(CKPT / f"policy_{args.sensor}.pt")
    cfg = PPOConfig(total_steps=args.steps, hidden=args.hidden, num_envs=args.envs)

    train(sen, cfg, out_pt, seed=args.seed, tb_dir=args.tb)
    export(out_pt, out_pt.replace(".pt", ".onnx"))


if __name__ == "__main__":
    main()
