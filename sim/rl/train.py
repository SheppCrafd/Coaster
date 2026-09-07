"""
train.py  --  train one obstacle-avoidance policy on one sensor, on the laptop CPU.

    python sim/rl/train.py --sensor lidar      --steps 4000000 --tb runs/tb
    python sim/rl/train.py --sensor ultrasonic --steps 4000000 --tb runs/tb   # SAME flags

Defaults are the current recipe (hidden 256 / 2-layer GRU, 32 envs, gamma 0.997,
1.5M-step spawn+cone curriculum). Writes sim/rl/checkpoints/policy_<sensor>.pt + .onnx.
Both sensors MUST use identical flags -- the experiment compares sensors, not recipes.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

# keep MKL/OpenMP from spinning up an all-core pool before torch pins its threads
# (this trainer is dispatch-bound; see PPOConfig.torch_threads). Set before torch.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")

sys.path.insert(0, os.path.dirname(__file__))

from ppo import PPOConfig, train          # noqa: E402
from export_onnx import export            # noqa: E402

CKPT = Path(__file__).parent / "checkpoints"


def main() -> None:
    ap = argparse.ArgumentParser()
    d = PPOConfig()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic"])
    ap.add_argument("--steps", type=int, default=4_000_000)
    ap.add_argument("--hidden", type=int, default=d.hidden)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--envs", type=int, default=d.num_envs)
    ap.add_argument("--gamma", type=float, default=d.gamma)
    ap.add_argument("--ent-coef", type=float, default=d.ent_coef)
    ap.add_argument("--aux-head-coef", type=float, default=d.aux_head_coef,
                    help="weight on the heading half of the self-localisation aux loss")
    ap.add_argument("--pretrain-loc", type=int, default=d.pretrain_loc,
                    help="first N steps train the aux (localisation) head ONLY -- no policy/value/entropy")
    ap.add_argument("--curriculum-steps", type=int, default=d.curriculum_steps,
                    help="steps to ramp spawn distance + cone size to full (0 = straight to full)")
    ap.add_argument("--tb", default=None, help="tensorboard log dir")
    ap.add_argument("--out", default=None)
    ap.add_argument("--resume", default=None,
                    help="load weights + step from this .pt and continue (e.g. after a kill); "
                         "typically policy_<sensor>_live.pt")
    ap.add_argument("--resume-weights-only", action="store_true",
                    help="with --resume: load the weights but reset step to 0 -- fresh curriculum "
                         "and lr/entropy schedules (use when starting a NEW phase from a pre-train)")
    ap.add_argument("--view", action="store_true",
                    help="open a live pygame window on env 0 while training (~10%% slower)")
    ap.add_argument("--threads", type=int, default=1,
                    help="pin torch CPU threads (default 1 -- this net is small enough that "
                         "1 thread trains ~35%% faster than all cores; pass 0 for torch's default)")
    ap.add_argument("--rollout-workers", type=int, default=0,
                    help="parallel actor-learner rollout: N single-threaded worker processes "
                         "(each rolls an env slice with a policy copy). 0 = serial. ~cores-1.")
    ap.add_argument("--lr", type=float, default=d.lr,
                    help="Adam lr (default 3e-4 for from-scratch; use ~8e-5 to gently finetune a BC init)")
    ap.add_argument("--epochs", type=int, default=d.epochs,
                    help="PPO update epochs per rollout (default 4; use 2 for a gentle BC finetune)")
    ap.add_argument("--freeze-backbone", action="store_true",
                    help="finetune only pi+vf+log_std; hold the BC perception/SLAM backbone fixed")
    args = ap.parse_args()

    CKPT.mkdir(exist_ok=True)
    sen = "sonar" if args.sensor == "ultrasonic" else "lidar"   # env uses "sonar"
    out_pt = args.out or str(CKPT / f"policy_{args.sensor}.pt")
    cfg = PPOConfig(total_steps=args.steps, hidden=args.hidden, num_envs=args.envs,
                    gamma=args.gamma, ent_coef=args.ent_coef, lr=args.lr, epochs=args.epochs,
                    aux_head_coef=args.aux_head_coef, pretrain_loc=args.pretrain_loc,
                    curriculum_steps=args.curriculum_steps,
                    view=args.view, torch_threads=args.threads,
                    rollout_workers=args.rollout_workers, freeze_backbone=args.freeze_backbone)

    if args.resume and not os.path.exists(args.resume):
        sys.exit(f"--resume {args.resume} not found")
    train(sen, cfg, out_pt, seed=args.seed, tb_dir=args.tb, resume=args.resume,
          resume_weights_only=args.resume_weights_only)
    try:
        export(out_pt, out_pt.replace(".pt", ".onnx"))
    except Exception as e:                       # noqa: BLE001
        # a completed multi-hour run must never be lost to an export hiccup --
        # the .pt is already on disk; re-run sim/rl/export_onnx.py by hand.
        print(f"WARNING: ONNX export failed ({type(e).__name__}: {e}); "
              f"checkpoint {out_pt} is saved -- export skipped.")


if __name__ == "__main__":
    main()
