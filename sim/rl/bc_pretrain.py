"""
bc_pretrain.py  --  behaviour-cloning warm-start for the recurrent actor.

Roll the PRIVILEGED A* expert (expert.ExpertPlanner) through the VecEnv at full
difficulty, clone its (v, w) actions into the policy with a recurrent MSE loss,
save a checkpoint train.py can pick up:

    python sim/rl/bc_pretrain.py --sensor lidar --rounds 220 --out sim/rl/checkpoints/policy_lidar_bc.pt
    python sim/rl/train.py --sensor lidar --resume sim/rl/checkpoints/policy_lidar_bc.pt \
        --resume-weights-only --steps 2000000 --curriculum-steps 300000 --ent-coef 0.02

TRAINING ONLY. The expert reads privileged state; the policy clones from its own
(non-privileged) observation -> the exported policy stays clean. RTSG unaffected.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))

from ppo import VecEnv                                   # noqa: E402
from net import RecurrentActorCritic                     # noqa: E402
from env import ACT_DIM                                  # noqa: E402
from expert import ExpertPlanner                         # noqa: E402

T = 128                     # rollout chunk (truncated BPTT length)


def greedy_clear(ac, sensor, n=48, seed0=7000):
    from env import AvoidEnv
    e = AvoidEnv("sonar" if sensor in ("sonar", "ultrasonic") else "lidar",
                 course_mode="hero")
    cl = 0
    for k in range(n):
        o, _ = e.reset(seed=seed0 + k)
        h = ac.initial_state(1)
        done = False
        info = {}
        while not done:
            with torch.no_grad():
                m, _, _, h = ac.act(torch.as_tensor(o, dtype=torch.float32).unsqueeze(0),
                                    h, deterministic=True)
            o, _r, term, trunc, info = e.step(m.squeeze(0).numpy())
            done = term or trunc
        cl += (info.get("outcome") == "cleared")
    return cl / n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic", "sonar"])
    ap.add_argument("--rounds", type=int, default=200)
    ap.add_argument("--envs", type=int, default=48)
    ap.add_argument("--epochs", type=int, default=2)
    ap.add_argument("--lr", type=float, default=6e-4)
    ap.add_argument("--noise", type=float, default=0.12, help="Gaussian on expert action for coverage")
    ap.add_argument("--out", default=None)
    ap.add_argument("--hidden", type=int, default=384)
    args = ap.parse_args()
    sensor = "sonar" if args.sensor in ("sonar", "ultrasonic") else "lidar"
    out = args.out or os.path.join(os.path.dirname(__file__), "checkpoints", f"policy_{sensor}_bc.pt")
    os.makedirs(os.path.dirname(out), exist_ok=True)

    torch.set_num_threads(1)
    vec = VecEnv(sensor, pinned=False, num_envs=args.envs, base_seed=1234)
    vec.set_progress(1.0)                                 # BC directly on the FULL task
    planners = [ExpertPlanner() for _ in range(args.envs)]
    for p in planners:
        p.new_episode()
    ac = RecurrentActorCritic(args.hidden)
    opt = torch.optim.Adam(ac.parameters(), lr=args.lr)

    obs = torch.as_tensor(vec.reset(), dtype=torch.float32)
    N = args.envs
    print(f"[bc {sensor}] {args.rounds} rounds x {T} steps x {N} envs  -> {out}", flush=True)
    t0 = time.time()
    for rnd in range(1, args.rounds + 1):
        b_obs = torch.zeros(T, N, obs.shape[-1])
        b_exp = torch.zeros(T, N, ACT_DIM)
        b_done = torch.zeros(T, N)
        for t in range(T):
            acts = np.zeros((N, ACT_DIM), np.float32)
            for i, e in enumerate(vec.envs):
                acts[i] = planners[i].action(e.world)
            b_obs[t] = obs
            b_exp[t] = torch.as_tensor(acts)
            noisy = np.clip(acts + args.noise * np.random.randn(N, ACT_DIM).astype(np.float32), -1, 1)
            nobs, _rew, done, _info = vec.step(noisy)
            b_done[t] = torch.as_tensor(done)
            for i in range(N):
                if done[i]:
                    planners[i].new_episode()
            obs = torch.as_tensor(nobs, dtype=torch.float32)

        # recurrent BC: MSE(policy mean, expert action) over the chunk
        last = 0.0
        for _ in range(args.epochs):
            h0 = ac.initial_state(N)
            mean, _val, _loc, _cl, _hn = ac.forward(b_obs, h0, dones=b_done)
            loss = torch.nn.functional.mse_loss(mean, b_exp)
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(ac.parameters(), 0.5)
            opt.step()
            last = float(loss)

        if rnd % 20 == 0 or rnd == args.rounds:
            cr = greedy_clear(ac, sensor)
            sps = rnd * T * N / (time.time() - t0)
            print(f"[bc {sensor}] round {rnd:4d}/{args.rounds}  mse {last:.4f}  "
                  f"greedy-clear {cr:.0%}  ({sps:.0f} env-steps/s)", flush=True)
            torch.save({"state_dict": ac.state_dict(), "hidden": args.hidden, "sensor": sensor}, out)

    torch.save({"state_dict": ac.state_dict(), "hidden": args.hidden, "sensor": sensor}, out)
    print(f"[bc {sensor}] saved {out}", flush=True)


if __name__ == "__main__":
    main()
