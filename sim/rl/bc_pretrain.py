"""
bc_pretrain.py  --  behaviour-cloning warm-start for the recurrent actor.

Roll the PRIVILEGED A* + pure-pursuit expert (expert.ExpertPlanner) through the
VecEnv at full difficulty and clone its (v, w) actions into the policy with a
recurrent loss, then save a checkpoint train.py picks up:

    python sim/rl/bc_pretrain.py --sensor lidar --rounds 700 --out sim/rl/checkpoints/policy_lidar_bc.pt
    python sim/rl/train.py --sensor lidar --resume sim/rl/checkpoints/policy_lidar_bc.pt \
        --resume-weights-only --steps 3000000 --curriculum-steps 300000 --ent-coef 0.012

TRAINING ONLY. The expert reads privileged state; the policy clones from its own
(non-privileged) observation -> the exported policy stays clean. RTSG unaffected.

WHY true-pose cloning + the aux loss:  the wall is online SLAM -- open-loop odom
drifts over the ~18 s traverse and a pose-follower on the drifting estimate
collides every time (measured: 0% cleared even from a perfect startup fix). The
9 from-scratch PPO runs + Session-2 BC never made the loc stack accurate enough.
Here the expert acts on the TRUE pose, so to reproduce its action the policy's
encoder -> GRU -> loc head is FORCED to reconstruct the true pose from beam + map
-- a dense action-supervision gradient on the whole SLAM stack, not just the
sparse RL reward. The same privileged aux targets ppo.py uses (room<->odom
transform + wall/cone labels) are folded in so the loc head is supervised
directly too. Both signals push the same representation.

BC is a WARM START: the PPO finetune above still learns flip-recovery, threading
cones the A* path clips, park-in-goal, and DR robustness from the real reward.
The exported ONNX has zero privileged inputs.
"""
from __future__ import annotations

import argparse
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np
import torch
import torch.nn.functional as F

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "src", "robot"))

from ppo import VecEnv, PPOConfig                      # noqa: E402
from net import RecurrentActorCritic                   # noqa: E402
from env import ACT_DIM                                # noqa: E402
from expert import ExpertPlanner                       # noqa: E402
from obs_spec import N_BINS                            # noqa: E402

T = 128                     # rollout chunk (truncated BPTT length)
N_TOK = N_BINS // 4          # wall/cone classifier token count (net.py ScanEncoder)


def _flip_flag(world):
    """1.0 if this episode's startup localiser seed is ~180-flipped / badly wrong
    (odom heading vs true off by > 35 deg) -- those episodes have a contradictory
    obs vs the true-pose expert action, so BC can't fit them; mask them out."""
    import math as _m
    e = abs((world.oyaw - world.yaw + _m.pi) % (2 * _m.pi) - _m.pi)
    return 1.0 if e > _m.radians(35.0) else 0.0


def _rollout_worker(conn, sensor, seeds, replan_every, noise, hidden=384, dagger=False):
    """Persistent env-rollout worker. Owns len(seeds) AvoidEnvs + expert planners.
    BC mode ('roll' <T>): the EXPERT drives, labels = expert action.
    DAGGER mode ('roll' <T> <state_dict>): the current POLICY drives (so the states
    visited are the policy's own distribution -- the covariate-shift fix), labels
    = what the expert would do at each visited state. Ships numpy batches back."""
    import numpy as _np
    import torch as _t
    _t.set_num_threads(1)
    from env import AvoidEnv
    from expert import ExpertPlanner
    envs = [AvoidEnv(sensor, pinned=False, seed=s) for s in seeds]
    for e in envs:
        e.set_curriculum(1.0)
    planners = [ExpertPlanner(replan_every=replan_every) for _ in seeds]
    for p in planners:
        p.new_episode()
    k = len(seeds)
    obs = _np.stack([e.reset()[0] for e in envs]).astype(_np.float32)
    rng = _np.random.default_rng((sum(seeds) * 2654435761) & 0xFFFFFFFF)
    od = obs.shape[-1]
    ac = h = None
    if dagger:
        from net import RecurrentActorCritic
        ac = RecurrentActorCritic(hidden).eval()
        h = ac.initial_state(k)
    while True:
        msg = conn.recv()
        if msg == "stop":
            conn.close()
            return
        Tn = int(msg[0]) if isinstance(msg, tuple) else int(msg)
        if dagger:
            ac.load_state_dict(msg[1])
        b_obs = _np.zeros((Tn, k, od), _np.float32)
        b_exp = _np.zeros((Tn, k, ACT_DIM), _np.float32)
        b_done = _np.zeros((Tn, k), _np.float32)
        b_pose = _np.zeros((Tn, k, 5), _np.float32)
        b_cg = _np.zeros((Tn, k, N_TOK), _np.float32)
        b_ok = _np.zeros((Tn, k), _np.float32)                 # 1 = seed OK (train), 0 = flipped (mask)
        flip = _np.array([_flip_flag(e.world) for e in envs], _np.float32)
        for t in range(Tn):
            exp_a = _np.zeros((k, ACT_DIM), _np.float32)
            for i, e in enumerate(envs):
                exp_a[i] = planners[i].action(e.world)         # EXPERT label, true pose
            b_obs[t] = obs
            b_exp[t] = exp_a
            b_ok[t] = 1.0 - flip
            if dagger:
                with _t.no_grad():
                    pa, _, _, h = ac.act(_t.from_numpy(obs), h, deterministic=True)
                drive = _np.clip(pa.numpy() + 0.5 * noise * rng.standard_normal((k, ACT_DIM), dtype=_np.float32),
                                 -1.0, 1.0)
            else:
                drive = _np.clip(exp_a + noise * rng.standard_normal((k, ACT_DIM), dtype=_np.float32),
                                 -1.0, 1.0)
            for i, e in enumerate(envs):
                o, _r, term, trunc, info = e.step(drive[i])
                d = term or trunc
                b_pose[t, i] = info["true_pose"]
                b_cg[t, i] = info["cone_gt"]
                b_done[t, i] = 1.0 if d else 0.0
                if d:
                    o, _ = e.reset()
                    planners[i].new_episode()
                    if dagger:
                        h[:, i] = 0.0
                    flip[i] = _flip_flag(e.world)
                obs[i] = o
        conn.send((b_obs, b_exp, b_done, b_pose, b_cg, b_ok))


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
    cfg = PPOConfig()
    ap = argparse.ArgumentParser()
    ap.add_argument("--sensor", required=True, choices=["lidar", "ultrasonic", "sonar"])
    ap.add_argument("--rounds", type=int, default=700)
    ap.add_argument("--envs", type=int, default=48)
    ap.add_argument("--epochs", type=int, default=1)
    ap.add_argument("--threads", type=int, default=10, help="torch CPU threads (box has 12 cores)")
    ap.add_argument("--lr", type=float, default=6e-4)
    ap.add_argument("--lr-floor", type=float, default=0.06,
                    help="cosine-decay LR to this fraction of --lr by the last round")
    ap.add_argument("--noise", type=float, default=0.12, help="Gaussian on expert action for coverage")
    ap.add_argument("--replan-every", type=int, default=4,
                    help="A* replan cadence (calls). true-pose expert -> no drift, so 4 is plenty and ~4x faster than 1")
    ap.add_argument("--eval-every", type=int, default=40, help="greedy-clear probe cadence (rounds, expensive)")
    ap.add_argument("--log-every", type=int, default=5, help="cheap act_mse/locP/locH line cadence (rounds)")
    ap.add_argument("--bc-coef", type=float, default=10.0, help="weight on the action-clone MSE")
    ap.add_argument("--aux-coef", type=float, default=cfg.aux_coef)
    ap.add_argument("--aux-head-coef", type=float, default=cfg.aux_head_coef)
    ap.add_argument("--aux-sign-coef", type=float, default=cfg.aux_sign_coef)
    ap.add_argument("--aux-wall-coef", type=float, default=cfg.aux_wall_coef)
    ap.add_argument("--out", default=None)
    ap.add_argument("--hidden", type=int, default=cfg.hidden)
    ap.add_argument("--workers", type=int, default=0,
                    help="parallel env-rollout processes (0 = serial, in-process). ~cores-1 is good.")
    ap.add_argument("--mask-flipped", type=int, default=1,
                    help="1 = drop episodes whose startup seed is ~180-flipped from the BC loss "
                         "(their obs contradicts the true-pose expert action). PPO finetune learns "
                         "flip-recovery from the real reward instead.")
    ap.add_argument("--dagger", default=None,
                    help="DAgger mode: resume weights from this .pt, then roll the CURRENT POLICY "
                         "(not the expert) so training sees the policy's own state distribution; "
                         "labels stay = expert action. Fixes BC covariate shift. Needs --workers.")
    args = ap.parse_args()
    sensor = "sonar" if args.sensor in ("sonar", "ultrasonic") else "lidar"
    out = args.out or os.path.join(os.path.dirname(__file__), "checkpoints", f"policy_{sensor}_bc.pt")
    os.makedirs(os.path.dirname(out), exist_ok=True)

    torch.set_num_threads(max(1, args.threads))
    N = args.envs
    W = max(0, args.workers)

    workers = []
    vec = planners = None
    if W > 0:
        ctx = mp.get_context("spawn")
        base = 1234
        # split N envs across W workers
        sizes = [N // W + (1 if i < N % W else 0) for i in range(W)]
        s0 = 0
        for wi, sz in enumerate(sizes):
            seeds = list(range(base + s0, base + s0 + sz)); s0 += sz
            pc, cc = ctx.Pipe()
            p = ctx.Process(target=_rollout_worker,
                            args=(cc, sensor, seeds, args.replan_every, args.noise,
                                  args.hidden, bool(args.dagger)), daemon=True)
            p.start()
            workers.append((p, pc))
        print(f"[bc {sensor}] {W} rollout workers x ~{sizes[0]} envs"
              f"{'  (DAGGER: policy drives, expert labels)' if args.dagger else ''}", flush=True)
    else:
        vec = VecEnv(sensor, pinned=False, num_envs=N, base_seed=1234)
        vec.set_progress(1.0)
        planners = [ExpertPlanner(replan_every=args.replan_every) for _ in range(N)]
        for p in planners:
            p.new_episode()

    ac = RecurrentActorCritic(args.hidden)
    if args.dagger:
        _d = torch.load(args.dagger, map_location="cpu", weights_only=True)
        ac.load_state_dict(_d["state_dict"])
        print(f"[bc {sensor}] DAgger: resumed weights from {args.dagger}", flush=True)
    opt = torch.optim.Adam(ac.parameters(), lr=args.lr)
    obs = None if W > 0 else torch.as_tensor(vec.reset(), dtype=torch.float32)
    print(f"[bc {sensor}] {args.rounds} rounds x {T} steps x {N} envs  -> {out}", flush=True)
    print(f"[bc {sensor}] loss = {args.bc_coef} * act_mse + {args.aux_coef} * loc_pos "
          f"+ {args.aux_head_coef} * loc_head + {args.aux_sign_coef} * sign + "
          f"{args.aux_wall_coef} * wall", flush=True)
    t0 = time.time()
    for rnd in range(1, args.rounds + 1):
        frac = 0.5 * (1.0 + math.cos(math.pi * (rnd - 1) / max(1, args.rounds - 1)))
        lr_now = args.lr * (args.lr_floor + (1.0 - args.lr_floor) * frac)
        for pg in opt.param_groups:
            pg["lr"] = lr_now

        if W > 0:
            _msg = (T, {k: v.detach().cpu() for k, v in ac.state_dict().items()}) if args.dagger else T
            for _p, pc in workers:
                pc.send(_msg)
            parts = [pc.recv() for _p, pc in workers]        # each: (obs,exp,done,pose,cg,ok) (T,k,*)
            b_obs = torch.from_numpy(np.concatenate([p[0] for p in parts], axis=1))
            b_exp = torch.from_numpy(np.concatenate([p[1] for p in parts], axis=1))
            b_done = torch.from_numpy(np.concatenate([p[2] for p in parts], axis=1))
            b_pose = torch.from_numpy(np.concatenate([p[3] for p in parts], axis=1))
            b_conegt = torch.from_numpy(np.concatenate([p[4] for p in parts], axis=1))
            b_ok = torch.from_numpy(np.concatenate([p[5] for p in parts], axis=1))   # (T,N) 1=train 0=flipped
        else:
            b_obs = torch.zeros(T, N, obs.shape[-1])
            b_exp = torch.zeros(T, N, ACT_DIM)
            b_done = torch.zeros(T, N)
            b_pose = torch.zeros(T, N, 5)
            b_conegt = torch.zeros(T, N, N_TOK)
            for t in range(T):
                acts = np.zeros((N, ACT_DIM), np.float32)
                for i, e in enumerate(vec.envs):
                    acts[i] = planners[i].action(e.world)     # expert on TRUE pose
                b_obs[t] = obs
                b_exp[t] = torch.as_tensor(acts)
                noisy = np.clip(acts + args.noise * np.random.randn(N, ACT_DIM).astype(np.float32), -1, 1)
                nobs, _rew, done, info = vec.step(noisy)
                b_done[t] = torch.as_tensor(done)
                b_pose[t] = torch.as_tensor([inf["true_pose"] for inf in info], dtype=torch.float32)
                b_conegt[t] = torch.as_tensor([inf["cone_gt"] for inf in info], dtype=torch.float32)
                for i in range(N):
                    if done[i]:
                        planners[i].new_episode()
                obs = torch.as_tensor(nobs, dtype=torch.float32)
            b_ok = torch.ones(T, N)

        if not args.mask_flipped:
            b_ok = torch.ones_like(b_ok)
        m = b_ok.unsqueeze(-1)                                # (T,N,1) broadcast mask
        denom = b_ok.sum().clamp_min(1.0)

        last = last_a = last_p = last_h = 0.0
        for _ in range(args.epochs):
            h0 = ac.initial_state(N)
            mean, _val, loc, cone_logit, _hn = ac.forward(b_obs, h0, dones=b_done)
            # flipped-seed episodes have a contradictory obs vs the true-pose
            # expert action -> mask them from every term (m: (T,N,1), denom = #kept).
            act_l = ((mean - b_exp).pow(2) * m).sum() / (denom * ACT_DIM)
            aux_err = (loc[..., 0:4] - b_pose[..., 0:4]).pow(2) * m
            pos_l = aux_err[..., 0:2].sum() / (denom * 2)
            head_l = aux_err[..., 2:4].sum() / (denom * 2)
            sign_l = (F.binary_cross_entropy_with_logits(loc[..., 4], b_pose[..., 4], reduction="none")
                      * b_ok).sum() / denom
            wall_l = (F.binary_cross_entropy_with_logits(cone_logit, b_conegt, reduction="none")
                      * m).sum() / (denom * N_TOK)
            loss = (args.bc_coef * act_l
                    + args.aux_coef * pos_l + args.aux_head_coef * head_l
                    + args.aux_sign_coef * sign_l + args.aux_wall_coef * wall_l)
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(ac.parameters(), 0.5)
            opt.step()
            last, last_a = float(loss.detach()), float(act_l.detach())
            last_p, last_h = float(pos_l.detach()) ** 0.5, float(head_l.detach()) ** 0.5

        do_eval = rnd % args.eval_every == 0 or rnd == args.rounds
        if do_eval or rnd % args.log_every == 0:
            sps = rnd * T * N / (time.time() - t0)
            cr = greedy_clear(ac, sensor, n=32) if do_eval else None
            crtxt = f"greedy-clear {cr:.0%}" if cr is not None else "greedy-clear   -- "
            print(f"[bc {sensor}] round {rnd:4d}/{args.rounds}  act_mse {last_a:.4f}  "
                  f"locP {last_p:.3f}  locH {last_h:.3f}  {crtxt}  "
                  f"({sps:.0f} env-steps/s)", flush=True)
            if do_eval:
                torch.save({"state_dict": ac.state_dict(), "hidden": args.hidden, "sensor": sensor}, out)

    torch.save({"state_dict": ac.state_dict(), "hidden": args.hidden, "sensor": sensor}, out)
    print(f"[bc {sensor}] saved {out}", flush=True)
    for p, pc in workers:
        try:
            pc.send("stop")
        except Exception:
            pass
    for p, pc in workers:
        p.join(timeout=3)
        if p.is_alive():
            p.terminate()


if __name__ == "__main__":
    main()
