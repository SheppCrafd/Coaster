"""
ppo.py  --  a small, readable recurrent-PPO trainer (torch, CPU).

Truncated-BPTT PPO over a GRU policy. num_envs sequential 2-D sims (cheap), a
fixed rollout, GAE, clipped policy + value loss, entropy bonus. No SB3.

~200 lines. Prints reward / success-rate every rollout; TensorBoard optional.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

import numpy as np
import torch
import torch.nn as nn

from net import RecurrentActorCritic
from env import AvoidEnv


@dataclass
class PPOConfig:
    total_steps: int = 1_000_000
    num_envs: int = 8
    rollout_len: int = 256
    bptt_len: int = 32
    epochs: int = 4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip: float = 0.2
    lr: float = 3e-4
    ent_coef: float = 0.003
    vf_coef: float = 0.5
    max_grad_norm: float = 0.5
    hidden: int = 128


class VecEnv:
    def __init__(self, sensor, pinned, num_envs, base_seed):
        self.envs = [AvoidEnv(sensor, pinned, seed=base_seed + i) for i in range(num_envs)]
        self.n = num_envs

    def reset(self):
        return np.stack([e.reset()[0] for e in self.envs])

    def step(self, acts):
        obs, rew, done, info = [], [], [], []
        for e, a in zip(self.envs, acts):
            o, r, term, trunc, i = e.step(a)
            d = term or trunc
            if d:
                o, _ = e.reset()
            obs.append(o); rew.append(r); done.append(d); info.append(i)
        return np.stack(obs), np.array(rew, np.float32), np.array(done, np.float32), info


def train(sensor: str, cfg: PPOConfig, out_pt: str, seed: int = 0,
          tb_dir: str | None = None):
    torch.manual_seed(seed)
    np.random.seed(seed)
    dev = "cpu"
    ac = RecurrentActorCritic(cfg.hidden).to(dev)
    opt = torch.optim.Adam(ac.parameters(), lr=cfg.lr)
    vec = VecEnv(sensor, pinned=False, num_envs=cfg.num_envs, base_seed=seed * 1000)

    writer = None
    if tb_dir:
        from torch.utils.tensorboard import SummaryWriter
        writer = SummaryWriter(tb_dir)

    obs = torch.as_tensor(vec.reset(), dtype=torch.float32)
    h = ac.initial_state(cfg.num_envs, dev)
    ep_ret = np.zeros(cfg.num_envs, np.float32)
    ret_hist, succ_hist = [], []
    step = 0
    t_start = time.time()
    rollout = 0

    T, N = cfg.rollout_len, cfg.num_envs
    while step < cfg.total_steps:
        b_obs = torch.zeros(T, N, obs.shape[-1])
        b_act = torch.zeros(T, N, ac.pi[-1].out_features)
        b_logp = torch.zeros(T, N)
        b_val = torch.zeros(T, N)
        b_rew = torch.zeros(T, N)
        b_done = torch.zeros(T, N)
        b_h = torch.zeros(T, 1, N, cfg.hidden)

        for t in range(T):
            b_obs[t] = obs
            b_h[t] = h
            a, logp, val, h = ac.act(obs, h)
            nobs, rew, done, info = vec.step(a.numpy())
            b_act[t], b_logp[t], b_val[t] = a, logp, val
            b_rew[t] = torch.as_tensor(rew)
            b_done[t] = torch.as_tensor(done)
            ep_ret += rew
            for i in range(N):
                if done[i]:
                    ret_hist.append(ep_ret[i])
                    succ_hist.append(1.0 if info[i].get("outcome") == "cleared" else 0.0)
                    ep_ret[i] = 0.0
                    h[:, i] = 0.0                       # reset that env's memory
            obs = torch.as_tensor(nobs, dtype=torch.float32)
            step += N

        with torch.no_grad():
            _, last_val, _ = ac.forward(obs.unsqueeze(0), h)
            last_val = last_val.squeeze(0)

        # GAE per env column
        adv = torch.zeros(T, N)
        gae = torch.zeros(N)
        for t in reversed(range(T)):
            nv = last_val if t == T - 1 else b_val[t + 1]
            nonterm = 1.0 - b_done[t]
            delta = b_rew[t] + cfg.gamma * nv * nonterm - b_val[t]
            gae = delta + cfg.gamma * cfg.gae_lambda * nonterm * gae
            adv[t] = gae
        ret = adv + b_val
        adv = (adv - adv.mean()) / (adv.std() + 1e-8)

        # BPTT-chunk update
        starts = list(range(0, T, cfg.bptt_len))
        for _ in range(cfg.epochs):
            np.random.shuffle(starts)
            for s0 in starts:
                s1 = min(s0 + cfg.bptt_len, T)
                o = b_obs[s0:s1]
                h0 = b_h[s0].detach()
                mean, val, _ = ac.forward(o, h0)
                dist = ac.dist(mean)
                logp = dist.log_prob(b_act[s0:s1]).sum(-1)
                ratio = torch.exp(logp - b_logp[s0:s1])
                a_chunk = adv[s0:s1]
                pl = -torch.min(ratio * a_chunk,
                                torch.clamp(ratio, 1 - cfg.clip, 1 + cfg.clip) * a_chunk).mean()
                vl = 0.5 * (val - ret[s0:s1]).pow(2).mean()
                ent = dist.entropy().sum(-1).mean()
                loss = pl + cfg.vf_coef * vl - cfg.ent_coef * ent
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(ac.parameters(), cfg.max_grad_norm)
                opt.step()

        rollout += 1
        if ret_hist:
            mret = float(np.mean(ret_hist[-200:]))
            msuc = float(np.mean(succ_hist[-200:]))
            sps = step / (time.time() - t_start)
            print(f"[{sensor}] step {step:>9,}  ep_ret {mret:7.2f}  success {msuc:5.1%}  "
                  f"{sps:6.0f} steps/s")
            if writer:
                writer.add_scalar("ep_return", mret, step)
                writer.add_scalar("success_rate", msuc, step)

    torch.save({"state_dict": ac.state_dict(), "hidden": cfg.hidden, "sensor": sensor}, out_pt)
    print(f"saved {out_pt}")
    if writer:
        writer.close()
    return ac
