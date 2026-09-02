"""
ppo.py  --  a small, readable recurrent-PPO trainer (torch, CPU).

Truncated-BPTT PPO over a GRU policy. num_envs sequential 2-D sims (cheap), a
fixed rollout, GAE, clipped policy + value loss, entropy bonus. No SB3.

~200 lines. Every rollout prints a timestamped line -- clock time, reward,
success-rate, steps/s, elapsed, ETA. Checkpoints are stamped with step + save
time. TensorBoard optional.
"""

from __future__ import annotations

import datetime as _dt
import time
from dataclasses import dataclass

import numpy as np
import torch
import torch.nn as nn

from net import RecurrentActorCritic
from env import AvoidEnv, ACT_DIM


@dataclass
class PPOConfig:
    total_steps: int = 1_000_000
    num_envs: int = 32               # sims run sequentially, but a wider batch steadies the
                                     #   gradient on a sparse-success task
    rollout_len: int = 256
    bptt_len: int = 32
    epochs: int = 4
    gamma: float = 0.997             # goal can be ~20 s away; 0.99 (~2 s horizon) never let the
                                     #   +100 propagate back
    gae_lambda: float = 0.95
    clip: float = 0.2
    lr: float = 3e-4
    ent_coef: float = 0.01           # more early exploration to escape the "idle" basin
    vf_coef: float = 0.5
    max_grad_norm: float = 0.5
    hidden: int = 256
    # -- schedules. curriculum ramps spawn distance + cone size (env.set_curriculum);
    #    lr and entropy anneal over the whole run. --
    curriculum_steps: int = 1_500_000  # slower ramp -- the policy needs to consolidate each stage
    lr_final_frac: float = 0.1       # linearly anneal lr to this * lr by the end
    ent_final_frac: float = 0.1      # linearly anneal the entropy bonus to this * ent_coef by the end
    view: bool = False               # open a live pygame window on env 0 (~10% slower)
    torch_threads: int = 1           # pin torch CPU threads. This net is dispatch-bound, not
                                     #   compute-bound, so fewer threads train faster: measured
                                     #   on an i7-1355U, +35% at hidden=128 / +13% at hidden=256
                                     #   vs torch's all-core default. 0 = leave torch's default.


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

    def set_progress(self, frac: float):
        for e in self.envs:
            e.set_curriculum(frac)


def train(sensor: str, cfg: PPOConfig, out_pt: str, seed: int = 0,
          tb_dir: str | None = None):
    torch.manual_seed(seed)
    np.random.seed(seed)
    if cfg.torch_threads and cfg.torch_threads > 0:
        torch.set_num_threads(cfg.torch_threads)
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
    n_layers = h.shape[0]
    ep_ret = np.zeros(cfg.num_envs, np.float32)
    ret_hist, succ_hist, outc_hist = [], [], []
    step = 0
    t_start = time.time()
    rollout = 0
    best_suc, best_ret, saved_best = -1.0, -1e9, False
    suc_series: list[float] = []

    def _hms(sec: float) -> str:
        sec = int(max(0.0, sec))
        return f"{sec // 3600}:{sec % 3600 // 60:02d}:{sec % 60:02d}"

    def _now() -> str:
        return _dt.datetime.now().strftime("%H:%M:%S")

    print(f"[{sensor}] {_dt.datetime.now():%Y-%m-%d %H:%M:%S}  start  "
          f"{cfg.total_steps:,} steps  hidden {cfg.hidden}  envs {cfg.num_envs}  "
          f"threads {cfg.torch_threads or torch.get_num_threads()}")

    view = None
    if cfg.view:
        from train_view import TrainView
        view = TrainView(True, sensor, cfg.hidden)
    vstat: dict = {"envs": cfg.num_envs}

    def _save(path: str) -> None:
        torch.save({"state_dict": ac.state_dict(), "hidden": cfg.hidden,
                    "sensor": sensor, "step": step,
                    "saved": _dt.datetime.now().isoformat(timespec="seconds")}, path)

    T, N = cfg.rollout_len, cfg.num_envs
    # rollout buffers -- allocated ONCE and overwritten in place each rollout
    # (every slot is written before it's read), so the trainer isn't churning
    # ~2k-element tensors through the allocator every 256 steps.
    b_obs = torch.zeros(T, N, obs.shape[-1])
    b_act = torch.zeros(T, N, ACT_DIM)
    b_logp = torch.zeros(T, N)
    b_val = torch.zeros(T, N)
    b_rew = torch.zeros(T, N)
    b_done = torch.zeros(T, N)
    b_h = torch.zeros(T, n_layers, N, cfg.hidden)

    while step < cfg.total_steps:
        frac = step / cfg.total_steps
        _cur_span = min(cfg.curriculum_steps, cfg.total_steps)   # a short run still reaches full difficulty
        cur = 1.0 if _cur_span <= 0 else min(1.0, step / _cur_span)
        vec.set_progress(cur)
        lr_now = cfg.lr * (1.0 - (1.0 - cfg.lr_final_frac) * frac)
        for _pg in opt.param_groups:
            _pg["lr"] = lr_now
        ent_now = cfg.ent_coef * (1.0 - (1.0 - cfg.ent_final_frac) * frac)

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
                    oc = info[i].get("outcome", "?")
                    ret_hist.append(ep_ret[i])
                    succ_hist.append(1.0 if oc == "cleared" else 0.0)
                    outc_hist.append(oc)
                    ep_ret[i] = 0.0
                    h[:, i] = 0.0                       # reset that env's memory
            obs = torch.as_tensor(nobs, dtype=torch.float32)
            step += N

            if view is not None and not view.closed:
                vstat.update(step=step, cur=cur, lr=lr_now, suc_hist=suc_series)
                view.tick(vec.envs, obs.numpy(), vstat)

        del ret_hist[:-400], succ_hist[:-400], outc_hist[:-400]  # keep the histories bounded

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
            if view is not None:
                view.pump()                        # keep the window alive through optimize
            np.random.shuffle(starts)
            for s0 in starts:
                s1 = min(s0 + cfg.bptt_len, T)
                o = b_obs[s0:s1]
                h0 = b_h[s0].detach()
                mean, val, _ = ac.forward(o, h0, dones=b_done[s0:s1])
                dist = ac.dist(mean)
                logp = dist.log_prob(b_act[s0:s1]).sum(-1)
                ratio = torch.exp(logp - b_logp[s0:s1])
                a_chunk = adv[s0:s1]
                pl = -torch.min(ratio * a_chunk,
                                torch.clamp(ratio, 1 - cfg.clip, 1 + cfg.clip) * a_chunk).mean()
                vl = 0.5 * (val - ret[s0:s1]).pow(2).mean()
                ent = dist.entropy().sum(-1).mean()
                loss = pl + cfg.vf_coef * vl - ent_now * ent
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(ac.parameters(), cfg.max_grad_norm)
                opt.step()

        rollout += 1
        if ret_hist:
            mret = float(np.mean(ret_hist[-200:]))
            msuc = float(np.mean(succ_hist[-200:]))
            elapsed = time.time() - t_start
            sps = step / elapsed
            eta = (cfg.total_steps - step) / sps if sps > 0 else 0.0
            suc_series.append(msuc)
            del suc_series[:-400]
            recent = outc_hist[-200:]
            nb = len(recent) or 1
            rate = {k: recent.count(k) / nb for k in
                    ("cleared", "collision", "out_of_bounds", "timeout")}
            vstat.update(mret=mret, msuc=msuc, sps=sps)
            tag = f"  cur {cur:.2f}" if cur < 1.0 else ""
            print(f"{_now()} [{sensor}] step {step:>9,}  ep_ret {mret:7.2f}  "
                  f"success {msuc:5.1%}  "
                  f"[clr {rate['cleared']:3.0%} col {rate['collision']:3.0%} "
                  f"oob {rate['out_of_bounds']:3.0%} to {rate['timeout']:3.0%}]  "
                  f"{sps:6.0f} steps/s  eta {_hms(eta)}{tag}")
            if writer:
                writer.add_scalar("ep_return", mret, step)
                writer.add_scalar("success_rate", msuc, step)
                writer.add_scalar("rate/collision", rate["collision"], step)
                writer.add_scalar("rate/out_of_bounds", rate["out_of_bounds"], step)
                writer.add_scalar("rate/timeout", rate["timeout"], step)
                writer.add_scalar("lr", lr_now, step)
                writer.add_scalar("curriculum", cur, step)
                writer.add_scalar("steps_per_s", sps, step)
            # best-so-far, judged only once the course is at full difficulty -- so a
            # run that dies mid-way still leaves the strongest real checkpoint on disk
            if cur >= 1.0 and len(succ_hist) >= 200 and (
                    msuc > best_suc or (msuc == best_suc and mret > best_ret)):
                best_suc, best_ret, saved_best = msuc, mret, True
                _save(out_pt)
                print(f"{_now()}     -> new best: success {msuc:.1%}  ep_ret {mret:.2f}  "
                      f"saved {out_pt}")

    final_pt = out_pt.replace(".pt", "_final.pt")
    _save(final_pt)
    wall = _hms(time.time() - t_start)
    if not saved_best:
        _save(out_pt)
        print(f"{_now()} done in {wall}  saved {out_pt}  (final weights -- no full-difficulty "
              f"rollout cleared the bar, so best == final)")
    else:
        print(f"{_now()} done in {wall}  kept best checkpoint {out_pt}  "
              f"(success {best_suc:.1%}, ep_ret {best_ret:.2f});  final weights at {final_pt}")
    if view is not None:
        view.close()
    if writer:
        writer.close()
    return ac
