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
import json
import multiprocessing as mp
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

from net import RecurrentActorCritic
from env import AvoidEnv, ACT_DIM
from obs_spec import N_BINS


@dataclass
class PPOConfig:
    total_steps: int = 1_000_000
    num_envs: int = 48               # sims run sequentially, but a wider batch steadies the
                                     #   gradient on a sparse-success task
    rollout_len: int = 256
    bptt_len: int = 32
    epochs: int = 4
    gamma: float = 0.997             # goal can be ~20 s away; 0.99 (~2 s horizon) never let the
                                     #   +100 propagate back
    gae_lambda: float = 0.92         # lower variance on 30 s episodes
    clip: float = 0.2
    lr: float = 3e-4
    ent_coef: float = 0.02           # W_IDLE guards the freeze basin; less blind exploration needed
                                     #   once the binned scan makes localisation learnable
    vf_coef: float = 0.5
    aux_coef: float = 8.0           # POSITION half of the self-localisation aux loss (net.aux predicts
                                     #   the room<->odom transform residual). TRAINING ONLY -- never exported.
    aux_head_coef: float = 20.0     # HEADING half (mod-PI, Change 21) -- the residual is well-conditioned
                                     #   and the scan carries the wall geometry heading falls out of.
    aux_sign_coef: float = 10.0     # (Change 22 / R18f) forward-sign BCE -- disambiguates which of the
                                     #   2 mod-PI axis-ends is forward. A discrete classification, not an
                                     #   ambiguous continuous regression -- should learn faster/cleaner.
    aux_wall_coef: float = 10.0     # (Change 25) LEARNED wall/cone classifier BCE. Unlike the other aux_*
                                     #   terms this trains a component that stays in the exported policy --
                                     #   see net.py ScanEncoder.conecls.
    pretrain_loc: int = 0           # first N steps: aux-loss ONLY (no policy/value/entropy). A short
                                     #   localisation pre-train; the acting-but-untrained policy gives
                                     #   diverse room coverage. 0 = straight to the full PPO loss.
    max_grad_norm: float = 0.5
    hidden: int = 384
    # -- schedules. curriculum ramps the spawn band + heading + cone size
    #    (env.set_curriculum); lr and entropy anneal over the whole run. --
    curriculum_steps: int = 1_200_000  # ~30% of a ~4M Phase-B run at ramp, the rest at full difficulty
    lr_final_frac: float = 0.1       # linearly anneal lr to this * lr by the end
    ent_final_frac: float = 0.05     # (Change 26) was 0.5 -- kept entropy >=50% strength through the WHOLE
                                     #   run, which (net.py's log_std is a single global, state-independent
                                     #   learned param) actively discourages std from shrinking even at the
                                     #   very end. R21's eval.py result showed a huge stochastic-training vs
                                     #   deterministic-eval gap (2-5% training success vs ~0% deterministic
                                     #   clear, near-zero collision/oob too -- a "freeze/hedge" mean action
                                     #   papered over by constant action noise during sampled rollouts).
                                     #   Decaying entropy much further by the end forces the policy to commit
                                     #   to a confident low-variance MEAN action -- what eval.py and the real
                                     #   robot (ActorOnnx, deterministic) actually run.
    view: bool = False               # open a live pygame window on env 0 (~10% slower)
    freeze_backbone: bool = False     # (Change 39) PPO trains only pi+vf+log_std; the BC perception/SLAM backbone is held fixed
    rollout_workers: int = 0         # (Change 38) parallel actor-learner rollout: N single-threaded
                                     #   worker processes each roll an env slice with a policy COPY
                                     #   (broadcast each round). 0 = serial in-process. ~cores-1 is good;
                                     #   the update stays single-process. Not compatible with --view.
    torch_threads: int = 1           # pin torch CPU threads. This net is dispatch-bound, not
                                     #   compute-bound, so fewer threads train faster: measured
                                     #   on an i7-1355U, +35% at hidden=128 / +13% at hidden=256
                                     #   vs torch's all-core default. 0 = leave torch's default.


class VecEnv:
    def __init__(self, sensor, pinned, num_envs, base_seed, gamma=0.997):
        # gamma is handed to every env so its potential-based approach shaping
        # (W_APPROACH * (prev_gd - gamma*gd)) telescopes under the SAME discount.
        self.envs = [AvoidEnv(sensor, pinned, seed=base_seed + i, gamma=gamma)
                     for i in range(num_envs)]
        self.n = num_envs

    def reset(self):
        return np.stack([e.reset()[0] for e in self.envs])

    def step(self, acts):
        obs, rew, done, info = [], [], [], []
        for e, a in zip(self.envs, acts):
            o, r, term, trunc, i = e.step(a)
            # timeout (trunc) is treated exactly like a hard terminal: no value
            # bootstrap past the time limit. Safe here because the env refunds all
            # approach shaping on a timeout, so a timed-out episode's return is ~0
            # with no far-from-goal terminal spike to mis-bootstrap.
            d = term or trunc
            if d:
                o, _ = e.reset()
            obs.append(o); rew.append(r); done.append(d); info.append(i)
        return np.stack(obs), np.array(rew, np.float32), np.array(done, np.float32), info

    def set_progress(self, frac: float):
        for e in self.envs:
            e.set_curriculum(frac)


def _ppo_worker(conn, sensor, k, hidden, gamma, base_seed):
    """(Change 38) persistent actor-learner rollout worker. Owns k envs + a policy
    COPY; each round: load the broadcast state_dict, roll T steps, ship back the
    per-step tensors for its env slice + episode-end events + its own last_val."""
    import numpy as _np
    import torch as _t
    _t.set_num_threads(1)
    _t.manual_seed(base_seed)
    _np.random.seed(base_seed & 0x7FFFFFFF)
    from net import RecurrentActorCritic
    from obs_spec import N_BINS
    ntok = N_BINS // 4
    vec = VecEnv(sensor, pinned=False, num_envs=k, base_seed=base_seed, gamma=gamma)
    ac = RecurrentActorCritic(hidden).eval()
    obs = _t.as_tensor(vec.reset(), dtype=_t.float32)
    h = ac.initial_state(k)
    L = h.shape[0]
    ep_ret = _np.zeros(k, _np.float32)
    while True:
        msg = conn.recv()
        if msg[0] == "stop":
            conn.close(); return
        _, sd, T, cur = msg
        ac.load_state_dict(sd)
        vec.set_progress(cur)
        od = obs.shape[-1]
        bo = _t.zeros(T, k, od); ba = _t.zeros(T, k, ACT_DIM)
        bl = _t.zeros(T, k); bv = _t.zeros(T, k); br = _t.zeros(T, k); bd = _t.zeros(T, k)
        bp = _t.zeros(T, k, 5); bc = _t.zeros(T, k, ntok); bk = _t.zeros(T, k)
        bh = _t.zeros(T, L, k, hidden)
        evt = []
        with _t.no_grad():
            for t in range(T):
                bo[t] = obs; bh[t] = h
                a, logp, val, h = ac.act(obs, h)
                nobs, rew, done, info = vec.step(a.numpy())
                ba[t] = a; bl[t] = logp; bv[t] = val
                br[t] = _t.as_tensor(rew); bd[t] = _t.as_tensor(done)
                bp[t] = _t.as_tensor([inf["true_pose"] for inf in info], dtype=_t.float32)
                bc[t] = _t.as_tensor([inf["cone_gt"] for inf in info], dtype=_t.float32)
                bk[t] = _t.as_tensor([inf.get("seed_ok", 1.0) for inf in info], dtype=_t.float32)
                ep_ret += rew
                for i in range(k):
                    if done[i]:
                        evt.append((float(ep_ret[i]), info[i].get("outcome", "?")))
                        ep_ret[i] = 0.0
                        h[:, i] = 0.0
                obs = _t.as_tensor(nobs, dtype=_t.float32)
            _, last_val, _, _, _ = ac.forward(obs.unsqueeze(0), h)
        conn.send((bo.numpy(), ba.numpy(), bl.numpy(), bv.numpy(), br.numpy(), bd.numpy(),
                   bp.numpy(), bc.numpy(), bk.numpy(), bh.numpy(),
                   last_val.squeeze(0).numpy(), evt))


LIVE_SAVE_EVERY_STEPS = 120_000     # rolling checkpoint cadence -- survives a kill, and lets
                                    #   the viewers load a mid-run policy (best-so-far is only
                                    #   written once cur >= 1.0)


def train(sensor: str, cfg: PPOConfig, out_pt: str, seed: int = 0,
          tb_dir: str | None = None, resume: str | None = None,
          resume_weights_only: bool = False):
    torch.manual_seed(seed)
    np.random.seed(seed)
    if cfg.torch_threads and cfg.torch_threads > 0:
        torch.set_num_threads(cfg.torch_threads)
    dev = "cpu"
    ac = RecurrentActorCritic(cfg.hidden).to(dev)
    vec = VecEnv(sensor, pinned=False, num_envs=cfg.num_envs, base_seed=seed * 1000,
                 gamma=cfg.gamma)

    _resume_step = 0
    if resume:
        _rck = torch.load(resume, map_location=dev, weights_only=True)
        ac.load_state_dict(_rck["state_dict"])
        if resume_weights_only:
            print(f"[{sensor}] loaded weights from {resume} (step reset to 0 -- "
                  f"fresh curriculum / schedules for this phase)")
        else:
            _resume_step = int(_rck.get("step", 0))
            print(f"[{sensor}] resumed from {resume} @ step {_resume_step:,} "
                  f"(optimiser state re-warms over the first few rollouts)")

    # (Change 39) FREEZE the perception + SLAM backbone during the PPO finetune.
    # The BC warm-start gives an accurate pose estimate (locP ~0.03); PPO's
    # policy/value gradient then drags the shared trunk off that solution
    # (locP degrades 0.05 -> 0.13 mid-run -> pose slips -> collisions -> spiral).
    # Freezing scan_enc / land_attn / prop_enc / fuse / gru / aux / loc_proj and
    # the LayerNorms leaves PPO to train ONLY pi + vf + log_std on a fixed,
    # accurate SLAM backbone. `conecls` lives in scan_enc so it freezes too --
    # fine, BC already trained it.
    if getattr(cfg, "freeze_backbone", False):
        _train_names = ("pi.", "vf.", "log_std")
        _nf = 0
        for _n, _p in ac.named_parameters():
            if not any(_n.startswith(t) or _n == t for t in _train_names):
                _p.requires_grad_(False)
                _nf += 1
        _tp = sum(p.numel() for p in ac.parameters() if p.requires_grad)
        print(f"[{sensor}] backbone FROZEN -- {_nf} tensors held at the BC solution; "
              f"training {_tp:,} params (pi + vf + log_std)")
    opt = torch.optim.Adam([p for p in ac.parameters() if p.requires_grad], lr=cfg.lr)

    writer = None
    if tb_dir:
        from torch.utils.tensorboard import SummaryWriter
        writer = SummaryWriter(tb_dir)

    obs = torch.as_tensor(vec.reset(), dtype=torch.float32)
    h = ac.initial_state(cfg.num_envs, dev)         # GRU hidden: (L, N, H)
    n_layers = h.shape[0]
    ep_ret = np.zeros(cfg.num_envs, np.float32)

    # (Change 38) parallel actor-learner rollout workers. Each owns an env slice +
    # a policy copy; the update stays here in the main process.
    _workers = []
    _W = int(getattr(cfg, "rollout_workers", 0) or 0)
    if _W > 0:
        assert not cfg.view, "--view is incompatible with --rollout-workers"
        _ctx = mp.get_context("spawn")
        _sizes = [cfg.num_envs // _W + (1 if i < cfg.num_envs % _W else 0) for i in range(_W)]
        for _wi, _sz in enumerate(_sizes):
            _pc, _cc = _ctx.Pipe()
            _pr = _ctx.Process(target=_ppo_worker,
                               args=(_cc, sensor, _sz, cfg.hidden, cfg.gamma,
                                     seed * 1000 + 1 + _wi * 97),
                               daemon=True)
            _pr.start()
            _workers.append((_pr, _pc))
        print(f"[{sensor}] {_W} rollout workers x ~{_sizes[0]} envs (parallel actor-learner)")
    ret_hist, succ_hist, outc_hist = [], [], []
    step = _resume_step
    _last_live_save = step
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

    # ---- live keyboard control (trainctl.py writes _ctl_<sensor>.cmd; we poll it
    #      each rollout). Nothing here changes the recipe -- it only saves/exports
    #      weights, pauses, spawns viewers, or stops. So both sensors stay
    #      identical unless the user deliberately intervenes on one. --
    _ctl_dir = os.path.dirname(out_pt) or "."
    _ctl_cmd = os.path.join(_ctl_dir, f"_ctl_{sensor}.cmd")
    _ctl_status = os.path.join(_ctl_dir, f"_ctl_{sensor}.status")
    _here = os.path.dirname(os.path.abspath(__file__))
    _repo = os.path.dirname(os.path.dirname(_here))
    _paused = [False]
    _stop = [False]
    _abort = [False]
    _cur = [0.0]
    _loc_only = [False]
    _pretrain_end = max(0, cfg.pretrain_loc)   # ABSOLUTE step target (not additive on resume)
    if cfg.pretrain_loc > 0:
        print(f"[{sensor}] localisation pre-train: aux-loss only for steps "
              f"{_resume_step:,}..{_pretrain_end:,}")
    _sig_t = [0.0]
    _ctl_mtime = [0.0]
    try:                                    # clear any stale command from a past run
        open(_ctl_cmd, "w").close()
        _ctl_mtime[0] = os.path.getmtime(_ctl_cmd)
    except OSError:
        pass

    def _ts_ckpt() -> str:
        p = out_pt.replace(".pt", f"_ckpt_{step}.pt")
        _save(p)
        return p

    def _write_status(paused: bool = False) -> None:
        try:
            with open(_ctl_status, "w") as fh:
                json.dump({"sensor": sensor, "step": step, "paused": paused,
                           "suc": round(float(np.mean(succ_hist[-200:])) if succ_hist else 0.0, 4),
                           "cur": round(_cur[0], 3),
                           "total": cfg.total_steps,
                           "t": _dt.datetime.now().strftime("%H:%M:%S")}, fh)
        except OSError:
            pass

    def _spawn(script: str, *extra: str) -> None:
        tgt = out_pt.replace(".pt", "_live.pt")
        if not os.path.exists(tgt):
            _save(tgt)
        try:
            subprocess.Popen([sys.executable, os.path.join(_here, script),
                              "--policy", tgt, *extra], cwd=_repo)
        except OSError as ex:
            print(f"{_now()} [ctl] {script} spawn failed: {ex}")

    def _export_now() -> None:
        tgt = out_pt.replace(".pt", "_live.pt")
        _save(tgt)
        try:
            from export_onnx import export
            export(tgt, tgt.replace(".pt", ".onnx"))
            print(f"{_now()} [ctl] exported {os.path.basename(tgt).replace('.pt', '.onnx')}")
        except Exception as ex:                       # noqa: BLE001
            print(f"{_now()} [ctl] export failed ({type(ex).__name__}: {ex})")

    def _do(cmd: str) -> None:
        cmd = cmd.strip().lower()
        if not cmd:
            return
        if cmd == "save":                            # Ctrl+S -- promote to the deployable policy + a ckpt
            _save(out_pt)
            print(f"{_now()} [ctl] saved {os.path.basename(out_pt)} + "
                  f"{os.path.basename(_ts_ckpt())} @ {step:,}")
        elif cmd in ("checkpoint", "ckpt"):          # Ctrl+K -- timestamped snapshot only
            print(f"{_now()} [ctl] checkpoint {os.path.basename(_ts_ckpt())}")
        elif cmd == "pick":                          # Ctrl+B -- keep a labelled snapshot you chose
            p = out_pt.replace(".pt", f"_pick_{step}.pt"); _save(p)
            print(f"{_now()} [ctl] kept {os.path.basename(p)}")
        elif cmd in ("pause", "toggle"):             # Ctrl+P
            _paused[0] = (not _paused[0]) if cmd == "toggle" else True
            print(f"{_now()} [ctl] {'PAUSED' if _paused[0] else 'resumed'} @ {step:,}")
        elif cmd in ("resume", "unpause"):
            _paused[0] = False
            print(f"{_now()} [ctl] resumed @ {step:,}")
        elif cmd == "view":                          # Ctrl+V -- html trace + live pygame window
            _spawn("view_web.py"); _spawn("view2d.py", "--follow")
            print(f"{_now()} [ctl] opened html + pygame views")
        elif cmd == "bake":                          # Ctrl+G -- refresh viewer.html only, no window
            _spawn("view_web.py")
            print(f"{_now()} [ctl] baking viewer.html")
        elif cmd == "export":                        # Ctrl+E -- ONNX from current weights
            _export_now()
        elif cmd == "status":                        # Ctrl+L -- force a status line now
            _write_status(_paused[0])
            print(f"{_now()} [ctl] step {step:,}  suc "
                  f"{(np.mean(succ_hist[-200:]) if succ_hist else 0):.1%}  cur {_cur[0]:.2f}")
        elif cmd == "stop":                          # Ctrl+Q -- checkpoint, then finish + export cleanly
            _ts_ckpt(); _stop[0] = True
            print(f"{_now()} [ctl] graceful stop @ {step:,} -- finishing + exporting")
        elif cmd == "abort":                         # Ctrl+X -- checkpoint then exit immediately
            _ts_ckpt(); _abort[0] = True
            print(f"{_now()} [ctl] ABORT @ {step:,} -- checkpoint saved, exiting now")
        else:
            print(f"{_now()} [ctl] ? unknown command {cmd!r}")

    def _drain_cmd() -> None:
        try:
            mt = os.path.getmtime(_ctl_cmd)
        except OSError:
            return
        if mt == _ctl_mtime[0]:
            return
        _ctl_mtime[0] = mt
        try:
            with open(_ctl_cmd) as fh:
                body = fh.read()
            open(_ctl_cmd, "w").close()               # ack: clear it
        except OSError:
            return
        for ln in body.splitlines():
            _do(ln)

    def _ctl_poll() -> None:
        _drain_cmd()
        while _paused[0] and not _stop[0] and not _abort[0]:
            _write_status(paused=True)
            time.sleep(0.2)
            _drain_cmd()
        if _abort[0]:
            try:
                if writer:
                    writer.close()
            finally:
                sys.stdout.flush(); sys.stderr.flush()
                os._exit(0)

    _sig_hits: list[float] = []

    def _on_sigint(_sig, _frm):
        now = time.time()
        _sig_hits.append(now)
        del _sig_hits[:-3]
        if len(_sig_hits) == 3 and now - _sig_hits[0] < 1.5:
            raise KeyboardInterrupt                   # 3 fast ^C -> real quit (escape hatch)
        _ts_ckpt()
        print(f"{_now()} [ctl] ^C -> checkpoint saved @ {step:,}; training continues "
              f"(^C x3 fast to actually quit; Ctrl+Q in trainctl to stop cleanly)")

    try:
        signal.signal(signal.SIGINT, _on_sigint)
    except (ValueError, OSError):                     # not the main thread / unsupported
        pass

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
    b_pose = torch.zeros(T, N, 5)     # room<->odom transform: dx,dy + cos/sin(2*dyaw) mod-PI heading + fwd-sign bit (R18f)
    b_conegt = torch.zeros(T, N, N_BINS // 4)   # (Change 25) per-token wall(0)/cone(1) ground truth
    b_ok = torch.ones(T, N)           # (Change 37) 1 = localiser seed sign OK, 0 = flipped -> mask from the POLICY loss
    b_h = torch.zeros(T, n_layers, N, cfg.hidden)

    while step < cfg.total_steps and not _stop[0] and not _abort[0]:
        frac = step / cfg.total_steps
        _cur_span = min(cfg.curriculum_steps, cfg.total_steps)   # a short run still reaches full difficulty
        cur = 1.0 if _cur_span <= 0 else min(1.0, step / _cur_span)
        _cur[0] = cur
        _loc_only[0] = step < _pretrain_end
        vec.set_progress(cur)
        lr_now = cfg.lr * (1.0 - (1.0 - cfg.lr_final_frac) * frac)
        for _pg in opt.param_groups:
            _pg["lr"] = lr_now
        ent_now = cfg.ent_coef * (1.0 - (1.0 - cfg.ent_final_frac) * frac)

        if _workers:                                  # (Change 38) parallel actor-learner rollout
            _ctl_poll()
            sd = {kk: vv.detach().cpu() for kk, vv in ac.state_dict().items()}
            for _p, pc in _workers:
                pc.send(("roll", sd, T, cur))
            parts = [pc.recv() for _p, pc in _workers]
            b_obs = torch.from_numpy(np.concatenate([p[0] for p in parts], axis=1))
            b_act = torch.from_numpy(np.concatenate([p[1] for p in parts], axis=1))
            b_logp = torch.from_numpy(np.concatenate([p[2] for p in parts], axis=1))
            b_val = torch.from_numpy(np.concatenate([p[3] for p in parts], axis=1))
            b_rew = torch.from_numpy(np.concatenate([p[4] for p in parts], axis=1))
            b_done = torch.from_numpy(np.concatenate([p[5] for p in parts], axis=1))
            b_pose = torch.from_numpy(np.concatenate([p[6] for p in parts], axis=1))
            b_conegt = torch.from_numpy(np.concatenate([p[7] for p in parts], axis=1))
            b_ok = torch.from_numpy(np.concatenate([p[8] for p in parts], axis=1))
            b_h = torch.from_numpy(np.concatenate([p[9] for p in parts], axis=2))
            last_val = torch.from_numpy(np.concatenate([p[10] for p in parts], axis=0))
            for p in parts:
                for (er, oc) in p[11]:
                    ret_hist.append(er)
                    succ_hist.append(1.0 if oc == "cleared" else 0.0)
                    outc_hist.append(oc)
            step += T * N
        else:
            for t in range(T):
                if step % 128 == 0:                       # ~sub-second latency on a keypress
                    _ctl_poll()
                b_obs[t] = obs
                b_h[t] = h
                a, logp, val, h = ac.act(obs, h)
                nobs, rew, done, info = vec.step(a.numpy())
                b_act[t], b_logp[t], b_val[t] = a, logp, val
                b_rew[t] = torch.as_tensor(rew)
                b_done[t] = torch.as_tensor(done)
                b_pose[t] = torch.as_tensor([inf["true_pose"] for inf in info], dtype=torch.float32)
                b_conegt[t] = torch.as_tensor([inf["cone_gt"] for inf in info], dtype=torch.float32)
                b_ok[t] = torch.as_tensor([inf.get("seed_ok", 1.0) for inf in info], dtype=torch.float32)
                ep_ret += rew
                for i in range(N):
                    if done[i]:
                        oc = info[i].get("outcome", "?")
                        ret_hist.append(ep_ret[i])
                        succ_hist.append(1.0 if oc == "cleared" else 0.0)
                        outc_hist.append(oc)
                        ep_ret[i] = 0.0
                        h[:, i] = 0.0                       # blank the finished env's GRU state
                obs = torch.as_tensor(nobs, dtype=torch.float32)
                step += N

                if view is not None and not view.closed:
                    vstat.update(step=step, cur=cur, lr=lr_now, suc_hist=suc_series)
                    view.tick(vec.envs, obs.numpy(), vstat)

            with torch.no_grad():
                _, last_val, _, _, _ = ac.forward(obs.unsqueeze(0), h)
                last_val = last_val.squeeze(0)

        del ret_hist[:-400], succ_hist[:-400], outc_hist[:-400]  # keep the histories bounded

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
        _auxsum, _auxn = 0.0, 0
        _auxpos, _auxhead = 0.0, 0.0   # R18d: split: position MSE (0:2) vs mod-PI heading MSE (2:4, cos/sin 2*dyaw)
        _auxsignacc = 0.0              # R18f: forward-sign classifier accuracy
        _wallacc = 0.0                 # (Change 25) wall/cone classifier accuracy
        for _ in range(cfg.epochs):
            if view is not None:
                view.pump()                        # keep the window alive through optimize
            np.random.shuffle(starts)
            for s0 in starts:
                s1 = min(s0 + cfg.bptt_len, T)
                o = b_obs[s0:s1]
                h0 = b_h[s0].detach()
                mean, val, aux_pred, cone_logit, _ = ac.forward(o, h0, dones=b_done[s0:s1])
                dist = ac.dist(mean)
                logp = dist.log_prob(b_act[s0:s1]).sum(-1)
                ratio = torch.exp(logp - b_logp[s0:s1])
                a_chunk = adv[s0:s1]
                # (Change 37) mask flipped-seed episodes from the POLICY objective:
                # their obs contradicts any goal-directed action, so PPO gradient
                # on them just teaches hesitation. value + aux still learn from
                # them (flipped -> low return / high loc error is honest signal).
                ok = b_ok[s0:s1]
                _okn = ok.sum().clamp_min(1.0)
                _pl_el = -torch.min(ratio * a_chunk,
                                    torch.clamp(ratio, 1 - cfg.clip, 1 + cfg.clip) * a_chunk)
                pl = (_pl_el * ok).sum() / _okn
                vl = 0.5 * (val - ret[s0:s1]).pow(2).mean()
                ent = (dist.entropy().sum(-1) * ok).sum() / _okn
                pose_chunk = b_pose[s0:s1]                        # (chunk, N, 5)
                aux_err = (aux_pred[..., 0:4] - pose_chunk[..., 0:4]).pow(2)  # dx,dy + mod-PI heading (R18d)
                aux_pos_l = aux_err[..., 0:2].mean()              # transform dx, dy
                aux_head_l = aux_err[..., 2:4].mean()             # cos, sin of 2*(heading residual) -- mod-PI
                aux_sign_l = F.binary_cross_entropy_with_logits(  # (R18f) forward-sign disambiguation
                    aux_pred[..., 4], pose_chunk[..., 4])
                # (Change 25) LEARNED wall/cone classifier loss -- against env.py's
                # privileged per-token ground truth. Unlike the aux terms above,
                # this trains a component that stays IN the exported network.
                wall_l = F.binary_cross_entropy_with_logits(cone_logit, b_conegt[s0:s1])
                aux_l = 0.5 * (aux_pos_l + aux_head_l)            # kept for the running-mean print only
                if _loc_only[0]:                                  # Phase A: localisation FIRST, but keep a
                    # small policy signal so the acting policy learns "don't ram a wall in 2 s" -> longer
                    # episodes -> the range scan actually fills -> localisation gets real data to learn from.
                    loss = (0.25 * (pl + cfg.vf_coef * vl - ent_now * ent)
                            + cfg.aux_coef * aux_pos_l + cfg.aux_head_coef * aux_head_l
                            + cfg.aux_sign_coef * aux_sign_l + cfg.aux_wall_coef * wall_l)
                else:
                    loss = (pl + cfg.vf_coef * vl - ent_now * ent
                            + cfg.aux_coef * aux_pos_l + cfg.aux_head_coef * aux_head_l
                            + cfg.aux_sign_coef * aux_sign_l + cfg.aux_wall_coef * wall_l)
                _auxsum += float(aux_l.detach()); _auxn += 1
                _auxpos += float(aux_err[..., 0:2].mean().detach())
                _auxhead += float(aux_err[..., 2:4].mean().detach())
                _auxsignacc += float(((aux_pred[..., 4] > 0) == (pose_chunk[..., 4] > 0.5)).float().mean().detach())
                _wallacc += float(((cone_logit > 0) == (b_conegt[s0:s1] > 0.5)).float().mean().detach())
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(ac.parameters(), cfg.max_grad_norm)
                opt.step()

        rollout += 1
        _write_status(_paused[0])
        if step - _last_live_save >= LIVE_SAVE_EVERY_STEPS:
            _last_live_save = step
            _save(out_pt.replace(".pt", "_live.pt"))     # rolling: kill-resume + mid-run viewing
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
            _n = max(_auxn, 1)
            _locp = (_auxpos / _n) ** 0.5     # position RMSE, fraction of room span (compare pre-Ch13 ~0.17)
            _loch = (_auxhead / _n) ** 0.5    # heading RMSE in cos/sin units (0 = exact, ~1.4 = random)
            _locs = _auxsignacc / _n          # (R18f) forward-sign classifier accuracy (0.5 = random, 1.0 = exact)
            _locw = _wallacc / _n             # (Change 25) wall/cone classifier accuracy (0.5 = random, 1.0 = exact)
            print(f"{_now()} [{sensor}] step {step:>9,}  ep_ret {mret:7.2f}  "
                  f"success {msuc:5.1%}  "
                  f"[clr {rate['cleared']:3.0%} col {rate['collision']:3.0%} "
                  f"oob {rate['out_of_bounds']:3.0%} to {rate['timeout']:3.0%}]  "
                  f"locP {_locp:.3f} locH {_loch:.3f} locS {_locs:.3f} locW {_locw:.3f}  "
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

    if _stop[0]:
        print(f"{_now()} [ctl] stop honoured @ {step:,} -- writing final + export")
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
    for _pr, _pc in _workers:
        try:
            _pc.send(("stop",))
        except Exception:
            pass
    for _pr, _pc in _workers:
        _pr.join(timeout=3)
        if _pr.is_alive():
            _pr.terminate()
    return ac
