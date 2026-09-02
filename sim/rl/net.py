"""
net.py  --  the recurrent actor-critic policy.

  obs (84): current spinning-beam sample (bearing, range, valid)
            + wheel-odometry pose (x, y, cos yaw, sin yaw)
            + body velocity (vx, vy, omega)
            + own last command (prev_v, prev_omega)
            + a rolling local point cloud: the last CLOUD_PTS=24 valid beam hits,
              each (x_body, y_body, present) in the current odometry frame  -- see env.py
    -> MLP encoder (2 layers, LayerNorm + GELU)
    -> 2-layer GRU (the memory that integrates the sweeping beam over time)
    -> LayerNorm
    -> policy head (2 layers) -> action mean   (+ learned log-std)
    -> value head  (2 layers) -> state value

Default hidden = 256, 2 GRU layers  ->  ~2.4M params.  --hidden 384  ->  ~5M.
Still a few ms of inference on a Pi 4 -- verify the loop holds 50 Hz.
"""

from __future__ import annotations

import torch
import torch.nn as nn

from env import OBS_DIM, ACT_DIM

GRU_LAYERS = 2


def _mlp(sizes, out_act=None):
    layers = []
    for i in range(len(sizes) - 1):
        layers.append(nn.Linear(sizes[i], sizes[i + 1]))
        if i < len(sizes) - 2:
            layers += [nn.LayerNorm(sizes[i + 1]), nn.GELU()]
    if out_act is not None:
        layers.append(out_act)
    return nn.Sequential(*layers)


class RecurrentActorCritic(nn.Module):
    def __init__(self, hidden: int = 256):
        super().__init__()
        self.hidden = hidden
        self.enc = _mlp([OBS_DIM, hidden, hidden])
        self.gru = nn.GRU(hidden, hidden, num_layers=GRU_LAYERS, batch_first=False)
        self.ln = nn.LayerNorm(hidden)
        self.pi = _mlp([hidden, hidden, ACT_DIM])
        self.vf = _mlp([hidden, hidden, 1])
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.5))

    # -- sequence forward (training) -- obs: (T, B, OBS_DIM), h0: (L, B, H) -- #
    #    dones: (T, B) optional. The GRU runs UNBROKEN across the whole window so
    #    the policy can learn to carry information for as long as an episode lasts;
    #    the ONLY reset is at a real episode boundary, where the finishing env's
    #    hidden column is zeroed (the next episode starts blank, same as at
    #    inference). Runs the GRU natively on the segments between episode
    #    boundaries -- no Python per-timestep loop.
    def forward(self, obs, h0, dones=None):
        z = self.enc(obs)
        if dones is None or not bool(torch.any(dones)):
            z, hn = self.gru(z, h0)
        else:
            T = z.shape[0]
            cuts = torch.nonzero(dones.any(dim=1), as_tuple=False).flatten().tolist()
            outs, h, start = [], h0, 0
            for c in cuts:
                o, h = self.gru(z[start:c + 1], h)
                outs.append(o)
                h = h * (1.0 - dones[c]).view(1, -1, 1)   # blank only the envs that just ended
                start = c + 1
            if start < T:
                o, h = self.gru(z[start:T], h)
                outs.append(o)
            z = torch.cat(outs, 0)
            hn = h
        z = self.ln(z)
        mean = torch.tanh(self.pi(z))
        value = self.vf(z).squeeze(-1)
        return mean, value, hn

    def dist(self, mean):
        std = torch.exp(self.log_std).clamp(1e-3, 2.0)
        return torch.distributions.Normal(mean, std)

    # -- single step (rollout / eval) -- obs: (B, OBS_DIM), h: (L, B, H) -- #
    @torch.no_grad()
    def act(self, obs, h, deterministic: bool = False):
        mean, value, hn = self.forward(obs.unsqueeze(0), h)
        mean, value = mean.squeeze(0), value.squeeze(0)
        if deterministic:
            return mean, None, value, hn
        d = self.dist(mean)
        a = d.sample()
        # return the RAW sample -- ppo stores it as b_act and the update recomputes
        # log_prob on it, so the two must match. The env clips to [-1,1] itself.
        return a, d.log_prob(a).sum(-1), value, hn

    def initial_state(self, batch: int, device="cpu"):
        return torch.zeros(GRU_LAYERS, batch, self.hidden, device=device)


class ActorOnnx(nn.Module):
    """Deterministic actor for export: (obs, h) -> (action, h_next)."""
    def __init__(self, ac: RecurrentActorCritic):
        super().__init__()
        self.enc, self.gru, self.ln, self.pi = ac.enc, ac.gru, ac.ln, ac.pi

    def forward(self, obs, h):                 # obs: (1, OBS_DIM)  h: (L, 1, H)
        z = self.enc(obs).unsqueeze(0)         # (1, 1, H)
        z, hn = self.gru(z, h)
        z = self.ln(z.squeeze(0))
        return torch.tanh(self.pi(z)), hn
