"""
net.py  --  the recurrent actor-critic policy.

  obs (12): spinning beam (bearing, range, valid) + wheel-odometry pose
            (x, y, cos yaw, sin yaw) + body velocity (vx, vy, omega) + own last
            command (prev_v, prev_omega)   -- see env.py
    -> MLP encoder (2 layers, LayerNorm + GELU)
    -> GRU (the memory that integrates the sweeping beam over time)
    -> policy head (2 layers) -> action mean   (+ learned log-std)
    -> value head  (2 layers) -> state value

Default hidden = 128  ->  ~180k params. Bump --hidden to 256 for ~600k.
Small enough for <1 ms inference on a Pi 4; big enough to be a real policy.
"""

from __future__ import annotations

import math

import torch
import torch.nn as nn

from env import OBS_DIM, ACT_DIM

_LOG_SQRT_2PI = 0.5 * math.log(2.0 * math.pi)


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
    def __init__(self, hidden: int = 128):
        super().__init__()
        self.hidden = hidden
        self.enc = _mlp([OBS_DIM, hidden, hidden])
        self.gru = nn.GRU(hidden, hidden, num_layers=1, batch_first=False)
        self.pi = _mlp([hidden, hidden, ACT_DIM])
        self.vf = _mlp([hidden, hidden, 1])
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.5))

    # -- sequence forward (training) -- obs: (T, B, OBS_DIM), h0: (1, B, H) -- #
    def forward(self, obs, h0):
        z = self.enc(obs)
        z, hn = self.gru(z, h0)
        mean = torch.tanh(self.pi(z))
        value = self.vf(z).squeeze(-1)
        return mean, value, hn

    def std(self):
        return torch.exp(self.log_std).clamp(1e-3, 2.0)

    def dist(self, mean):
        return torch.distributions.Normal(mean, self.std())

    # closed-form diagonal-Gaussian log-prob / entropy -- ~3x cheaper than building a
    # torch.distributions.Normal every rollout step and every BPTT chunk, same maths.
    def log_prob(self, mean, a):
        std = self.std()
        return (-0.5 * ((a - mean) / std) ** 2 - torch.log(std) - _LOG_SQRT_2PI).sum(-1)

    def entropy(self):
        # independent of the mean for a Gaussian -> one scalar for the whole batch
        return (0.5 + _LOG_SQRT_2PI + torch.log(self.std())).sum()

    # -- single step (rollout / eval) -- obs: (B, OBS_DIM), h: (1, B, H) -- #
    @torch.no_grad()
    def act(self, obs, h, deterministic: bool = False):
        mean, value, hn = self.forward(obs.unsqueeze(0), h)
        mean, value = mean.squeeze(0), value.squeeze(0)
        if deterministic:
            return mean, None, value, hn
        a = mean + self.std() * torch.randn_like(mean)          # == Normal(mean, std).sample()
        return a.clamp(-1, 1), self.log_prob(mean, a), value, hn

    def initial_state(self, batch: int, device="cpu"):
        return torch.zeros(1, batch, self.hidden, device=device)


class ActorOnnx(nn.Module):
    """Deterministic actor for export: (obs, h) -> (action, h_next)."""
    def __init__(self, ac: RecurrentActorCritic):
        super().__init__()
        self.enc, self.gru, self.pi = ac.enc, ac.gru, ac.pi

    def forward(self, obs, h):                 # obs: (1, OBS_DIM)  h: (1, 1, H)
        z = self.enc(obs).unsqueeze(0)         # (1, 1, H)
        z, hn = self.gru(z, h)
        return torch.tanh(self.pi(z.squeeze(0))), hn
