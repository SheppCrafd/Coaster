"""
net.py  --  the recurrent actor-critic policy.

The robot is plopped anywhere with no known start pose and must localise from
geometry. The observation (src/robot/obs_spec.py, OBS_DIM = 238) gives it:

  [0:PROP_DIM]  proprioception + constants -- current beam sample, cos/sin(dyaw),
               the dead-reckoned pose in the odom frame (ox,oy,cos/sin oyaw),
               body velocity, own last command, goal-in-room, the 14-cone map
  [PROP_DIM:]   N_BINS x (range, age, edge_score) -- a rolling range SCAN in the
               odom-world frame (the spinning beam, accumulated; the LD19's real
               output) plus (Change 24) a deterministic per-bin "how isolated is
               this hit" cue -- cones are small and isolated, walls are long and
               locally smooth -- computed from range values alone, no privilege.

    -> SCAN ENCODER: three circular Conv1d layers over the bearing bins. Reads
       wall segments and their bearings directly (the right prior for an
       ordered, wrap-around scan), sharpened by the edge-score channel.
    -> WALL/CONE CLASSIFIER (Change 25): a per-token LEARNED logit, trained with
       BCE against the simulator's real hit-type ground truth (env.py / ppo.py),
       but computed from nothing but the scan -- unlike the aux head below, this
       runs in the exported policy too; it's real perception, not a training
       crutch.
    -> LANDMARK CROSS-ATTENTION: scan tokens (armed with range + edge-score +
       cone-probability) query the known cone/goal/corner/wall map -- the
       explicit SLAM-style "which points are landmarks, match them to the map"
       step, now sharpened by the classifier telling it which tokens to trust
       for cone-matching.
    -> proprio MLP -> fuse -> encoder latent z
    -> 2-layer GRU + residual skip
    -> LayerNorm
    -> loc head    -> ROOM<->ODOM transform estimate (dx, dy, cos/sin 2*dyaw,
                     fwd sign). (Change 27) INJECTED back into the latent the
                     policy/value heads read -- computed from obs only (non-
                     privileged), so it runs in ActorOnnx / the export too, on
                     the conecls precedent. Only its LOSS TARGET (ppo.py) is
                     privileged / training-only.
    -> policy head -> action mean (+ learned log-std), from the loc-augmented latent
    -> value head  -> state value, from the same latent

Recurrent state is a single GRU tensor h : (GRU_LAYERS, B, hidden). ActorOnnx
streams (obs, h) -> (action, h_next); the loc estimate is recomputed inside it
identically, so the real-to-sim gap stays ZERO. The privileged pose TARGET
(ppo.py b_pose) is never in the graph.

Default hidden = 384 -> ~2.78M params.
"""

from __future__ import annotations

import torch
import torch.nn as nn
import torch.nn.functional as F

import math

from env import OBS_DIM, ACT_DIM
from obs_spec import N_BINS, BEAM_MAX_M, COURSE_LEN_X, COURSE_WID_Y

GRU_LAYERS = 2
SCAN_W = 3 * N_BINS                       # obs slots taken by the range scan (Ch24: 3/bin -- +edge score)
PROP_DIM = OBS_DIM - SCAN_W              # non-scan part of the obs (== 43)
POSE_SLC = slice(5, 7)                    # dead-reckoned odom position (ox/L, oy/W) in the obs
GOAL_SLC = slice(13, 15)                  # goal (x/L, y/W) in the obs
CONE_SLC = slice(15, 43)                  # 14 cones x (x/L, y/W) in the obs
ATT_D = 64                               # landmark cross-attention width
ATT_OUT = ATT_D + 2                      # (Change 34) + an explicit geometric (x,y) position readout
N_TOK = N_BINS // 4                      # landmark-attention scan tokens
ATT_HEADS = 2                            # (Change 19) multi-head scan<->map matching
# The known map the scan is matched against, all in normalised room coords.
# 4 room corners (points) + 4 room WALL SEGMENTS (midpoint + inward normal, Change
# 19). Corners + walls + the asymmetric cone layout are what break the near-
# rectangular room's ~180-deg heading ambiguity from an open-area blind spawn.
_CORNERS = torch.tensor([[0., 0.], [1., 0.], [0., 1.], [1., 1.]])
_WALLS = torch.tensor([                   # [mid_x, mid_y, normal_x, normal_y]
    [0.5, 0.0, 0.0,  1.0],                # south wall, normal points +y (into room)
    [0.5, 1.0, 0.0, -1.0],                # north wall
    [0.0, 0.5, 1.0,  0.0],                # west wall
    [1.0, 0.5, -1.0, 0.0],                # east wall
])


def _mlp(sizes, out_act=None):
    layers = []
    for i in range(len(sizes) - 1):
        layers.append(nn.Linear(sizes[i], sizes[i + 1]))
        if i < len(sizes) - 2:
            layers += [nn.LayerNorm(sizes[i + 1]), nn.GELU()]
    if out_act is not None:
        layers.append(out_act)
    return nn.Sequential(*layers)


class ScanEncoder(nn.Module):
    """Circular Conv1d reader for the (range, age, edge_score) x N_BINS range
    scan. Bins are an ordered, wrap-around bearing axis -> circular padding.
    Stride-2 downsamples but KEEPS the bearing axis (does NOT global-pool it):
    heading is exactly "which bearing has which wall", so pooling bearing away
    makes heading unrecoverable (locH stuck ~0.6 -- the bug this fixes).
    (Change 24) the 3rd input channel, edge_score, is a deterministic per-bin
    "how isolated is this hit" cue computed in obs_spec.build_obs from the raw
    scan alone (no privilege) -- a sharper, un-smoothed wall-vs-cone signal than
    the conv stack would have to rediscover on its own after downsampling."""

    def __init__(self, out: int = 96):
        super().__init__()
        self.c1 = nn.Conv1d(3, 24, 5, padding=2, padding_mode="circular")
        self.c2 = nn.Conv1d(24, 48, 5, stride=2, padding=2, padding_mode="circular")   # 64 -> 32
        self.c3 = nn.Conv1d(48, 64, 5, stride=2, padding=2, padding_mode="circular")   # 32 -> 16
        self.act = nn.GELU()
        self._flat = 64 * (N_BINS // 4)
        self.proj = nn.Linear(self._flat, out)
        # (Change 25) LEARNED per-token wall/cone classifier. Unlike the aux head
        # below, this is NOT training-only -- it runs on every real forward pass
        # (training AND the exported ONNX), reading nothing but `tok` (derived
        # purely from the scan). Only its SUPERVISION (in ppo.py, against
        # env.py's privileged ground truth) needs the simulator; at inference it
        # generalises from local scan shape alone, same as a real perception
        # model trained with labels but run on nothing but sensor data.
        self.conecls = nn.Linear(64, 1)

    def forward(self, scan_flat):                 # scan_flat: (..., 3*N_BINS)
        lead = scan_flat.shape[:-1]
        s = scan_flat.reshape(-1, N_BINS, 3)                     # (B, N_BINS, [range, age, edge])
        x = s.transpose(1, 2)                                    # (B, 3, N_BINS)
        x = self.act(self.c1(x))
        x = self.act(self.c2(x))
        tok = self.act(self.c3(x))                               # (B, 64, N_BINS//4)  per-bearing tokens
        pooled = self.proj(tok.flatten(1)).reshape(*lead, -1)
        # (Change 19) raw observed range per token: avg-pool the range channel
        # N_BINS -> N_BINS//4 so LandmarkAttn can match "wall at range r, bearing
        # b" against the corner/wall geometry, not just conv features.
        rng = s[..., 0].reshape(-1, N_BINS // 4, 4).mean(dim=-1)  # (B, N_BINS//4)
        # (Change 24) same pooling for edge_score: an undiluted "how cone-like is
        # this token" cue fed straight into LandmarkAttn's query, not just mixed
        # into the conv features -- explicitly sharpens which tokens should
        # matter for cone-map matching vs. which are wall clutter.
        edge = s[..., 2].reshape(-1, N_BINS // 4, 4).mean(dim=-1)  # (B, N_BINS//4)
        # (Change 25) learned wall(0)/cone(1) logit per token, from conv features
        # alone -- see the ppo.py loss for how this gets supervised.
        cone_logit = self.conecls(tok.transpose(1, 2)).squeeze(-1)  # (B, N_BINS//4)
        return pooled, tok, rng, edge, cone_logit                 # tok: (flatB, 64, N_BINS//4)


class LandmarkAttn(nn.Module):
    """Cross-attention that MATCHES the observed scan against the known map --
    the 14 fixed cones + the goal + the 4 room corners, all in room coords from
    the obs. Query = the scan's per-bearing tokens; keys/values = per-landmark
    embeddings. This is the explicit scan-matching the MLP fusion was too weak to
    do: it's what breaks the near-rectangular room's ~180-deg heading ambiguity
    from an open-area blind spawn. Map coords come from the obs (byte-identical
    sim/robot) -> RTSG stays zero."""

    def __init__(self, tok_ch: int = 64, n_tok: int = N_BINS // 4,
                 d: int = ATT_D, heads: int = ATT_HEADS):
        super().__init__()
        self.h = heads
        self.dh = d // heads
        self.d = d
        self.n_tok = n_tok
        self.q = nn.Linear(tok_ch + 3, d)      # (Ch19) +1 range, (Ch24) +1 edge score, (Ch25) +1 cone prob
        self.land = _mlp([4, 48, d])           # (Change 19) xy + inward normal (0,0 for point landmarks)
        self.k = nn.Linear(d, d)
        self.v = nn.Linear(d, d)
        self.scale = self.dh ** -0.5
        self.out_ln = nn.LayerNorm(d)
        self.register_buffer("corners", _CORNERS.clone(), persistent=False)
        self.register_buffer("walls", _WALLS.clone(), persistent=False)
        # (Change 34) EXPLICIT GEOMETRIC POSITION READOUT. The mean-pooled context
        # above throws away the per-token geometry -- "bearing b hit landmark L at
        # range r" pins the robot to L - r*dir(b). Recover it: each token's
        # attention-matched point landmark, minus its observed range along its
        # (constant, odom-world-frame) bearing, confidence-weighted across tokens.
        # Reads only obs-derived quantities + the known map -> RTSG stays zero;
        # part of the exported graph. bearing of token i = centre of bins [4i,4i+4).
        _bw = 2.0 * math.pi / N_BINS
        _brg = torch.tensor([-math.pi + (4 * i + 2.0) * _bw for i in range(n_tok)])
        self.register_buffer("tok_dir", torch.stack([_brg.cos(), _brg.sin()], dim=-1), persistent=False)  # (n_tok,2)
        self.register_buffer("room_m", torch.tensor([COURSE_LEN_X, COURSE_WID_Y]), persistent=False)

    def forward(self, tok, tok_rng, tok_edge, tok_cone_prob, goal_xy, cone_xy):
        # tok: (B, tok_ch, n_tok)  tok_rng/tok_edge/tok_cone_prob: (B, n_tok)  goal_xy: (B, 2)  cone_xy: (B, 28)
        B = tok.shape[0]
        qin = torch.cat([tok.transpose(1, 2), tok_rng.unsqueeze(-1), tok_edge.unsqueeze(-1),
                        tok_cone_prob.unsqueeze(-1)], dim=-1)             # (B, n_tok, tok_ch+3)
        q = self.q(qin)                                          # (B, n_tok, d)
        # landmarks in room coords: 14 cones + goal + 4 corners as 4-vecs with a
        # zero normal, then the 4 wall segments (real midpoint + inward normal).
        pts = torch.cat([cone_xy.reshape(B, -1, 2), goal_xy.unsqueeze(1),
                         self.corners.to(tok.dtype).unsqueeze(0).expand(B, -1, -1)], dim=1)  # (B,19,2)
        pts4 = F.pad(pts, (0, 2))                                # (B,19,4)  normal = 0
        walls4 = self.walls.to(tok.dtype).unsqueeze(0).expand(B, -1, -1)       # (B,4,4)
        L = self.land(torch.cat([pts4, walls4], dim=1))          # (B, 23, d)
        k, v = self.k(L), self.v(L)
        n_tok, n_l = q.shape[1], L.shape[1]
        qh = q.reshape(B, n_tok, self.h, self.dh).transpose(1, 2)             # (B,H,n_tok,dh)
        kh = k.reshape(B, n_l,  self.h, self.dh).transpose(1, 2)
        vh = v.reshape(B, n_l,  self.h, self.dh).transpose(1, 2)
        att = torch.softmax((qh @ kh.transpose(-1, -2)) * self.scale, dim=-1)  # (B,H,n_tok,n_l)
        ctx = (att @ vh).transpose(1, 2).reshape(B, n_tok, self.d)            # (B,n_tok,d)

        # (Change 34) explicit geometric position readout -- see __init__. Point
        # landmarks are indices 0:19 of L (14 cones + goal + 4 corners); walls 19:23.
        att_pts = att[..., :19].mean(dim=1)                      # (B, n_tok, 19) avg over heads
        w_pts = att_pts.sum(dim=-1, keepdim=True).clamp_min(1e-6)   # attention mass on points vs walls
        matched = (att_pts / w_pts) @ pts                        # (B, n_tok, 2) matched landmark, norm coords
        rng_m = (tok_rng * BEAM_MAX_M).unsqueeze(-1)             # (B, n_tok, 1)
        pos_tok = (matched * self.room_m.to(tok.dtype)           # matched landmark, metres
                   - rng_m * self.tok_dir.to(tok.dtype))         # minus range along the token's bearing
        conf = (w_pts.squeeze(-1) * att_pts.max(dim=-1).values   # point-mass x peakiness
                * (tok_rng < 0.98).to(tok.dtype))                # only tokens with a real echo
        conf = conf / conf.sum(dim=-1, keepdim=True).clamp_min(1e-6)   # (B, n_tok)
        pos_est = (conf.unsqueeze(-1) * pos_tok).sum(dim=1) / self.room_m.to(tok.dtype)   # (B,2) norm coords
        pos_est = pos_est.clamp(-1.0, 2.0)
        return torch.cat([self.out_ln(ctx.mean(dim=1)), pos_est], dim=-1)     # (B, d+2)


class RecurrentActorCritic(nn.Module):
    def __init__(self, hidden: int = 256):
        super().__init__()
        self.hidden = hidden
        self.scan_enc = ScanEncoder(96)
        self.land_attn = LandmarkAttn()
        self.prop_enc = _mlp([PROP_DIM, 128, 96])
        self.fuse = _mlp([96 + 96 + ATT_OUT, hidden, hidden])
        self.gru = nn.GRU(hidden, hidden, num_layers=GRU_LAYERS, batch_first=False)
        self.res_ln = nn.LayerNorm(hidden)
        self.ln = nn.LayerNorm(hidden)
        self.pi = _mlp([hidden, hidden, ACT_DIM])
        self.vf = _mlp([hidden, hidden, 1])
        # PRIVILEGED aux head -- room<->odom transform: TRANSLATION (dx,dy) +
        # heading mod-PI (cos 2*dyaw, sin 2*dyaw, Change 21) + a SIGN bit
        # (Change 22 / R18f). R18d/e showed locH (mod-PI) genuinely holds
        # post-cur-0.5 (unlike raw heading, which always collapsed), but
        # `success` never followed and more entropy didn't help -- consistent
        # with the policy resolving the residual 2-way axis-end ambiguity
        # WRONG about half the time (mod-PI only fixes the AXIS, not which end
        # is forward). Outsourcing that disambiguation to an explicit BINARY
        # classifier (discrete, not an ambiguous continuous regression) instead
        # of leaving it to be inferred implicitly by the policy gradient.
        # Index 4 = fwd_logit, trained with BCE against cos(dyaw) >= 0.
        # TRAINING ONLY, never in ActorOnnx / export -> RTSG = ZERO.
        self.aux = _mlp([hidden, hidden, hidden, 5])
        # (Change 27) route the localisation head's OWN estimate back into the
        # policy within the same timestep. `self.aux` stops being a discarded
        # privileged diagnostic: its computation (from z2 <- z <- encode(obs))
        # is 100% non-privileged, so its output is injected into the latent the
        # policy/value heads read, AND it is kept in the ONNX export -- exactly
        # the conecls (Ch25) precedent. Only the LOSS TARGET (ppo.py b_pose)
        # stays privileged/training-only. See docs/iteration-history.md, Change 27.
        self.loc_proj = nn.Linear(5, hidden)
        self.ln2 = nn.LayerNorm(hidden)
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.5))

    def encode(self, obs):
        """obs: (..., OBS_DIM) -> (latent z: (..., hidden), cone_logit: (..., N_BINS//4)).
        cone_logit is the LEARNED wall/cone classifier's output (Change 25) --
        real, exported, part of every forward pass; only its loss target
        (ppo.py) is privileged."""
        lead = obs.shape[:-1]
        prop = obs[..., :PROP_DIM]
        scan = obs[..., PROP_DIM:]
        scan_pooled, tok, tok_rng, tok_edge, cone_logit = self.scan_enc(scan)  # tok: (prod(lead), 64, n_tok)
        cone_prob = torch.sigmoid(cone_logit)
        lm = self.land_attn(tok, tok_rng, tok_edge, cone_prob,
                            obs[..., GOAL_SLC].reshape(-1, 2),
                            obs[..., CONE_SLC].reshape(-1, 28)).reshape(*lead, ATT_OUT)
        z = self.fuse(torch.cat([scan_pooled, self.prop_enc(prop), lm], dim=-1))
        return z, cone_logit.reshape(*lead, -1)

    # -- sequence forward (training) -- obs: (T, B, OBS_DIM), h0: (L, B, H) -- #
    #    dones: (T, B) optional. The GRU runs unbroken between episode boundaries;
    #    at a boundary the finishing env's hidden column is zeroed (next episode
    #    starts blank, same as at inference).
    def forward(self, obs, h0, dones=None):
        z, cone_logit = self.encode(obs)
        if dones is None or not bool(torch.any(dones)):
            g, hn = self.gru(z, h0)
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
            g = torch.cat(outs, 0)
            hn = h
        z2 = self.ln(self.res_ln(g + z))
        loc = self.aux(z2)                                  # (Ch27) 5-dim pose/heading estimate
        z3 = self.ln2(z2 + self.loc_proj(torch.tanh(loc)))  # inject the estimate back into the latent
        mean = torch.tanh(self.pi(z3))
        value = self.vf(z3).squeeze(-1)
        return mean, value, loc, cone_logit, hn

    def dist(self, mean):
        std = torch.exp(self.log_std).clamp(1e-3, 2.0)
        return torch.distributions.Normal(mean, std)

    @torch.no_grad()
    def act(self, obs, h, deterministic: bool = False):
        mean, value, _aux, _cone_logit, hn = self.forward(obs.unsqueeze(0), h)
        mean, value = mean.squeeze(0), value.squeeze(0)
        if deterministic:
            return mean, None, value, hn
        d = self.dist(mean)
        a = d.sample()
        return a, d.log_prob(a).sum(-1), value, hn

    def initial_state(self, batch: int, device="cpu"):
        return torch.zeros(GRU_LAYERS, batch, self.hidden, device=device)


class ActorOnnx(nn.Module):
    """Deterministic streaming actor for export: (obs, h) -> (action, h_next).
    Calls ac.encode() directly so sim and exported policy run the SAME encoder
    (scan conv + LEARNED wall/cone classifier (Ch25) + landmark cross-attention
    + prop MLP + fuse) -- RTSG stays zero. The privileged aux head (room<->odom
    transform) is never referenced here; the wall/cone classifier IS part of
    this graph (it only reads the scan -- exporting it is exactly the point)."""

    def __init__(self, ac: RecurrentActorCritic):
        super().__init__()
        self.ac = ac

    def forward(self, obs, h):                 # obs: (1, OBS_DIM)  h: (L, 1, H)
        z, _cone_logit = self.ac.encode(obs)
        z = z.unsqueeze(0)                     # (1, 1, H)
        g, hn = self.ac.gru(z, h)
        z2 = self.ac.ln(self.ac.res_ln(g + z)).squeeze(0)
        loc = self.ac.aux(z2)                                       # (Ch27) same non-privileged loc estimate
        z3 = self.ac.ln2(z2 + self.ac.loc_proj(torch.tanh(loc)))    # ... injected exactly as in forward()
        # (Change 40) `loc` = the 5-dim room<->odom transform estimate. Exported as
        # an output so the shared src/robot/navigator can plan from the net's pose.
        # It reads only obs (non-privileged), same as `action` -> RTSG stays zero.
        return torch.tanh(self.ac.pi(z3)), hn, loc
