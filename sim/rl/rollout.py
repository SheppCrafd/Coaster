"""
rollout.py  --  run a trained policy through the real AvoidEnv, one episode at a
time, and hand back render-ready geometry + per-step state.

Shared by  view2d.py  (pygame desktop)  and  view_web.py  (browser trace).

Nothing here re-simulates or approximates: it drives the exact same
env.AvoidEnv / world2d.World the policy trained on, deterministic actions, and
reads the beam straight out of the observation the policy actually saw (so the
drawn ray is the jittered reading the net acted on, not a fresh cast).
"""

from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))

import numpy as np                      # noqa: E402
import torch                            # noqa: E402

from net import RecurrentActorCritic    # noqa: E402
from env import AvoidEnv                 # noqa: E402
from world2d import BEAM_MAX_M, ROBOT_RADIUS, ROBOT_HALF_L, ROBOT_HALF_W   # noqa: E402


# --------------------------------------------------------------------------- #
def load_policy(path: str):
    """-> (actor in eval mode, normalised sensor 'lidar'|'sonar')."""
    ck = torch.load(path, map_location="cpu", weights_only=True)
    sensor = ck.get("sensor", "lidar")
    sensor = "sonar" if sensor in ("sonar", "ultrasonic") else "lidar"
    ac = RecurrentActorCritic(ck["hidden"])
    ac.load_state_dict(ck["state_dict"])
    ac.eval()
    return ac, sensor


def _clutter_polys(w) -> list[list[list[float]]]:
    """clutter boxes as 4 world-space corners each (box yaw recovered from _bc/_bs)."""
    out: list[list[list[float]]] = []
    if w._bhx is None or np.asarray(w._bhx).size == 0:
        return out
    for cx, cy, c, s, hx, hy in zip(w._bcx, w._bcy, w._bc, w._bs, w._bhx, w._bhy):
        yaw = -math.atan2(s, c)                     # _bc = cos(-yaw), _bs = sin(-yaw)
        ca, sa = math.cos(yaw), math.sin(yaw)
        poly = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            lx, ly = sx * hx, sy * hy
            poly.append([float(cx + lx * ca - ly * sa), float(cy + lx * sa + ly * ca)])
        out.append(poly)
    return out


def scene(env: AvoidEnv) -> dict:
    """Per-episode geometry + the domain-randomisation draw actually in force."""
    w = env.world
    xmin, xmax, ymin, ymax = w.bounds
    return {
        # everything float()-coerced: course_generator draws from numpy's default_rng,
        # so layout.length_m / width_m are np.float64 -- pygame.draw rejects those as coords
        "bounds": [float(xmin), float(xmax), float(ymin), float(ymax)],
        # physical walls sit a setback gap OUTSIDE the taped rectangle -> beams
        # legitimately read past the tape line to the real wall
        "walls": {k: (None if v is None else round(float(v), 3))
                  for k, v in (w.wall_setback or {}).items()},
        "goal": [float(w.goal_x), float(w.goal_y), float(w.goal_r)],
        "cones": [[float(x), float(y), float(r)]
                  for x, y, r in zip(w._ccx, w._ccy, w._cr)],
        "clutter": _clutter_polys(w),
        "clutter_tall": [bool(b[6]) for b in (w._boxes_s or [])],
        "sensor": "ultrasonic" if env.sensor == "sonar" else "lidar",
        "robot_radius": ROBOT_RADIUS,
        "robot_half_l": ROBOT_HALF_L,
        "robot_half_w": ROBOT_HALF_W,
        "scan_fwd_m": round(w.sen.fwd_offset_m, 4),
        "scan_arm_m": round(w.sen.arm_m, 4),
        "beam_max_m": BEAM_MAX_M,
        "max_range_m": round(w.sen.max_range_m, 2),
        "hold_req": env._hold_req,
        "curriculum": env._cur_progress,
        "dr": {
            "ctrl_hz": round(w.dyn.ctrl_hz, 1),
            "motor_gain": round(w.dyn.motor_gain, 3),
            "motor_tau_s": round(w.dyn.motor_tau, 3),
            "heading_bias_dps": round(math.degrees(w.dyn.heading_bias), 2),
            "friction_slip": round(w.dyn.friction_slip, 3),
            "motor_deadband": round(w.dyn.motor_deadband, 3),
            "turn_scrub": round(w.dyn.turn_scrub, 3),
            "act_delay_steps": int(w.dyn.act_delay_steps),
            "gain_sag": round(w.dyn.gain_sag, 3),
            "beam_half_deg": round(w.sen.beam_half_deg, 2),
            "range_noise_m": round(w.sen.range_noise_m, 4),
            "range_bias_m": round(w.sen.range_bias_m, 4),
            "dropout": round(w.sen.dropout, 3),
            "n_clutter": int(w.n_clutter),
        },
    }


def episode(ac, sensor: str, seed: int, course: str = "hero",
            pinned: bool = False, curriculum: float = 1.0,
            max_steps: int = 4000) -> tuple[dict, list[dict], str, float]:
    """Play one deterministic episode. -> (scene, frames, outcome, total_return)."""
    env = AvoidEnv(sensor, pinned=pinned, seed=seed, course_mode=course)
    if curriculum < 1.0:
        env.set_curriculum(curriculum)
    obs, _ = env.reset()
    h = ac.initial_state(1)
    sc = scene(env)

    frames: list[dict] = []
    ret = 0.0
    outcome = "?"
    while True:
        obs, h, fr, ret, done, oc = step_frame(env, ac, h, obs, ret)
        frames.append(fr)
        if done:
            outcome = oc or "?"
            break
        if len(frames) >= max_steps:
            break
    return sc, frames, outcome, ret


def step_frame(env, ac, h, obs, ret: float):
    """One deterministic policy step, with a render-ready frame for the pose/beam
    the net just acted on. -> (next_obs, h, frame, ret, done, outcome). Shared by
    episode() and the live viewers so they can't drift apart."""
    with torch.no_grad():
        mean, _, val, h = ac.act(
            torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0), h, deterministic=True)
    act = mean.squeeze(0).numpy()
    w = env.world
    b_ang = w.yaw + math.radians(float(obs[0]) * 180.0)         # world-frame ray angle
    b_rng = float(obs[1]) * BEAM_MAX_M
    b_valid = bool(obs[2] > 0.5)
    # clean geometric range along that same bearing -- where the beam SHOULD have
    # landed. Diverges from beam_rng exactly where a reading dropped or misread.
    _bd = float(obs[0]) * 180.0
    _sx, _sy = w._scan_origin(_bd)                              # true-frame scan origin
    truth_rng = min(float(w._cast_cone(_sx, _sy, _bd, w.sen.beam_half_deg)), BEAM_MAX_M)
    fr = {
        "t": round(w.t, 3),
        "x": round(w.x, 4), "y": round(w.y, 4), "yaw": round(w.yaw, 4),
        "ox": round(w.ox, 4), "oy": round(w.oy, 4), "oyaw": round(w.oyaw, 4),
        "v": round(w.v, 4), "w": round(w.w, 4),
        "scan": [round(float(_sx), 4), round(float(_sy), 4)],
        "beam_ang": round(b_ang, 4), "beam_rng": round(b_rng, 3), "beam_valid": b_valid,
        "truth_rng": round(truth_rng, 3),
        # the policy's rolling obstacle cloud, corrected into the TRUE frame so the
        # dots sit on the real walls/cones (net still sees the odom-frame version)
        "cloud": [[round(float(px), 3), round(float(py), 3)] for px, py in w.cloud_world(env._cloud)],
        "hit": [round(float(_sx) + b_rng * math.cos(b_ang), 4),
                round(float(_sy) + b_rng * math.sin(b_ang), 4)],
        "cmd_v": round(float(act[0]), 4), "cmd_w": round(float(act[1]), 4),
        "value": round(float(val.item()), 3),
        "clear_cm": round(w.min_clearance_m() * 100.0, 1),
        "hold": int(w.hold_steps),
        "reward": 0.0, "ret": 0.0,
    }
    obs, r, term, trunc, info = env.step(act)
    ret += float(r)
    fr["reward"] = round(float(r), 4)
    fr["ret"] = round(ret, 3)
    return obs, h, fr, ret, (term or trunc), info.get("outcome")
