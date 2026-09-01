"""
world2d.py  --  a fast, faithful 2-D simulator of the exact robot + course, with
                a deep pile of per-episode + per-step randomisation so the RL
                policy learns to navigate off the *course geometry alone* and be
                robust to a messy real room and a wobbly cheap robot.

Modelled here (mirrors the depth of the old lekiwi_isaacsim mdp/events.py pass):

  DYNAMICS (per episode, some drifting within it)
    wheel-base, motor gain, first-order motor lag, constant heading veer,
    wheel-ground slip, control-rate jitter, occasional latency spike,
    battery sag drifting the motor gain down over the episode

  COURSE (fresh every episode)
    each obstacle: position jitter, yaw jitter, +/-20% size jitter
    CLUTTER: 4-14 extra random boxes scattered in the arena margins (and
    sometimes one mean one near the route) -- random pose / size / yaw

  SENSOR (per episode + per step)
    per-episode mount bias: bearing offset, range offset (assembly tolerance)
    per-step: range noise, dropout, speed-scaled angular jitter, range
    quantisation, "freeze" glitch (repeat the last reading), phantom near
    reading (ringing / multipath), and -- by what the beam hit -- extra
    dropout off a dark board (lidar) / a tilted board (sonar specular) / the
    foam (sonar absorption)

Units: metres, seconds, radians. Robot frame: +x forward, +y left.
Everything is a plain float -> ~1e5 steps/s on a laptop CPU.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

import numpy as np

COURSE = [
    ("box",   0.60, 0.00, 0.0,  (0.20, 0.20)),
    ("foam",  1.20, 0.30, 0.0,  (0.25, 0.12)),
    ("board", 1.60, -0.25, 35.0, (0.25, 0.02)),
]
START_XY = (-0.90, 0.0)
FINISH_X = 0.95
ARENA_HALF = 1.0
ROBOT_RADIUS = 0.12

V_MAX = 0.30
W_MAX = 2.2
BEAM_MAX_M = 3.5
LIDAR_BEAM_HALFWIDTH_DEG = 0.5
SONAR_BEAM_HALFWIDTH_DEG = 15.0


@dataclass
class Dynamics:
    wheel_base: float = 0.15
    motor_gain: float = 1.0
    motor_tau: float = 0.12
    heading_bias: float = 0.0          # rad/s constant veer
    friction_slip: float = 0.0         # fraction of commanded turn lost
    ctrl_hz: float = 50.0
    ctrl_hz_jitter: float = 0.0        # +/- fraction on dt each step
    act_delay_steps: int = 1
    latency_spike_prob: float = 0.0    # P(this step's dt is 2-4x)
    gain_sag: float = 0.0              # motor_gain *= (1 - gain_sag * t/T) over the episode


@dataclass
class SensorModel:
    kind: str = "lidar"
    sweep_dps: float = 450.0
    # per-episode mount tolerance
    bearing_bias_deg: float = 0.0
    range_bias_m: float = 0.0
    # per-step
    range_noise_m: float = 0.0
    range_quant_m: float = 0.0
    dropout: float = 0.0
    jitter_still_deg: float = 0.15
    jitter_moving_deg: float = 1.5
    jitter_v_ref: float = 0.2
    freeze_prob: float = 0.0
    phantom_prob: float = 0.0
    phantom_cm: tuple = (4.0, 12.0)
    # by what the beam hit
    specular_dropout: float = 0.0
    absorb_dropout: float = 0.0
    dark_dropout: float = 0.0


@dataclass
class World:
    dyn: Dynamics = field(default_factory=Dynamics)
    sen: SensorModel = field(default_factory=SensorModel)
    rng: random.Random = field(default_factory=random.Random)
    course_jitter_m: float = 0.0
    course_yaw_jitter_deg: float = 0.0
    course_size_jitter: float = 0.0        # fractional
    n_clutter: int = 0
    ep_len_s: float = 40.0

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0
    bearing_deg: float = 0.0
    t: float = 0.0
    _last_reading: tuple = (0.0, BEAM_MAX_M * 100.0)
    _last_hit_name: str = ""
    # obstacle arrays (filled at reset): centre, cos/sin(-yaw), half-extents, is_scored
    _ocx: object = None
    _ocy: object = None
    _oc: object = None
    _os: object = None
    _ohx: object = None
    _ohy: object = None
    _score: object = None
    _names: list = field(default_factory=list)

    # -- setup ------------------------------------------------------------ #
    def reset(self) -> None:
        r = self.rng
        self.x = START_XY[0] + r.uniform(-0.03, 0.03)
        self.y = START_XY[1] + r.uniform(-0.03, 0.03)
        self.yaw = math.radians(r.uniform(-3.0, 3.0))
        self.v = self.w = 0.0
        self.bearing_deg = r.uniform(-180.0, 180.0)
        self.t = 0.0
        self._last_reading = (0.0, BEAM_MAX_M * 100.0)

        cx, cy, yaw, hx, hy, scored, names = [], [], [], [], [], [], []
        for name, ahead, left, yaw_deg, (sx, sy) in COURSE:
            fs = 1.0 + r.uniform(-self.course_size_jitter, self.course_size_jitter)
            cx.append(START_XY[0] + ahead + r.uniform(-self.course_jitter_m, self.course_jitter_m))
            cy.append(left + r.uniform(-self.course_jitter_m, self.course_jitter_m))
            yaw.append(math.radians(yaw_deg + r.uniform(-self.course_yaw_jitter_deg,
                                                        self.course_yaw_jitter_deg)))
            hx.append(sx * fs / 2); hy.append(sy * fs / 2); scored.append(True); names.append(name)
        for i in range(self.n_clutter):
            if i == 0 and r.random() < 0.25:
                px, py = r.uniform(0.0, 1.4), r.uniform(-0.6, 0.6)
            else:
                px, py = r.uniform(-1.2, 1.8), r.uniform(-1.4, 1.4)
                e = r.choice(("n", "s", "e", "w"))
                if e == "n": py = ARENA_HALF - r.uniform(0.0, 0.25)
                elif e == "s": py = -ARENA_HALF + r.uniform(0.0, 0.25)
                elif e == "e": px = 1.05 + r.uniform(0.0, 0.6)
                else: px = -1.05 - r.uniform(0.0, 0.6)
            cx.append(px); cy.append(py); yaw.append(r.uniform(-math.pi, math.pi))
            hx.append(r.uniform(0.025, 0.18)); hy.append(r.uniform(0.025, 0.18))
            scored.append(False); names.append("clutter")

        self._ocx = np.array(cx); self._ocy = np.array(cy)
        y = -np.array(yaw)
        self._oc = np.cos(y); self._os = np.sin(y)
        self._ohx = np.array(hx); self._ohy = np.array(hy)
        self._score = np.array(scored, bool)
        self._names = names
        self._d = self._dists()

    # -- step ------------------------------------------------------------ #
    def step(self, v_cmd: float, w_cmd: float) -> None:
        d = self.dyn
        dt = 1.0 / d.ctrl_hz
        if d.ctrl_hz_jitter:
            dt *= 1.0 + self.rng.uniform(-d.ctrl_hz_jitter, d.ctrl_hz_jitter)
        if self.rng.random() < d.latency_spike_prob:
            dt *= self.rng.uniform(2.0, 4.0)
        gain = d.motor_gain * (1.0 - d.gain_sag * min(self.t / self.ep_len_s, 1.0))
        v_tgt = max(0.0, min(V_MAX, v_cmd)) * gain
        w_tgt = max(-W_MAX, min(W_MAX, w_cmd)) * gain * (1.0 - d.friction_slip)
        a = dt / max(d.motor_tau, 1e-3)
        self.v += a * (v_tgt - self.v)
        self.w += a * (w_tgt - self.w)
        yaw = self.yaw + (self.w + d.heading_bias) * dt
        self.x += self.v * math.cos(yaw) * dt
        self.y += self.v * math.sin(yaw) * dt
        self.yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
        self.t += dt
        self.bearing_deg = (self.bearing_deg + self.sen.sweep_dps * dt + 180.0) % 360.0 - 180.0
        self._d = self._dists()                    # cache: min_clearance_m / collided reuse it

    # -- range beam --------------------------------------------------- #
    def beam_reading(self) -> tuple[float, float]:
        s = self.sen
        if s.freeze_prob and self.rng.random() < s.freeze_prob:
            return self._last_reading
        speed_frac = min(abs(self.v) / max(s.jitter_v_ref, 1e-3), 1.5)
        jit = s.jitter_still_deg + (s.jitter_moving_deg - s.jitter_still_deg) * speed_frac
        bearing = self.bearing_deg + s.bearing_bias_deg + _g(self.rng, jit)
        half = LIDAR_BEAM_HALFWIDTH_DEG if s.kind == "lidar" else SONAR_BEAM_HALFWIDTH_DEG
        rng_m = self._cast_cone(bearing, half)
        hit = self._last_hit_name
        if s.kind == "lidar" and hit == "board" and self.rng.random() < s.dark_dropout:
            rng_m = BEAM_MAX_M
        if s.kind == "sonar":
            if hit == "board" and self.rng.random() < s.specular_dropout:
                rng_m = BEAM_MAX_M
            if hit == "foam" and self.rng.random() < s.absorb_dropout:
                rng_m = BEAM_MAX_M
        if self.rng.random() < s.dropout:
            rng_m = BEAM_MAX_M
        if rng_m < BEAM_MAX_M:
            rng_m = max(0.02, rng_m + s.range_bias_m + _g(self.rng, s.range_noise_m))
            if s.range_quant_m:
                rng_m = round(rng_m / s.range_quant_m) * s.range_quant_m
        elif self.rng.random() < s.phantom_prob:                 # ringing / multipath ghost
            rng_m = self.rng.uniform(*s.phantom_cm) / 100.0
        out = (bearing, min(rng_m, BEAM_MAX_M) * 100.0)
        self._last_reading = out
        return out

    def _cast_cone(self, bearing_deg: float, half_deg: float) -> float:
        """Vectorised ray-vs-all-boxes for a few sub-rays across the cone."""
        offs = (0.0,) if half_deg <= 1.0 else (-half_deg, 0.0, half_deg)
        best = BEAM_MAX_M
        self._last_hit_name = ""
        for off in offs:
            ang = self.yaw + math.radians(bearing_deg + off)
            dx, dy = math.cos(ang), math.sin(ang)
            # ray origin + dir in each box frame (vectorised over boxes)
            lx, ly = self.x - self._ocx, self.y - self._ocy
            rx = lx * self._oc - ly * self._os
            ry = lx * self._os + ly * self._oc
            rdx = dx * self._oc - dy * self._os
            rdy = dx * self._os + dy * self._oc
            with np.errstate(divide="ignore", invalid="ignore"):
                tx1 = (-self._ohx - rx) / rdx
                tx2 = (self._ohx - rx) / rdx
                ty1 = (-self._ohy - ry) / rdy
                ty2 = (self._ohy - ry) / rdy
            tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
            tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
            hit = np.where((tmax >= np.maximum(tmin, 0.0)) & (tmin < BEAM_MAX_M),
                           np.where(tmin > 0, tmin, tmax), np.inf)
            j = int(np.argmin(hit))
            if hit[j] < best:
                best, self._last_hit_name = float(hit[j]), self._names[j]
            wall = _ray_arena(self.x, self.y, dx, dy, ARENA_HALF)
            if wall is not None and wall < best:
                best, self._last_hit_name = wall, "wall"
        return best

    # -- outcomes ---------------------------------------------------- #
    def _dists(self):
        lx, ly = self.x - self._ocx, self.y - self._ocy
        rx = np.abs(lx * self._oc - ly * self._os)
        ry = np.abs(lx * self._os + ly * self._oc)
        qx = np.maximum(rx - self._ohx, 0.0)
        qy = np.maximum(ry - self._ohy, 0.0)
        inside = np.minimum(np.maximum(rx - self._ohx, ry - self._ohy), 0.0)
        return np.hypot(qx, qy) + inside - ROBOT_RADIUS

    def min_clearance_m(self) -> float:
        d = self._d[self._score]
        return float(max(d.min(), 0.0)) if d.size else BEAM_MAX_M

    def collided(self) -> bool:
        return (float(self._d.min()) <= 0.0 or abs(self.y) > ARENA_HALF
                or self.x < -ARENA_HALF - 0.1)

    def finished(self) -> bool:
        return self.x >= FINISH_X


# --------------------------------------------------------------------------- #
def _g(rng: random.Random, sigma: float) -> float:
    return rng.gauss(0.0, sigma) if sigma and sigma > 0 else 0.0


def _ray_box(px, py, dx, dy, cx, cy, cyaw, sx, sy):
    c, s = math.cos(-cyaw), math.sin(-cyaw)
    lx, ly = px - cx, py - cy
    rx, ry = lx * c - ly * s, lx * s + ly * c
    rdx, rdy = dx * c - dy * s, dx * s + dy * c
    hx, hy = sx / 2, sy / 2
    tmin, tmax = -1e9, 1e9
    for o, dd, h in ((rx, rdx, hx), (ry, rdy, hy)):
        if abs(dd) < 1e-9:
            if o < -h or o > h:
                return None
        else:
            t1, t2 = (-h - o) / dd, (h - o) / dd
            if t1 > t2:
                t1, t2 = t2, t1
            tmin, tmax = max(tmin, t1), min(tmax, t2)
            if tmin > tmax:
                return None
    return tmin if tmin > 0 else (tmax if tmax > 0 else None)


def _ray_arena(px, py, dx, dy, half):
    best = None
    for o, dd, lim in ((px, dx, half), (py, dy, half)):
        for sgn in (-1, 1):
            if abs(dd) < 1e-9:
                continue
            t = (sgn * lim - o) / dd
            if t > 0 and (best is None or t < best):
                best = t
    return best


def _point_box_dist(px, py, cx, cy, cyaw, sx, sy):
    c, s = math.cos(-cyaw), math.sin(-cyaw)
    lx, ly = px - cx, py - cy
    rx, ry = lx * c - ly * s, lx * s + ly * c
    qx, qy = max(abs(rx) - sx / 2, 0.0), max(abs(ry) - sy / 2, 0.0)
    inside = min(max(abs(rx) - sx / 2, abs(ry) - sy / 2), 0.0)
    return math.hypot(qx, qy) + inside
