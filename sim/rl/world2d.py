"""
world2d.py  --  a fast, faithful 2-D simulator of the exact robot + course.

The course, the reward, the success/fail rules and the randomised spawn are a
straight port of the original lekiwi_isaacsim cone-nav task:

  * course        sim/course_generator.py  (the SAME pure-numpy generator) --
                  a footprint, 14 identical cones scattered + rejection-sampled +
                  flood-fill-validated as reachable, a FIXED goal disc at the far
                  +x end, centred laterally.  build_hero_course() is the 12x20 ft
                  physical build; generate_course(seed) is the training seed space.
  * spawn         anywhere in the open area, any heading -- layout.spawn_* , which
                  the generator randomises per seed and validates clear of every
                  cone and the goal.
  * outcomes      cone contact = fail, driving out of the footprint = fail, whole
                  robot footprint inside the goal disc and HELD = success, else
                  time out at 30 s.

On top of that sits the deep per-episode + per-step randomisation (mapped in
env.py from sim/domain_randomization.py) so the policy learns to navigate off the
course geometry alone and survive a messy room and a wobbly cheap robot:
dynamics (wheel-base, motor gain + lag, heading veer, slip, control-rate jitter,
latency spikes, battery sag), sensor (mount bias, range noise, dropout,
speed-scaled angular jitter, quantisation, freeze glitch, phantom near reading,
sonar specular dropout off the slanted cones, faint lidar dropout), plus a
handful of background clutter boxes around the course footprint.

Units: metres, seconds, radians. Robot frame: +x forward, +y left.
"""

from __future__ import annotations

import math
import random
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))    # sim/
from course_generator import (                                   # noqa: E402
    CourseGeneratorCfg, CourseLayout, generate_course,
    TRAIN_SEED_UPPER, TOTAL_SEEDS,
)
from render_course_map import build_hero_course                  # noqa: E402

V_MAX = 0.30
W_MAX = 2.2
BEAM_MAX_M = 3.5
LIDAR_BEAM_HALFWIDTH_DEG = 0.5
SONAR_BEAM_HALFWIDTH_DEG = 15.0

ROBOT_RADIUS = 0.16          # == course_generator.CourseGeneratorCfg.robot_radius_m
EP_LEN_S = 30.0              # == original env_cfg_base.episode_length_s
HOLD_S = 0.5                # == original 15 steps @ 30 Hz  (success must be *held*)
OOB_MARGIN_M = 0.10          # == original terminations.out_of_bounds default


# ---- DR-facing config (unchanged shape -- env.py maps DR onto these) --------- #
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
    gain_sag: float = 0.0             # motor_gain *= (1 - gain_sag * t/T) over the episode


@dataclass
class SensorModel:
    kind: str = "lidar"
    sweep_dps: float = 450.0
    sweep_wobble: float = 0.0         # sonar: fractional rev-to-rev period jitter of the CR servo
    beam_half_deg: float = 0.5        # lidar pencil vs sonar cone half-angle (sonar: randomised per episode)
    bearing_bias_deg: float = 0.0     # per-episode mount tolerance
    bearing_read_err_deg: float = 0.0 # per-step angle-read error (sonar: AS5600 + slip-ring + latency)
    range_bias_m: float = 0.0
    range_scale: float = 1.0          # sonar: speed-of-sound vs room temperature
    range_noise_m: float = 0.0        # per-step
    range_quant_m: float = 0.0
    dropout: float = 0.0
    ring_min_cm: float = 0.0          # sonar: transducer ringing / dead-zone floor -- readings below this are unreliable
    jitter_still_deg: float = 0.15
    jitter_moving_deg: float = 1.5
    jitter_v_ref: float = 0.2
    freeze_prob: float = 0.0
    phantom_prob: float = 0.0         # P(multipath ghost): no-echo -> fake near reading, or a VALID return reads long
    phantom_cm: tuple = (4.0, 12.0)
    phantom_long: tuple = (1.3, 2.2)  # sonar multipath "reads long": valid range * uniform(*phantom_long)
    misread_prob: float = 0.0         # P(a VALID return reads falsely CLOSE off a reflection) -- lekiwi apply_lidar_misreads
    misread_frac: tuple = (0.1, 0.6)  # ghost range = true range * uniform(*misread_frac)
    specular_dropout: float = 0.0     # sonar: echo glances off a slanted cone
    absorb_dropout: float = 0.0       # kept for API compat (no soft targets on this course)
    dark_dropout: float = 0.0         # lidar: faint dropout off a cone
    omega_shake: float = 0.15         # rad/s -> m/s equivalence when folding spin into the vibration metric


# --------------------------------------------------------------------------- #
def pick_seed(rng: random.Random, mode: str) -> int:
    """training -> [0, TRAIN_SEED_UPPER); heldout -> [TRAIN_SEED_UPPER, TOTAL_SEEDS)."""
    if mode == "heldout":
        return rng.randrange(TRAIN_SEED_UPPER, TOTAL_SEEDS)
    return rng.randrange(0, TRAIN_SEED_UPPER)


_HERO: CourseLayout | None = None


def hero_layout() -> CourseLayout:
    """The one 12x20 ft physical build -- cached (the seed search is not free)."""
    global _HERO
    if _HERO is None:
        _HERO, _ = build_hero_course()
    return _HERO


@dataclass
class World:
    dyn: Dynamics = field(default_factory=Dynamics)
    sen: SensorModel = field(default_factory=SensorModel)
    rng: random.Random = field(default_factory=random.Random)
    # course selection
    course_mode: str = "random"                 # "random" | "heldout" | "hero"
    course_seed: int | None = None              # explicit seed overrides course_mode
    # setup tolerance + clutter (per episode, from DR)
    spawn_pos_jitter_m: float = 0.03
    spawn_yaw_jitter_deg: float = 3.0
    cone_pos_jitter_m: float = 0.0             # "didn't put the cone back in exactly the same spot"
    n_clutter: int = 0
    ep_len_s: float = EP_LEN_S

    # runtime state
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0
    bearing_deg: float = 0.0
    t: float = 0.0
    hold_steps: int = 0
    _last_reading: tuple = (0.0, BEAM_MAX_M * 100.0)
    _last_hit_name: str = ""
    layout: CourseLayout | None = None
    goal_x: float = 0.0
    goal_y: float = 0.0
    goal_r: float = 0.35
    bounds: tuple = (0.0, 0.0, 0.0, 0.0)        # xmin, xmax, ymin, ymax
    # circle obstacles (cones, scored): centre + radius
    _ccx: object = None
    _ccy: object = None
    _cr: object = None
    # box obstacles (clutter, not scored): centre, cos/sin(-yaw), half-extents
    _bcx: object = None
    _bcy: object = None
    _bc: object = None
    _bs: object = None
    _bhx: object = None
    _bhy: object = None
    _dc: object = None
    _db: object = None

    # -- setup ---------------------------------------------------------- #
    def reset(self) -> None:
        r = self.rng
        if self.course_seed is not None:
            self.layout = generate_course(self.course_seed, CourseGeneratorCfg())
        elif self.course_mode == "hero":
            self.layout = hero_layout()
        else:
            self.layout = generate_course(pick_seed(r, self.course_mode), CourseGeneratorCfg())
        L = self.layout

        self.goal_x, self.goal_y, self.goal_r = L.goal_x, L.goal_y, L.goal_radius_m
        self.bounds = (0.0, L.length_m, 0.0, L.width_m)

        pj, yj = self.spawn_pos_jitter_m, self.spawn_yaw_jitter_deg
        self.x = L.spawn_x + r.uniform(-pj, pj)
        self.y = L.spawn_y + r.uniform(-pj, pj)
        self.yaw = _wrap(L.spawn_heading_rad + math.radians(r.uniform(-yj, yj)))
        self.v = self.w = 0.0
        self.bearing_deg = r.uniform(-180.0, 180.0)
        self.t = 0.0
        self.hold_steps = 0
        self._last_reading = (0.0, BEAM_MAX_M * 100.0)

        cj = self.cone_pos_jitter_m
        self._ccx = np.array([c.x + _g(r, cj) for c in L.cones], float)
        self._ccy = np.array([c.y + _g(r, cj) for c in L.cones], float)
        self._cr = np.array([c.radius for c in L.cones], float)

        bcx, bcy, byaw, bhx, bhy = [], [], [], [], []
        xmin, xmax, ymin, ymax = self.bounds
        for i in range(self.n_clutter):
            if i == 0 and r.random() < 0.25:                       # one mean one just inside
                px = r.uniform(xmin + 0.5, xmax - 1.0)
                py = r.uniform(ymin + 0.3, ymax - 0.3)
            else:                                                  # the rest hug the walls / just outside
                edge = r.choice(("n", "s", "e", "w"))
                if edge == "n":   px, py = r.uniform(xmin, xmax), ymax - r.uniform(-0.4, 0.15)
                elif edge == "s": px, py = r.uniform(xmin, xmax), ymin + r.uniform(-0.4, 0.15)
                elif edge == "e": px, py = xmax + r.uniform(-0.15, 0.5), r.uniform(ymin, ymax)
                else:             px, py = xmin + r.uniform(-0.5, 0.15), r.uniform(ymin, ymax)
            bcx.append(px); bcy.append(py); byaw.append(r.uniform(-math.pi, math.pi))
            bhx.append(r.uniform(0.03, 0.20)); bhy.append(r.uniform(0.03, 0.20))
        self._bcx = np.array(bcx); self._bcy = np.array(bcy)
        by = -np.array(byaw) if byaw else np.array([])
        self._bc = np.cos(by); self._bs = np.sin(by)
        self._bhx = np.array(bhx); self._bhy = np.array(bhy)

        self._dc, self._db = self._dists()

    # -- step --------------------------------------------------------- #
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
        self.yaw = _wrap(yaw)
        self.t += dt
        adv = self.sen.sweep_dps * dt
        if self.sen.sweep_wobble:
            adv *= 1.0 + self.rng.uniform(-self.sen.sweep_wobble, self.sen.sweep_wobble)
        self.bearing_deg = (self.bearing_deg + adv + 180.0) % 360.0 - 180.0
        self._dc, self._db = self._dists()
        self.hold_steps = self.hold_steps + 1 if self.in_goal() else 0

    # -- range beam ------------------------------------------------- #
    def beam_reading(self) -> tuple[float, float]:
        s = self.sen
        if s.freeze_prob and self.rng.random() < s.freeze_prob:
            return self._last_reading
        # vibration metric folds spin into linear speed (lekiwi _pure_math.speed_metric)
        shake = abs(self.v) + s.omega_shake * abs(self.w)
        speed_frac = min(shake / max(s.jitter_v_ref, 1e-3), 1.5)
        jit = s.jitter_still_deg + (s.jitter_moving_deg - s.jitter_still_deg) * speed_frac
        bearing = (self.bearing_deg + s.bearing_bias_deg
                   + _g(self.rng, jit) + _g(self.rng, s.bearing_read_err_deg))
        rng_m = self._cast_cone(bearing, s.beam_half_deg)
        hit = self._last_hit_name
        if s.kind == "lidar" and hit == "cone" and self.rng.random() < s.dark_dropout:
            rng_m = BEAM_MAX_M
        if s.kind == "sonar" and hit == "cone" and self.rng.random() < s.specular_dropout:
            rng_m = BEAM_MAX_M
        if self.rng.random() < s.dropout:
            rng_m = BEAM_MAX_M
        if rng_m < BEAM_MAX_M:
            # multipath off a reflective surface -> a real return reads falsely CLOSE...
            if s.misread_prob and self.rng.random() < s.misread_prob:
                rng_m = max(0.02, rng_m * self.rng.uniform(*s.misread_frac))
            # ...or (sonar) a real return reads LONG off an oblique bounce
            elif s.phantom_prob and self.rng.random() < s.phantom_prob:
                rng_m *= self.rng.uniform(*s.phantom_long)
            rng_m = max(0.02, (rng_m * s.range_scale) + s.range_bias_m
                        + _g(self.rng, s.range_noise_m))
            if s.ring_min_cm and rng_m * 100.0 < s.ring_min_cm:   # transducer dead-zone: unreliable
                rng_m = BEAM_MAX_M if self.rng.random() < 0.5 else s.ring_min_cm / 100.0
            if s.range_quant_m:
                rng_m = round(rng_m / s.range_quant_m) * s.range_quant_m
        elif self.rng.random() < s.phantom_prob:
            rng_m = self.rng.uniform(*s.phantom_cm) / 100.0
        out = (bearing, min(rng_m, BEAM_MAX_M) * 100.0)
        self._last_reading = out
        return out

    def _cast_cone(self, bearing_deg: float, half_deg: float) -> float:
        offs = (0.0,) if half_deg <= 1.0 else (-half_deg, 0.0, half_deg)
        best = BEAM_MAX_M
        self._last_hit_name = ""
        for off in offs:
            ang = self.yaw + math.radians(bearing_deg + off)
            dx, dy = math.cos(ang), math.sin(ang)

            # ray vs all cone circles (vectorised)
            if self._cr.size:
                ox, oy = self.x - self._ccx, self.y - self._ccy
                b = ox * dx + oy * dy
                c = ox * ox + oy * oy - self._cr * self._cr
                disc = b * b - c
                with np.errstate(invalid="ignore"):
                    sq = np.sqrt(np.where(disc >= 0.0, disc, np.nan))
                    t0, t1 = -b - sq, -b + sq
                tcirc = np.where(t0 > 1e-6, t0, np.where(t1 > 1e-6, t1, np.inf))
                tcirc = np.where(disc >= 0.0, tcirc, np.inf)
                j = int(np.argmin(tcirc))
                if tcirc[j] < best:
                    best, self._last_hit_name = float(tcirc[j]), "cone"

            # ray vs all clutter boxes (vectorised, box frame)
            if self._bhx.size:
                lx, ly = self.x - self._bcx, self.y - self._bcy
                rx = lx * self._bc - ly * self._bs
                ry = lx * self._bs + ly * self._bc
                rdx = dx * self._bc - dy * self._bs
                rdy = dx * self._bs + dy * self._bc
                with np.errstate(divide="ignore", invalid="ignore"):
                    tx1 = (-self._bhx - rx) / rdx
                    tx2 = (self._bhx - rx) / rdx
                    ty1 = (-self._bhy - ry) / rdy
                    ty2 = (self._bhy - ry) / rdy
                tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
                tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
                hitb = np.where((tmax >= np.maximum(tmin, 0.0)) & (tmin < BEAM_MAX_M),
                                np.where(tmin > 0, tmin, tmax), np.inf)
                k = int(np.argmin(hitb))
                if hitb[k] < best:
                    best, self._last_hit_name = float(hitb[k]), "clutter"

            wall = _ray_walls(self.x, self.y, dx, dy, self.bounds)
            if wall is not None and wall < best:
                best, self._last_hit_name = wall, "wall"
        return best

    # -- outcomes ------------------------------------------------- #
    def _dists(self):
        """signed footprint clearance to (cones, clutter): <=0 means contact."""
        if self._cr.size:
            dc = np.hypot(self.x - self._ccx, self.y - self._ccy) - self._cr - ROBOT_RADIUS
        else:
            dc = np.array([BEAM_MAX_M])
        if self._bhx.size:
            lx, ly = self.x - self._bcx, self.y - self._bcy
            rx = np.abs(lx * self._bc - ly * self._bs)
            ry = np.abs(lx * self._bs + ly * self._bc)
            qx = np.maximum(rx - self._bhx, 0.0)
            qy = np.maximum(ry - self._bhy, 0.0)
            inside = np.minimum(np.maximum(rx - self._bhx, ry - self._bhy), 0.0)
            db = np.hypot(qx, qy) + inside - ROBOT_RADIUS
        else:
            db = np.array([BEAM_MAX_M])
        return dc, db

    def goal_dist(self) -> float:
        return math.hypot(self.x - self.goal_x, self.y - self.goal_y)

    def in_goal(self) -> bool:
        return self.goal_dist() + ROBOT_RADIUS <= self.goal_r

    def min_clearance_m(self) -> float:
        return float(max(self._dc.min(), 0.0))

    def collided(self) -> bool:
        return float(self._dc.min()) <= 0.0 or float(self._db.min()) <= 0.0

    def out_of_bounds(self) -> bool:
        xmin, xmax, ymin, ymax = self.bounds
        return (self.x < xmin - OOB_MARGIN_M or self.x > xmax + OOB_MARGIN_M
                or self.y < ymin - OOB_MARGIN_M or self.y > ymax + OOB_MARGIN_M)

    def succeeded(self, hold_required: int) -> bool:
        return self.hold_steps >= hold_required


# --------------------------------------------------------------------------- #
def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _g(rng: random.Random, sigma: float) -> float:
    return rng.gauss(0.0, sigma) if sigma and sigma > 0 else 0.0


def _ray_walls(px, py, dx, dy, bounds):
    xmin, xmax, ymin, ymax = bounds
    best = None
    for o, dd, lo, hi in ((px, dx, xmin, xmax), (py, dy, ymin, ymax)):
        for lim in (lo, hi):
            if abs(dd) < 1e-9:
                continue
            t = (lim - o) / dd
            if t > 1e-6 and (best is None or t < best):
                best = t
    return best
