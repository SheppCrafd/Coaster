"""
localize.py  --  startup geometric self-localisation: Monte-Carlo scan match
                  against the known room rectangle + the known 14-cone map.

The robot is placed ANYWHERE in the walled rectangular arena, at any heading, with
NO known start pose (odom seeded (0,0,0)). On power-on it holds still ~1.6 s while
the sensor head sweeps on its own (LD19 ~450 dps / HC-SR04 turret ~1-1.6 rev/s).
This module accumulates that sparse (bearing, range) stream and finds, by
brute-force scan matching against the KNOWN room + 14-cone map, the rigid
transform from the odom frame to the ROOM frame:

    room_ray_angle_k = odom_beam_angle_k + dyaw
    predicted_range_k(x, y, dyaw) = raycast (x, y, room_ray_angle_k) vs the map
    (x*, y*, dyaw*) = argmax  sum_k  exp(-(predicted_k - measured_k)^2 / 2 sigma^2)

A wall-ONLY map is exactly symmetric under a 180 deg rotation about the room's
centre, so no amount of driving-and-rescanning can ever break that tie (this
was tried -- see docs/iteration-history.md's "disambiguating test-move"
attempt, retired: proved algebraically and numerically that any hypothesis and
its 180-flip predict IDENTICAL ranges under any self-consistent body-frame
motion, because the ambiguity is a symmetry of the whole rectangle + own-frame
motion group, not just the static scan). The 14 known cones are NOT placed
symmetrically, so folding them into the SAME raycast map (closer of "hits a
wall" / "hits a cone" per ray) breaks the tie directly, during the match
itself -- no separate disambiguation step needed. Short (likely-cone) returns
are weighted up in the match score: they carry the disambiguating information.

Nothing here is a black box: it's one scan-match against constants that are
measured, taped, and identical in sim and on the real robot (course.py).
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

try:                           # flat import (the simulator puts src/robot on sys.path)
    from obs_spec import COURSE_LEN_X, COURSE_WID_Y, CONES_XY, BEAM_MAX_M
except ImportError:             # package import on the robot (src.robot.policy_runner)
    from .obs_spec import COURSE_LEN_X, COURSE_WID_Y, CONES_XY, BEAM_MAX_M

# --- acquisition profile (shared sim + robot) -------------------------------- #
SPIN_SECONDS = 1.6          # robot STATIONARY; LD19 sweeps ~2 revs -> every ~7 deg
# Startup is not trusted below this confidence: a wrong (usually 180-deg flipped)
# startup pose reports ~0.0-0.05, a right one ~0.9+. Below it the robot stays still
# and keeps adding sweeps to the same match, up to STARTUP_MAX_WINDOWS spins.
STARTUP_CONF_MIN = 0.5
STARTUP_MAX_WINDOWS = 4
# If extra sweeps from one heading still leave the match below STARTUP_CONF_MIN,
# the robot turns in place by STARTUP_TURN_DEG (measured by the gyro), settles, and
# scans again, so the sensor samples the room along a fresh set of bearings. The
# placement rule keeps every obstacle outside the robot's in-place swept circle.
STARTUP_MAX_TURNS = 2
STARTUP_TURN_DEG = 70.0
STARTUP_TURN_RATE = 1.2     # rad/s commanded during the turn
STARTUP_TURN_MAX_S = 3.0    # give up turning after this long (stall guard)
STARTUP_SETTLE_S = 0.4      # zero command after the turn, before the next scan

# --- map ------------------------------------------------------------------- #
_L, _W = COURSE_LEN_X, COURSE_WID_Y
_CONES = np.array(CONES_XY, dtype=float)          # (14, 2) metres, room frame
_CX = _CONES[:, 0].copy()
_CY = _CONES[:, 1].copy()
_CONE_R = 0.0508          # frozen hero cone radius (course.CONE_RADIUS_M)

# --- solver knobs -------------------------------------------------------- #
_MIN_RETURNS = 14
_SIGMA_M = 0.16            # scan-match residual scale (metres)
_INLIER_M = 0.22           # |predicted - measured| under this = an inlier (confidence)
_COARSE_XY = 0.28
_COARSE_DEG = 5.0
_EDGE = 0.22               # keep hypotheses this far inside the walls
_SHORT_M = 3.0             # a return under this range is treated as a cone/near feature ...
_SHORT_W = 6.0             # ...and weighted up -- the disambiguating information

# --- continuous tracker knobs (shared sim + robot; see TrackingLocalizer) ----- #
_TRACK_EVERY = 14
_TRACK_WARMUP_STEPS = 80
_TRACK_MAXLEN = 90
_TRACK_SPAN_XY = 0.20
_TRACK_STEP_XY = 0.05
_TRACK_SPAN_DEG = 3.0
_TRACK_STEP_DEG = 1.0
_TRACK_GAIN = 0.5
_TRACK_CONF_FLOOR = 0.45
_TRACK_CONF_EMA = 0.35

# coarse (x, y, yaw) hypothesis grid -- built ONCE (pose-independent), reused
# by every solve(). ~17 x 10 x 72 ~= 12k poses.
_GX = np.arange(_EDGE, _L - _EDGE + 1e-6, _COARSE_XY)
_GY = np.arange(_EDGE, _W - _EDGE + 1e-6, _COARSE_XY)
_GD = np.arange(0.0, 2.0 * math.pi, math.radians(_COARSE_DEG))
_MX, _MY, _MD = (a.ravel() for a in np.meshgrid(_GX, _GY, _GD, indexing="ij"))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class SpinLocalizer:
    """feed() one raw sample per control step during the still acquisition;
    solve() once at the end -> (x_m, y_m, yaw_rad, confidence) or None.

    `known_cones`: optional list of (x, y) room-frame cone centres to match
    against, for callers running a course other than the fixed hero layout
    (sim/rl/eval.py --course random/heldout); defaults to the hero map
    (course.CONES_XY / obs_spec.CONES_XY -- what the real robot always uses).
    `cone_radius`: matching radius for all of them (defaults to the hero
    cone's measured radius)."""

    def __init__(self, beam_half_deg: float = 0.5, known_cones=None, cone_radius: float = None) -> None:
        self._ang: list[float] = []          # odom-frame beam angle (rad)
        self._rng: list[float] = []          # range (m)
        self._ox: list[float] = []           # odom position at the sample (m)
        self._oy: list[float] = []
        if known_cones is None:
            self._mcx, self._mcy = _CX, _CY
        else:
            arr = np.asarray(known_cones, dtype=float).reshape(-1, 2)
            self._mcx, self._mcy = arr[:, 0].copy(), arr[:, 1].copy()
        self._mcr = _CONE_R if cone_radius is None else float(cone_radius)
        wide = beam_half_deg > 2.0
        if wide:
            self._fan = np.radians(np.linspace(-beam_half_deg, beam_half_deg, 9))
            self._sigma = 0.26
        else:
            self._fan = np.zeros(1)
            self._sigma = _SIGMA_M

    # -------------------------------------------------------------------- #
    def feed(self, bearing_deg: float, range_cm: float,
             oyaw: float, ox: float = 0.0, oy: float = 0.0) -> None:
        if range_cm >= BEAM_MAX_M * 100.0 - 0.5:
            return                                           # no echo
        self._ang.append(oyaw + math.radians(bearing_deg))
        self._rng.append(range_cm / 100.0)
        self._ox.append(ox)
        self._oy.append(oy)

    @property
    def n_returns(self) -> int:
        return len(self._rng)

    # -------------------------------------------------------------------- #
    def _predict(self, X, Y, D, A, R, Rshort, OX=None, OY=None):
        """Vectorised raycast against walls + the 14 known cones. X,Y,D: (P,)
        pose hypotheses. A,R: (K,) measured odom beam angle + range. Rshort:
        (K,) bool -> weight cones up (the disambiguating info). OX,OY: (K,)
        odom position of each sample. -> score (P,), inlier_frac (P,)."""
        f32 = np.float32
        INF = f32(1.0e9)
        base = (A[None, :].astype(f32) + D[:, None].astype(f32))
        if OX is None or (not np.any(OX) and not np.any(OY)):
            xs = X[:, None].astype(f32)
            ys = Y[:, None].astype(f32)
        else:
            cd = np.cos(D)[:, None].astype(f32)
            sd = np.sin(D)[:, None].astype(f32)
            oxr = OX[None, :].astype(f32) * cd - OY[None, :].astype(f32) * sd
            oyr = OX[None, :].astype(f32) * sd + OY[None, :].astype(f32) * cd
            xs = X[:, None].astype(f32) + oxr
            ys = Y[:, None].astype(f32) + oyr
        pred = None
        for off in self._fan:
            ang = base + f32(off)
            c = np.cos(ang)
            s = np.sin(ang)
            with np.errstate(divide="ignore", invalid="ignore"):
                tx = np.where(c > 1e-6, (_L - xs) / c,
                              np.where(c < -1e-6, (0.0 - xs) / c, INF))
                ty = np.where(s > 1e-6, (_W - ys) / s,
                              np.where(s < -1e-6, (0.0 - ys) / s, INF))
            best = np.minimum(np.where(tx > 0, tx, INF), np.where(ty > 0, ty, INF))
            for j in range(self._mcx.shape[0]):
                ocx = xs - f32(self._mcx[j])
                ocy = ys - f32(self._mcy[j])
                b = ocx * c + ocy * s
                cc = (ocx * ocx + ocy * ocy) - f32(self._mcr * self._mcr)
                disc = b * b - cc
                t = -b - np.sqrt(np.where(disc > 0.0, disc, 0.0))
                np.minimum(best, np.where((disc > 0.0) & (t > 0.0), t, INF), out=best)
            pred = best if pred is None else np.minimum(pred, best)
        resid = pred - R[None, :].astype(f32)
        w = np.where(Rshort[None, :], f32(_SHORT_W), f32(1.0))
        score = (w * np.exp(-(resid * resid) / f32(2.0 * self._sigma * self._sigma))).sum(axis=1)
        inl = (np.abs(resid) < _INLIER_M).mean(axis=1)
        return score, inl

    # -------------------------------------------------------------------- #
    def solve(self):
        """-> (x_m, y_m, yaw_rad, confidence) or None.

        confidence folds in the inlier fraction AND the margin over the best
        spatially-distinct rival pose (a near-tie = the known cone layout
        didn't break the symmetry from this vantage -- report low rather than
        hand the navigator a confident wrong seed)."""
        if self.n_returns < _MIN_RETURNS:
            return None
        A = np.asarray(self._ang, dtype=float)
        R = np.asarray(self._rng, dtype=float)
        OX = np.asarray(self._ox, dtype=float)
        OY = np.asarray(self._oy, dtype=float)
        if A.shape[0] > 120:
            sel = np.linspace(0, A.shape[0] - 1, 120).astype(int)
            A, R, OX, OY = A[sel], R[sel], OX[sel], OY[sel]
        Rshort = R < _SHORT_M

        X, Y, D = _MX, _MY, _MD
        score, _inl = self._predict(X, Y, D, A, R, Rshort, OX, OY)
        i = int(np.argmax(score))
        bx, by, bd = X[i], Y[i], D[i]
        s1 = float(score[i])
        far = (np.hypot(X - bx, Y - by) > 0.7)
        s2 = float(score[far].max()) if far.any() else 0.0
        margin = s1 / (s2 + 1e-6)

        for span_xy, step_xy, span_d, step_d in ((0.30, 0.05, 6.0, 1.0),
                                                 (0.08, 0.02, 1.5, 0.3)):
            rx = np.clip(np.arange(bx - span_xy, bx + span_xy + 1e-6, step_xy), 0.05, _L - 0.05)
            ry = np.clip(np.arange(by - span_xy, by + span_xy + 1e-6, step_xy), 0.05, _W - 0.05)
            rd = np.arange(bd - math.radians(span_d), bd + math.radians(span_d) + 1e-6,
                           math.radians(step_d))
            RX, RY, RD = np.meshgrid(rx, ry, rd, indexing="ij")
            X, Y, D = RX.ravel(), RY.ravel(), RD.ravel()
            score, inl = self._predict(X, Y, D, A, R, Rshort, OX, OY)
            i = int(np.argmax(score))
            bx, by, bd = X[i], Y[i], D[i]

        best_inl = float(inl[i])
        conf = best_inl
        conf *= min(1.0, max(0.0, (margin - 1.03) / 0.12))     # near-tie -> ~0
        if self.n_returns < 20:
            conf *= 0.7
        conf = float(max(0.0, min(1.0, conf)))
        return float(bx), float(by), float(_wrap(bd)), conf

    @property
    def n_points(self) -> int:
        return len(self._rng)


# ------------------------------------------------------------------------- #
#  Continuous local pose tracker
# ------------------------------------------------------------------------- #
class TrackingLocalizer(SpinLocalizer):
    """Continuous, BOUNDED scan-match pose tracker for the drive phase.

    The startup SpinLocalizer seeds odom to within ~0.08 m (hero p90); over the
    ~18 s traverse the IMU/encoder dead-reckon then drifts ~0.3 m, which is
    enough to walk the classical navigator into a wall or the wrong side of a
    cone. A global re-solve mid-field is catastrophic (partial sweep ->
    resolves the WRONG room end some of the time). This does the opposite: a
    SMALL local refine (+-`_TRACK_SPAN_XY` m / +-`_TRACK_SPAN_DEG` deg) about
    the CURRENT correction, every `_TRACK_EVERY` steps, over a rolling
    ~SPIN_SECONDS beam window. The bounded box cannot reach the flipped room
    end, so it can only ever *correct* drift, never invert the pose."""

    def __init__(self, beam_half_deg: float = 0.5, known_cones=None, cone_radius: float = None) -> None:
        super().__init__(beam_half_deg=beam_half_deg, known_cones=known_cones, cone_radius=cone_radius)
        self._ang = deque(maxlen=_TRACK_MAXLEN)
        self._rng = deque(maxlen=_TRACK_MAXLEN)
        self._ox = deque(maxlen=_TRACK_MAXLEN)
        self._oy = deque(maxlen=_TRACK_MAXLEN)
        self.conf = 0.70

    def feed(self, bearing_deg: float, range_cm: float,
             oyaw: float, ox: float = 0.0, oy: float = 0.0) -> None:
        if range_cm >= BEAM_MAX_M * 100.0 - 0.5:
            return
        self._ang.append(oyaw + math.radians(bearing_deg))
        self._rng.append(range_cm / 100.0)
        self._ox.append(ox)
        self._oy.append(oy)

    def refine(self, Tx: float, Ty: float, Td: float):
        """Local scan-match about (Tx, Ty, Td). -> (Tx', Ty', Td', conf) or None."""
        if len(self._rng) < _MIN_RETURNS:
            return None
        A = np.fromiter(self._ang, dtype=float)
        R = np.fromiter(self._rng, dtype=float)
        OX = np.fromiter(self._ox, dtype=float)
        OY = np.fromiter(self._oy, dtype=float)
        Rshort = R < _SHORT_M

        rx = np.arange(Tx - _TRACK_SPAN_XY, Tx + _TRACK_SPAN_XY + 1e-6, _TRACK_STEP_XY)
        ry = np.arange(Ty - _TRACK_SPAN_XY, Ty + _TRACK_SPAN_XY + 1e-6, _TRACK_STEP_XY)
        rd = np.arange(Td - math.radians(_TRACK_SPAN_DEG),
                       Td + math.radians(_TRACK_SPAN_DEG) + 1e-6,
                       math.radians(_TRACK_STEP_DEG))
        RX, RY, RD = np.meshgrid(rx, ry, rd, indexing="ij")
        X, Y, D = RX.ravel(), RY.ravel(), RD.ravel()
        score, inl = self._predict(X, Y, D, A, R, Rshort, OX, OY)
        i = int(np.argmax(score))
        conf = float(inl[i])
        if conf < _TRACK_CONF_FLOOR:
            self.conf += _TRACK_CONF_EMA * (0.30 - self.conf)
            return None
        self.conf += _TRACK_CONF_EMA * (min(1.0, conf / 0.85) - self.conf)
        return float(X[i]), float(Y[i]), float(_wrap(D[i])), conf


def carry_pose(pose, d) -> tuple[float, float, float]:
    """Move a room pose by an odometry displacement d=(dx, dy, dyaw) measured from
    an odom frame that started at (0, 0, 0) at that pose."""
    x, y, yaw = pose
    dx, dy, dyaw = d
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + dx * c - dy * s, y + dx * s + dy * c, _wrap(yaw + dyaw))


def apply_T(ox: float, oy: float, oyaw: float, T) -> tuple[float, float, float]:
    """Map an odom pose through the correction transform T=(Tx,Ty,Td) -> room pose."""
    Tx, Ty, Td = T
    c, s = math.cos(Td), math.sin(Td)
    return (Tx + ox * c - oy * s, Ty + ox * s + oy * c, _wrap(oyaw + Td))


def speed_cap_from_conf(conf: float) -> float:
    """Localisation health (0..1) -> a navigator speed cap in [0.85, 1.0].
    Deliberately gentle: see navigator.Navigator.action docstring."""
    return 0.85 + 0.15 * max(0.0, min(1.0, (conf - 0.35) / 0.20))


def track_step(tracker: "TrackingLocalizer", T, beam, odom, step: int,
               warmup_steps: int = _TRACK_WARMUP_STEPS, every: int = _TRACK_EVERY,
               gain: float = _TRACK_GAIN):
    """Feed one beam sample; every `every` steps (after warmup) run a bounded
    local refine and low-pass it into the correction transform. Returns the
    new T. ONE implementation, imported verbatim by sim/rl/eval.py and
    src/robot/policy_runner.py -> both run paths are byte-identical.
    Real-to-sim gap ZERO."""
    b_deg, r_cm = beam
    ox, oy, oyaw = odom
    tracker.feed(b_deg, r_cm, oyaw, ox, oy)
    if step >= warmup_steps and step % every == 0:
        out = tracker.refine(*T)
        if out is not None:
            nx, ny, nd, _conf = out
            Tx, Ty, Td = T
            T = (Tx + gain * (nx - Tx),
                 Ty + gain * (ny - Ty),
                 _wrap(Td + gain * _wrap(nd - Td)))
    return T
