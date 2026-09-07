"""
localize.py  --  startup geometric self-localisation (Monte-Carlo scan match).

The robot is plopped ANYWHERE in the sealed rectangular arena, any rotation, with
NO known start pose (odom seeded (0,0,0)). On power-on it holds still ~1.6 s while
the sensor head sweeps on its own (LD19 ~450 dps / HC-SR04 turret ~1-1.6 rev/s).
This module accumulates that sparse (bearing, range) stream and then finds, by
brute-force scan matching against the KNOWN room + 14-cone map, the rigid
transform from the odom frame to the ROOM frame:

    room_ray_angle_k = odom_beam_angle_k + dyaw
    predicted_range_k(x, y, dyaw) = raycast (x, y, room_ray_angle_k) vs the map
    (x*, y*, dyaw*) = argmax  sum_k  exp(-(predicted_k - measured_k)^2 / 2 sigma^2)

coarse grid over (x, y, dyaw), then two local refines. Output: the resolved TRUE
start pose (x_m, y_m, yaw_rad) + a confidence in [0, 1]. policy_runner seeds odom
with this; env.py does the identical thing in sim -> real-to-sim gap = ZERO (this
is the one shared copy, like obs_spec.py).

Chassis rotation is deliberately NOT used: with no wheel encoders the open-loop
odom heading drifts ~10-30 deg over a full turn and that smears the cloud during
acquisition. Still chassis -> odom_yaw frozen -> the whole scan is the room
rotated by exactly the constant spawn yaw, which is what solve() recovers.

Nothing here is privileged: it reads only the beam stream + the fixed known room
+ cone constants (the same ones obs_spec.py uses).
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

from obs_spec import COURSE_LEN_X, COURSE_WID_Y, CONES_XY, BEAM_MAX_M

# --- acquisition profile (shared sim + robot) -------------------------------- #
SPIN_SECONDS = 1.6          # robot STATIONARY; LD19 sweeps ~2 revs -> every ~7 deg
SPIN_RATE_DPS = 0.0
SPIN_W_RADPS = 0.0
# feed() also records per-sample odom (x,y); solve()'s per-sample-origin raycast
# is inert while those stay ~0 (a stationary acquisition) -- kept for a future
# moving-baseline experiment.

# --- map ------------------------------------------------------------------- #
_L, _W = COURSE_LEN_X, COURSE_WID_Y
_CONES = np.array(CONES_XY, dtype=float)          # (14, 2) metres, room frame
_CX = _CONES[:, 0].copy()                         # (14,) for the vectorised raycast
_CY = _CONES[:, 1].copy()
_CONE_R = 0.127                                   # frozen hero cone radius (world2d.hero_layout)

# --- solver knobs -------------------------------------------------------- #
_MIN_RETURNS = 14
_SIGMA_M = 0.16            # scan-match residual scale (metres)
_INLIER_M = 0.22          # |predicted - measured| under this = an inlier (confidence)
_COARSE_XY = 0.28        # (tuned) finer coarse grid -- one-shot acquisition, cost is cheap
_COARSE_DEG = 5.0        # (tuned) finer coarse yaw grid
_EDGE = 0.22             # keep hypotheses this far inside the walls
_SHORT_M = 3.0            # a return under this range is treated as a cone/near feature ...
_SHORT_W = 6.0            # (tuned) cone returns weighted up -- the disambiguating info

# --- continuous tracker knobs (shared sim + robot; see TrackingLocalizer) ----- #
_TRACK_EVERY = 14          # refine the odom->room correction every N control steps (~0.3 s)
_TRACK_WARMUP_STEPS = 80   # first refine only after ~SPIN_SECONDS of beam history
_TRACK_MAXLEN = 90         # rolling beam window (~SPIN_SECONDS of samples)
_TRACK_SPAN_XY = 0.20      # local search half-width about the running correction (m)
_TRACK_STEP_XY = 0.05
_TRACK_SPAN_DEG = 3.0      # local search half-width about the running correction (deg)
_TRACK_STEP_DEG = 1.0
_TRACK_GAIN = 0.5          # low-pass: fraction of each refine folded into the correction
_TRACK_CONF_FLOOR = 0.45   # refine inlier frac below this -> reject, hold pure odom
_TRACK_CONF_EMA = 0.35     # how fast `TrackingLocalizer.conf` tracks the refine quality
_LOC_PRIOR_ON = False      # fold the net's loc[0:2] position estimate into the tracker refine?
                           # MEASURED 2026-09-06: 85% vs 86% baseline on --course random -> no
                           # help (the net's position estimate isn't accurate enough to beat
                           # the bounded scan-match). Plumbing kept, off by default.
_LOC_PRIOR_GATE = 0.30     # ...only when it agrees with the scan-match refine within this (m)
_LOC_PRIOR_W = 0.25        # ...and then only by this fraction (agreement-gated complementary prior)

# coarse (x, y, yaw) hypothesis grid -- built ONCE (it is pose-independent) and
# reused by every solve(). ~17 x 10 x 72 ~= 12k poses.
_GX = np.arange(_EDGE, _L - _EDGE + 1e-6, _COARSE_XY)
_GY = np.arange(_EDGE, _W - _EDGE + 1e-6, _COARSE_XY)
_GD = np.arange(0.0, 2.0 * math.pi, math.radians(_COARSE_DEG))
_MX, _MY, _MD = (a.ravel() for a in np.meshgrid(_GX, _GY, _GD, indexing="ij"))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class SpinLocalizer:
    """feed() one raw sample per control step during the still acquisition;
    solve() once at the end."""

    def __init__(self, beam_half_deg: float = 0.5) -> None:
        self._ang: list[float] = []          # odom-frame beam angle (rad)
        self._rng: list[float] = []          # range (m)
        self._ox: list[float] = []           # odom position at the sample (m) -- 0 during the
        self._oy: list[float] = []           #   still phase, grows through the arc (Change 36)
        wide = beam_half_deg > 2.0
        # a wide sonar cone reports the NEAREST surface anywhere in +-beam_half;
        # predict the same way (min over a small fan) or the match is biased.
        if wide:
            self._fan = np.radians(np.linspace(-beam_half_deg, beam_half_deg, 9))
            self._sigma = 0.26           # sonar ranges are noisier + range-biased
        else:
            self._fan = np.zeros(1)
            self._sigma = _SIGMA_M

    # -------------------------------------------------------------------- #
    def feed(self, bearing_deg: float, range_cm: float,
             oyaw: float, ox: float = 0.0, oy: float = 0.0) -> None:
        # ox, oy accepted for signature symmetry with the point-cloud version;
        # acquisition is stationary so odom translation is ~0 and unused.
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
        """Vectorised raycast. X,Y,D: (P,) pose hypotheses. A,R: (K,) measured
        odom beam angle + range. Rshort: (K,) bool -> weight cones up. OX,OY: (K,)
        odom position of each sample -- 0 for the still phase; nonzero through the
        arc (Change 36), where a per-sample origin rotated into the room frame is
        what a wrong-sign pose cannot fit. -> score (P,), inlier_frac (P,)."""
        f32 = np.float32
        INF = f32(1.0e9)
        base = (A[None, :].astype(f32) + D[:, None].astype(f32))  # (P,K) ray angle
        if OX is None or (not np.any(OX) and not np.any(OY)):
            xs = X[:, None].astype(f32)                           # (P,1) still: shared origin
            ys = Y[:, None].astype(f32)
        else:
            cd = np.cos(D)[:, None].astype(f32)
            sd = np.sin(D)[:, None].astype(f32)
            oxr = OX[None, :].astype(f32) * cd - OY[None, :].astype(f32) * sd   # (P,K) room-frame offset
            oyr = OX[None, :].astype(f32) * sd + OY[None, :].astype(f32) * cd
            xs = X[:, None].astype(f32) + oxr                     # (P,K) per-sample origin
            ys = Y[:, None].astype(f32) + oyr
        pred = None
        for off in self._fan:                              # 1 ray (lidar) / 9 (sonar cone)
            ang = base + f32(off)
            c = np.cos(ang)
            s = np.sin(ang)
            with np.errstate(divide="ignore", invalid="ignore"):
                tx = np.where(c > 1e-6, (_L - xs) / c,
                              np.where(c < -1e-6, (0.0 - xs) / c, INF))
                ty = np.where(s > 1e-6, (_W - ys) / s,
                              np.where(s < -1e-6, (0.0 - ys) / s, INF))
            best = np.minimum(np.where(tx > 0, tx, INF), np.where(ty > 0, ty, INF))
            for j in range(_CX.shape[0]):
                ocx = xs - f32(_CX[j])                      # (P,1)
                ocy = ys - f32(_CY[j])
                b = ocx * c + ocy * s                       # (P,K)
                cc = (ocx * ocx + ocy * ocy) - f32(_CONE_R * _CONE_R)
                disc = b * b - cc
                t = -b - np.sqrt(np.where(disc > 0.0, disc, 0.0))
                np.minimum(best, np.where((disc > 0.0) & (t > 0.0), t, INF), out=best)
            pred = best if pred is None else np.minimum(pred, best)
        resid = pred - R[None, :].astype(f32)             # (P,K)
        w = np.where(Rshort[None, :], f32(_SHORT_W), f32(1.0))
        score = (w * np.exp(-(resid * resid) / f32(2.0 * self._sigma * self._sigma))).sum(axis=1)
        inl = (np.abs(resid) < _INLIER_M).mean(axis=1)
        return score, inl

    # -------------------------------------------------------------------- #
    def solve(self):
        """-> (x_m, y_m, yaw_rad, confidence) or None.

        room_point = R(yaw) @ odom_point + (x, y);  yaw == estimated spawn heading.
        confidence folds in the inlier fraction AND the margin over the best
        spatially-distinct rival pose (a near-tie = the room symmetry wasn't
        broken -> report low, don't hand the policy a confident wrong seed).
        """
        if self.n_returns < _MIN_RETURNS:
            return None
        A = np.asarray(self._ang, dtype=float)
        R = np.asarray(self._rng, dtype=float)
        OX = np.asarray(self._ox, dtype=float)
        OY = np.asarray(self._oy, dtype=float)
        # cap the ray count -- keep a spread across the whole acquisition (still +
        # arc) so the moving-baseline samples are not dropped.
        if A.shape[0] > 120:
            sel = np.linspace(0, A.shape[0] - 1, 120).astype(int)
            A, R, OX, OY = A[sel], R[sel], OX[sel], OY[sel]
        Rshort = R < _SHORT_M

        X, Y, D = _MX, _MY, _MD
        score, _inl = self._predict(X, Y, D, A, R, Rshort, OX, OY)
        i = int(np.argmax(score))
        bx, by, bd = X[i], Y[i], D[i]
        s1 = float(score[i])
        # best RIVAL: exclude a 0.7 m ball around the winner (any yaw)
        far = (np.hypot(X - bx, Y - by) > 0.7)
        s2 = float(score[far].max()) if far.any() else 0.0
        margin = s1 / (s2 + 1e-6)

        # ---- two local refines --------------------------------------- #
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

    # keep the old attribute names alive for any caller that peeked
    @property
    def n_points(self) -> int:
        return len(self._rng)


# ------------------------------------------------------------------------- #
#  Continuous local pose tracker
# ------------------------------------------------------------------------- #
def _wrap_np(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class TrackingLocalizer(SpinLocalizer):
    """Continuous, BOUNDED scan-match pose tracker for the drive phase.

    The startup `SpinLocalizer` seeds odom to within ~0.08 m (hero p90); over the
    ~18 s traverse the IMU/encoder dead-reckon then drifts ~0.3 m, which is enough
    to walk the classical navigator into the goal-ring cones / a wall. A global
    re-solve mid-field is catastrophic (partial sweep -> resolves the WRONG room
    end ~3/4 of the time). This does the opposite: a SMALL local refine
    (+-`_TRACK_SPAN_XY` m / +-`_TRACK_SPAN_DEG` deg) about the CURRENT correction,
    every `_TRACK_EVERY` steps, over a rolling ~SPIN_SECONDS beam window --
    reusing `SpinLocalizer._predict` (the same tuned matcher, same sigma/inlier
    logic, same 1-ray lidar / 9-ray sonar fan). The bounded box cannot reach the
    flipped room end, so it can only ever *correct* drift, never invert the pose.

    State is a rigid correction transform `T = (Tx, Ty, Td)` mapping odom->room:

        room_xy  = (Tx, Ty) + Rot(Td) @ odom_xy
        room_yaw = wrap(odom_yaw + Td)

    `T` starts at identity (the startup seed already put odom in the room frame)
    and evolves slowly via a low-pass of each accepted refine. `apply_T` is a pure
    function; `track_step` is the one shared feed+refine driver both `eval.py` and
    `policy_runner.py` call -> the number the robot computes == the number sim
    scores. Real-to-sim gap ZERO.
    """

    def __init__(self, beam_half_deg: float = 0.5) -> None:
        super().__init__(beam_half_deg=beam_half_deg)
        self._ang = deque(maxlen=_TRACK_MAXLEN)   # rolling window (odom-frame ray angle)
        self._rng = deque(maxlen=_TRACK_MAXLEN)   # range (m)
        self._ox = deque(maxlen=_TRACK_MAXLEN)    # odom x at the sample (m)
        self._oy = deque(maxlen=_TRACK_MAXLEN)    # odom y at the sample (m)
        # --- localisation health, 0..1 -------------------------------------- #
        # A rolling read of how well the recent scan matches the map, updated on
        # every refine: the accepted refine's inlier fraction eases `conf` up, a
        # rejected refine eases it down. The navigator reads it to slow down when
        # the pose is shaky (monotone-safe: only ever reduces speed). Starts
        # neutral so the first ~SPIN_SECONDS before any refine is unaffected.
        self.conf = 0.70

    def feed(self, bearing_deg: float, range_cm: float,
             oyaw: float, ox: float = 0.0, oy: float = 0.0) -> None:
        if range_cm >= BEAM_MAX_M * 100.0 - 0.5:
            return                                            # no echo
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
            self.conf += _TRACK_CONF_EMA * (0.30 - self.conf)   # rejected -> ease health down
            return None
        # accepted -> ease health toward the match quality (inlier fraction)
        self.conf += _TRACK_CONF_EMA * (min(1.0, conf / 0.85) - self.conf)
        return float(X[i]), float(Y[i]), float(_wrap(D[i])), conf


def apply_T(ox: float, oy: float, oyaw: float, T) -> tuple[float, float, float]:
    """Map an odom pose through the correction transform T=(Tx,Ty,Td) -> room pose."""
    Tx, Ty, Td = T
    c, s = math.cos(Td), math.sin(Td)
    return (Tx + ox * c - oy * s, Ty + ox * s + oy * c, _wrap(oyaw + Td))


def speed_cap_from_conf(conf: float) -> float:
    """Localisation health (0..1) -> a navigator speed cap in [0.85, 1.0]. Shared
    so eval.py and policy_runner.py apply the identical governor.

    Deliberately GENTLE: `conf >= 0.55` (the normal operating range in sim, where
    the scan-match almost always locks) -> **1.0, no effect**. Only a genuine
    localisation collapse (`conf <= 0.35`) eases the robot to the 0.85 floor. A
    stronger governor (0.55 floor) was measured on `--course random` and cost ~3%
    extra timeouts for no cleared-rate gain -- so it is tuned to bite only when
    something is really wrong, which matters more on the real robot than in sim."""
    return 0.85 + 0.15 * max(0.0, min(1.0, (conf - 0.35) / 0.20))


def track_step(tracker: "TrackingLocalizer", T, beam, odom, step: int,
               warmup_steps: int = _TRACK_WARMUP_STEPS, every: int = _TRACK_EVERY,
               gain: float = _TRACK_GAIN, loc_row=None, use_loc_prior: bool = _LOC_PRIOR_ON):
    """Feed one beam sample; every `every` steps (after warmup) run a bounded local
    refine and low-pass it into the correction transform. Returns the new T.
    ONE implementation -- imported verbatim by sim/rl/eval.py and
    src/robot/policy_runner.py so both run paths are byte-identical.

    `loc_row` (the net's 5-number `loc` output) + `use_loc_prior=True` folds the
    net's position estimate in as an EXTRA prior -- but only for the fraction
    (`_LOC_PRIOR_W`) it agrees with the scan-match refine to within
    `_LOC_PRIOR_GATE`, so a wrong `loc` is simply ignored. Default OFF (measure
    on `--course random` before enabling): today's behaviour is `loc_row=None`."""
    b_deg, r_cm = beam
    ox, oy, oyaw = odom
    tracker.feed(b_deg, r_cm, oyaw, ox, oy)
    if step >= warmup_steps and step % every == 0:
        out = tracker.refine(*T)
        if out is not None:
            nx, ny, nd, _conf = out
            if use_loc_prior and loc_row is not None:
                # net's `loc[0:2]` is the ODOM->TRUE translation offset, normalised
                # (env.py true_pose: (x-ox)/L, (y-oy)/W). `odom` here is already
                # sign-resolved by pose_for_nav, so mirror the offset when flipped.
                sgn = -1.0 if float(loc_row[4]) < 0.0 else 1.0
                lx = ox + sgn * float(loc_row[0]) * _L         # net's implied room x of the robot
                ly = oy + sgn * float(loc_row[1]) * _W
                rx = nx + ox * math.cos(nd) - oy * math.sin(nd)   # refined room x of the robot
                ry = ny + ox * math.sin(nd) + oy * math.cos(nd)
                if math.hypot(lx - rx, ly - ry) < _LOC_PRIOR_GATE:
                    nx += _LOC_PRIOR_W * (lx - rx)
                    ny += _LOC_PRIOR_W * (ly - ry)
            Tx, Ty, Td = T
            T = (Tx + gain * (nx - Tx),
                 Ty + gain * (ny - Ty),
                 _wrap(Td + gain * _wrap(nd - Td)))
    return T
