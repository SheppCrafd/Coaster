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

import numpy as np

from obs_spec import COURSE_LEN_X, COURSE_WID_Y, CONES_XY, BEAM_MAX_M

# --- acquisition profile (shared sim + robot) -------------------------------- #
SPIN_SECONDS = 1.6          # robot STATIONARY; LD19 sweeps ~2 revs -> every ~7 deg
SPIN_RATE_DPS = 0.0         #   bearing sampled 1-2x. Longer just repeats the sweep;
SPIN_W_RADPS = 0.0         #   it does NOT add distinct bearings, only sim cost.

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
_COARSE_XY = 0.40         # coarse grid spacing (m)
_COARSE_DEG = 7.5         # coarse yaw spacing (deg)
_EDGE = 0.22             # keep hypotheses this far inside the walls
_SHORT_M = 3.0            # a return under this range is treated as a cone/near feature ...
_SHORT_W = 3.0            #   ... and weighted this much more in the match score (breaks the flip)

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

    @property
    def n_returns(self) -> int:
        return len(self._rng)

    # -------------------------------------------------------------------- #
    def _predict(self, X, Y, D, A, R, Rshort):
        """Vectorised raycast. X,Y,D: (P,) pose hypotheses. A,R: (K,) measured
        odom beam angle + range. Rshort: (K,) bool, "this return is short enough
        to be a cone / near feature" -> weight it up (it is the disambiguating
        information; a flipped pose fits the 4 walls fine but misses the cones).
        -> score (P,), inlier_frac (P,)."""
        f32 = np.float32
        xs = X[:, None].astype(f32)
        ys = Y[:, None].astype(f32)
        INF = f32(1.0e9)
        base = (A[None, :].astype(f32) + D[:, None].astype(f32))  # (P,K) ray angle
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
        # cap the ray count -- a stationary LD19 sweep repeats bearings; >90
        # returns is redundant and just slows the (P,K,NC) raycast.
        if A.shape[0] > 90:
            sel = np.linspace(0, A.shape[0] - 1, 90).astype(int)
            A, R = A[sel], R[sel]
        Rshort = R < _SHORT_M

        X, Y, D = _MX, _MY, _MD
        score, _inl = self._predict(X, Y, D, A, R, Rshort)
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
            score, inl = self._predict(X, Y, D, A, R, Rshort)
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
