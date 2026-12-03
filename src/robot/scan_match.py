"""
scan_match.py  --  the search behind the start-up position finder (localize.SpinLocalizer.solve).

It answers one question: of every place and heading the robot could be standing in, which one
makes the KNOWN room (its walls and its cones) produce readings most like the real ones? The
robot and the simulation both import this file as it is.

TWO IDEAS MAKE IT BOTH FAST AND CERTAIN
1. A range table. The room never changes, so the distance the sensor would read from any spot,
   in any direction, can be worked out once, ahead of time: for every point of a 5 cm grid and
   every degree (taking the nearest return across the beam's width, as the real sensor does).
   Scoring a guess is then 120 look-ups, instead of tracing 120 lines against 4 walls and 14
   cones. The table takes a few seconds to build and is saved in runs/cache/.
2. Branch and bound, one heading at a time. The guesses are the table's own 5 cm grid points,
   every 2 degrees of heading. For one heading, each reading points in a fixed direction and
   its sensor sits at a fixed offset from the axle, so moving the guess by one grid step moves
   every look-up by one grid step too. For a 40 cm square of guesses, the table can then say
   exactly the nearest and the farthest distance each reading could see from anywhere in the
   square; if the measured distance lies between them that reading might match perfectly, and
   otherwise it misses by at least the gap. That gives the BEST score any guess in the square
   could get. A square whose best possible score is below what has already been found cannot
   hold the answer, so it is thrown away whole; the others are cut into four, and so on, down to
   single guesses, which are scored exactly.

So the answer comes with a guarantee: no guess anywhere in the room, on that 5 cm and 2 degree
lattice, scores better. (The search it replaced tried a coarse grid and polished a few of its
best points; three times in one day the true spot was never polished, and lost to a wrong one.)
It also returns EVERY guess scoring within `keep` of the best, so the confidence can see exactly
how close the best rival comes.
"""
from __future__ import annotations

import hashlib
import math
from pathlib import Path

import numpy as np

try:                           # the simulation imports it plainly; the robot as a package
    import sonar_model
except ImportError:
    from . import sonar_model

RES_M = 0.05            # the table holds one value per 5 cm of sensor position ...
RES_DEG = 1.0           # ... and per degree of direction
THIN_DEG = 0.5          # thin lines are traced every half degree, then the beam's nearest return is taken
N_ANG = 360
PAD = 6                 # grid cells added round the table's edge (repeating the edge values), so a
                        # sensor point just outside the search area still has a value
LEAF_DEG = 2.0          # the headings tried; the positions are the table's own 5 cm grid points
TOP = 8                 # the first squares are 8 grid points on a side (40 cm)
SEED_CELLS = 32         # the most promising squares at each level are scored in full, so the
                        # score to beat rises early and more squares can be thrown away
_CHUNK = 8192           # guesses scored at once (keeps the memory small on the Pi)
_FAR = 20.0             # stands in for "no surface in that direction" (never happens inside a closed room)
_TABLE_VERSION = 5          # 5: hollow cut cones echo from centre + 3 cm (sonar_model, 2026-12-03)

_CACHE_DIR = Path(__file__).resolve().parents[2] / "runs" / "cache"
_TABLES: dict = {}


def _sliding(a: np.ndarray, w: int, axis: int, fn) -> np.ndarray:
    """fn (np.minimum or np.maximum) over every run of w cells along `axis`, starting at each cell:
    out[i] = fn(a[i], ..., a[i+w-1]), repeating the last cell past the end. It doubles the run
    length each step, so it costs about log2(w) passes."""
    if w <= 1:
        return a
    a = np.moveaxis(a, axis, -1)
    n = a.shape[-1]
    b = np.concatenate([a, np.repeat(a[..., -1:], w - 1, axis=-1)], axis=-1)
    p = 1
    while p * 2 <= w:
        b = fn(b[..., :-p], b[..., p:])              # each cell now covers 2p cells
        p *= 2
    out = fn(b[..., :n], b[..., w - p:w - p + n]) if p < w else b[..., :n]
    return np.ascontiguousarray(np.moveaxis(out, -1, axis))


def _f16(a: np.ndarray, down: bool) -> np.ndarray:
    """a as float16, rounded DOWN (for lowest values) or UP (for highest), so a bound made from it
    is never tighter than the float32 truth."""
    h = a.astype(np.float16)
    bad = (h.astype(np.float32) > a) if down else (h.astype(np.float32) < a)
    h[bad] = np.nextafter(h[bad], np.float16(-np.inf if down else np.inf))
    return h


class RangeTable:
    """E[i, j, a]: the distance the sensor reads from the point ((i - PAD) * 5 cm, (j - PAD) * 5 cm)
    in the direction a degrees, in the room frame: the nearest of the walls and the cones, across
    the beam's width (`fan_deg` lists the thin lines that make up the beam, as in localize.py)."""

    def __init__(self, length: float, width: float, cones_xy, cone_r: float, fan_deg,
                 mirror_walls: bool = False) -> None:
        self.mirror_walls = bool(mirror_walls)    # the ultrasonic: walls by sonar_model, not by lines
        self.length, self.width = float(length), float(width)
        self.nx = int(math.ceil(self.length / RES_M - 1e-9)) + 1     # grid points inside the room
        self.ny = int(math.ceil(self.width / RES_M - 1e-9)) + 1
        self.nxp, self.nyp = self.nx + 2 * PAD, self.ny + 2 * PAD
        self.cones = np.asarray(cones_xy, dtype=float).reshape(-1, 2)
        self.cone_r = float(cone_r)
        self.fan = tuple(float(f) for f in fan_deg)
        desc = repr((round(self.length, 6), round(self.width, 6),
                     [(round(float(x), 6), round(float(y), 6)) for x, y in self.cones],
                     round(self.cone_r, 6), [round(f, 6) for f in self.fan],
                     RES_M, RES_DEG, THIN_DEG, PAD, _TABLE_VERSION, self.mirror_walls,
                     # the ultrasonic's echo model: a changed number must never reuse an old table
                     (sonar_model.WALL_BEAM_SIGMA_DEG, sonar_model.HEAR_THRESHOLD,
                      sonar_model.CONE_ECHO_PAST_CENTRE_M, sonar_model.CONE_BEAM_SIGMA_DEG,
                      sonar_model.CONE_WALL_IMAGES)
                     if self.mirror_walls else None))
        self.key = hashlib.sha1(desc.encode()).hexdigest()[:16]
        E = self._load()
        if E is None:
            E = np.pad(self._build(), ((PAD, PAD), (PAD, PAD), (0, 0)), mode="edge")
            self._save(E)
        self.E = E
        self.flat = E.reshape(-1)
        self._env: dict = {}

    # -- building and caching ------------------------------------------------ #
    def _path(self) -> Path:
        return _CACHE_DIR / f"range_table_{self.key}.npy"

    def _load(self):
        try:
            E = np.load(self._path())
            if E.shape == (self.nxp, self.nyp, N_ANG) and E.dtype == np.float32:
                return E
        except (OSError, ValueError):
            pass
        return None

    def _save(self, E) -> None:
        try:
            _CACHE_DIR.mkdir(parents=True, exist_ok=True)
            tmp = _CACHE_DIR / f"range_table_{self.key}.part.npy"
            np.save(tmp, E)
            tmp.replace(self._path())
        except OSError:
            pass                                           # no cache: it is simply built again next time

    def _build(self) -> np.ndarray:
        xs = np.minimum(np.arange(self.nx) * RES_M, self.length)
        ys = np.minimum(np.arange(self.ny) * RES_M, self.width)[:, None]
        nthin = int(round(360.0 / THIN_DEG))
        ang = np.radians(np.arange(nthin) * THIN_DEG)
        c, s = np.cos(ang)[None, :], np.sin(ang)[None, :]
        offs = sorted({int(round(f / THIN_DEG)) for f in self.fan} - {0})
        step = int(round(RES_DEG / THIN_DEG))
        r2 = self.cone_r * self.cone_r
        E = np.empty((self.nx, self.ny, N_ANG), np.float32)
        with np.errstate(divide="ignore", invalid="ignore"):
            ty = np.where(s > 1e-9, (self.width - ys) / s, np.where(s < -1e-9, -ys / s, np.inf))
            ty = np.where(ty > 0.0, ty, np.inf)
            wall_phi = np.radians(np.arange(N_ANG) * RES_DEG)[None, :]
            for i, px in enumerate(xs):                    # one column of grid points at a time
                tx = np.where(c > 1e-9, (self.length - px) / c, np.where(c < -1e-9, -px / c, np.inf))
                t = np.minimum(np.where(tx > 0.0, tx, np.inf), ty)
                for cx, cy in self.cones:                  # where a line crosses a circle (as localize.py)
                    ox, oy = px - cx, ys - cy
                    b = ox * c + oy * s
                    disc = b * b - (ox * ox + oy * oy - r2)
                    hit = -b - np.sqrt(np.maximum(disc, 0.0))
                    t = np.minimum(t, np.where((disc > 0.0) & (hit > 0.0), hit, np.inf))
                f = t
                for o in offs:                             # the nearest return across the beam
                    f = np.minimum(f, np.roll(t, -o, axis=1))
                f = f[:, ::step]
                if self.mirror_walls:                      # the ultrasonic: everything by sonar_model
                    f = sonar_model.echo(px, ys, wall_phi, self.length, self.width,
                                         [tuple(c) for c in self.cones], self.cone_r)
                E[i] = np.minimum(f, _FAR)
        return E

    # -- looking distances up -------------------------------------------------- #
    def ranges(self, px, py, phi):
        """Distances for sensor positions (px, py) (m, room frame) and directions phi (radians)."""
        ix = np.clip(np.rint(np.asarray(px) * (1.0 / RES_M)) + PAD, 0, self.nxp - 1).astype(np.int64)
        iy = np.clip(np.rint(np.asarray(py) * (1.0 / RES_M)) + PAD, 0, self.nyp - 1).astype(np.int64)
        ia = np.rint(np.degrees(phi) * (1.0 / RES_DEG)).astype(np.int64) % N_ANG
        return self.flat[(ix * self.nyp + iy) * N_ANG + ia]

    def envelope(self, m: int):
        """[lowest, highest] table value over every m by m square of grid points, at each
        direction, indexed by the square's first point (flat, like the table)."""
        if m not in self._env:
            lo = _sliding(_sliding(self.E, m, 0, np.minimum), m, 1, np.minimum)
            hi = _sliding(_sliding(self.E, m, 0, np.maximum), m, 1, np.maximum)
            # lowest and highest side by side, so one look-up fetches both
            self._env[m] = np.stack([_f16(lo, True).reshape(-1), _f16(hi, False).reshape(-1)], axis=1)
        return self._env[m]


def table_for(length, width, cones_xy, cone_r, fan_deg, mirror_walls: bool = False) -> RangeTable:
    """One table per room and beam, shared by every SpinLocalizer in this program."""
    key = (round(float(length), 6), round(float(width), 6),
           tuple((round(float(x), 6), round(float(y), 6))
                 for x, y in np.asarray(cones_xy, float).reshape(-1, 2)),
           round(float(cone_r), 6), tuple(round(float(f), 6) for f in fan_deg), bool(mirror_walls))
    if key not in _TABLES:
        if len(_TABLES) >= 4:
            _TABLES.clear()
        _TABLES[key] = RangeTable(length, width, cones_xy, cone_r, fan_deg, mirror_walls)
    return _TABLES[key]


def grid_span(lo: float, hi: float) -> tuple[int, int]:
    """The first and last grid index (5 cm steps from 0) inside [lo, hi]."""
    return int(math.ceil(lo / RES_M - 1e-9)), int(math.floor(hi / RES_M + 1e-9))


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Matcher:
    """One set of readings, ready to be scored against one room's table.

    A, R, Wt  for each reading: the beam's direction in the start frame (radians), the measured
              distance (m), and its weight in the score
    VX, VY    for each reading: where the sensor's spin axis was, in the start frame, measured
              from the start position of the axle (the odometry position plus the sensor's
              forward offset along the odometry heading at that reading)
    arm       how far the ultrasonic transducer sits from the spin axis (0 for the LiDAR)
    sigma     how much mismatch a reading is allowed (m)
    bounds    (x_lo, x_hi, y_lo, y_hi): where the axle can be
    forbid    discs (cx, cy, r) the axle cannot be inside (it cannot stand in a cone)

    The score of a guess is sum(Wt * exp(-(predicted - measured)^2 / (2 sigma^2))), the same as
    localize.py's exact score but with the predicted distance looked up in the table."""

    def __init__(self, table: RangeTable, A, R, Wt, VX, VY, arm: float, sigma: float, bounds,
                 forbid=()) -> None:
        self.table = table
        A = np.asarray(A, float)
        self.R = np.asarray(R, np.float32)[None, :]
        self.Wt = np.asarray(Wt, np.float32)[None, :]
        VX, VY = np.asarray(VX, float), np.asarray(VY, float)
        self.k2 = np.float32(-1.0 / (2.0 * sigma * sigma))
        self.i_lo, self.i_hi = grid_span(bounds[0], bounds[1])
        self.j_lo, self.j_hi = grid_span(bounds[2], bounds[3])
        self.nt = int(round(360.0 / LEAF_DEG))
        th = np.radians(np.arange(self.nt) * LEAF_DEG)[:, None]
        self.th = th[:, 0]
        # For each heading and each reading: where its look-up lands, relative to the guess's own
        # grid point (one flat index per heading and reading; adding a guess's index gives the look-up).
        phi = th + A[None, :]
        c, s = np.cos(th), np.sin(th)
        dx = c * VX - s * VY + arm * np.cos(phi)
        dy = s * VX + c * VY + arm * np.sin(phi)
        di = np.clip(np.rint(dx / RES_M), -PAD, PAD).astype(np.int64)
        dj = np.clip(np.rint(dy / RES_M), -PAD, PAD).astype(np.int64)
        ia = np.rint(np.degrees(phi) / RES_DEG).astype(np.int64) % N_ANG
        self.base = (((di + PAD) * table.nyp + (dj + PAD)) * N_ANG + ia).astype(np.int32)
        self.stride = table.nyp * N_ANG
        self.forbid = [(float(cx), float(cy), float(r)) for cx, cy, r in forbid]

    # -- pieces ---------------------------------------------------------------- #
    def score_of(self, T, I, J, env=None):
        """Exact (table) scores of guesses, or, with an envelope, the bounds of squares."""
        out = np.empty(T.size, np.float32)
        for k in range(0, T.size, _CHUNK):
            sl = slice(k, k + _CHUNK)
            idx = self.base[T[sl]] + (I[sl] * self.stride + J[sl] * N_ANG).astype(np.int32)[:, None]
            if env is None:
                d = self.table.flat[idx] - self.R
            else:
                lh = env[idx].astype(np.float32)
                d = np.maximum(np.maximum(lh[..., 0] - self.R, self.R - lh[..., 1]), 0.0)
            out[sl] = (self.Wt * np.exp(d * d * self.k2)).sum(axis=1)
        return out

    def split(self, T, I, J, m):
        """Each m-square into its four m/2-squares (dropping those past the far edge)."""
        h = m // 2
        T2 = np.repeat(T, 4)
        I2 = (I[:, None] + np.array([0, 0, h, h])).ravel()
        J2 = (J[:, None] + np.array([0, h, 0, h])).ravel()
        k = (I2 <= self.i_hi) & (J2 <= self.j_hi)
        return T2[k], I2[k], J2[k]

    def leaves(self, T, I, J, m):
        while m > 1:
            T, I, J = self.split(T, I, J, m)
            m //= 2
        return T, I, J

    def allowed(self, I, J):
        ok = np.ones(I.shape, bool)
        X, Y = I * RES_M, J * RES_M
        for cx, cy, r in self.forbid:
            ok &= (X - cx) ** 2 + (Y - cy) ** 2 >= r * r
        return ok

    def first_squares(self):
        return (a.ravel() for a in np.meshgrid(np.arange(self.nt),
                                                np.arange(self.i_lo, self.i_hi + 1, TOP),
                                                np.arange(self.j_lo, self.j_hi + 1, TOP), indexing="ij"))

    # -- the two searches ---------------------------------------------------------- #
    def within(self, keep: float, stats: dict | None = None, start_best: float = 0.0):
        """Every guess that scores at least best / keep, best first, as arrays (X, Y, D, S).
        `start_best` is a score some guess is already known to reach (it makes the search faster)."""
        best = float(start_best)
        m = TOP
        T, I, J = self.first_squares()
        levels = []
        while True:
            ub = self.score_of(T, I, J, self.table.envelope(m))
            # Score every guess in the most promising squares, to raise the score to beat early.
            top = np.argsort(-ub)[:SEED_CELLS]
            t, i, j = self.leaves(T[top], I[top], J[top], m)
            ok = self.allowed(i, j)
            if ok.any():
                best = max(best, float(self.score_of(t[ok], i[ok], j[ok]).max()))
            k = ub >= best / keep
            levels.append((m, int(k.size), int(k.sum())))
            T, I, J = self.split(T[k], I[k], J[k], m)
            m //= 2
            if m == 1:
                break
        ok = self.allowed(I, J)
        T, I, J = T[ok], I[ok], J[ok]
        if stats is not None:
            stats.update(levels=levels, leaves=int(T.size))
        if T.size == 0:
            return np.empty(0), np.empty(0), np.empty(0), np.empty(0)
        S = self.score_of(T, I, J)
        k = S >= S.max() / keep
        order = np.argsort(-S[k])
        T, I, J, S = T[k][order], I[k][order], J[k][order], S[k][order]
        return I * RES_M, J * RES_M, self.th[T], S.astype(float)

    def best_other(self, pose, apart_m: float, apart_deg: float, floor: float, stop: float,
                   stats: dict | None = None):
        """The best-scoring guess that is a DIFFERENT answer from `pose` (more than apart_m away,
        or facing more than apart_deg differently), as (x, y, heading, score), or None if none
        scores above `floor`. It stops as soon as it finds one scoring `stop` or more (by then the
        confidence is already zero, so the exact best does not matter).

        It is branch and bound for the maximum: the score to beat starts at `floor` and rises
        with every better rival found, so most of the room is thrown away early."""
        wx, wy, wd = pose
        far_head = np.abs(_wrap(self.th - wd)) > math.radians(apart_deg)

        def may_differ(T, I, J, m):
            """Could the square hold a different answer? (It faces apart, or reaches far enough.)"""
            fx = np.maximum(np.abs(I * RES_M - wx), np.abs((I + m - 1) * RES_M - wx))
            fy = np.maximum(np.abs(J * RES_M - wy), np.abs((J + m - 1) * RES_M - wy))
            return far_head[T] | (np.hypot(fx, fy) > apart_m)

        def differs(T, I, J):
            return far_head[T] | (np.hypot(I * RES_M - wx, J * RES_M - wy) > apart_m)

        best, found = float(floor), None

        def take(t, i, j):
            nonlocal best, found
            ok = self.allowed(i, j) & differs(t, i, j)
            if ok.any():
                s = self.score_of(t[ok], i[ok], j[ok])
                q = int(np.argmax(s))
                if s[q] > best:
                    best = float(s[q])
                    found = (float(i[ok][q] * RES_M), float(j[ok][q] * RES_M), float(self.th[t[ok][q]]), best)

        m = TOP
        T, I, J = self.first_squares()
        k = may_differ(T, I, J, m)
        T, I, J = T[k], I[k], J[k]
        levels = []
        while T.size:
            ub = self.score_of(T, I, J, self.table.envelope(m))
            top = np.argsort(-ub)[:SEED_CELLS]
            take(*self.leaves(T[top], I[top], J[top], m))
            if found is not None and best >= stop:
                break
            k = ub > best
            levels.append((m, int(k.size), int(k.sum())))
            T, I, J = self.split(T[k], I[k], J[k], m)
            m //= 2
            k = may_differ(T, I, J, m)
            T, I, J = T[k], I[k], J[k]
            if m == 1:
                take(T, I, J)
                break
        if stats is not None:
            stats.update(levels=levels)
        return found


def search(table: RangeTable, A, R, Wt, VX, VY, arm: float, sigma: float, bounds,
           keep: float = 1.25, forbid=(), stats: dict | None = None):
    """Every guess (x, y, heading) on the 5 cm / 2 degree lattice that scores at least
    best / keep, best first, as arrays (X, Y, D, S). (See Matcher for the arguments.)"""
    return Matcher(table, A, R, Wt, VX, VY, arm, sigma, bounds, forbid).within(keep, stats)
