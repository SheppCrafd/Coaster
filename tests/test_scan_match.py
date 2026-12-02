"""The start-up search (scan_match.py) must find exactly what scoring every guess would find.

Its whole point is a guarantee: no guess on the 5 cm / 2 degree lattice scores better than its
answer, and every guess within `keep` of the best is returned (the confidence needs them). These
tests check that guarantee against brute force, and check the range table against plain tracing."""

import math
import random
import tempfile
import unittest
from pathlib import Path

import numpy as np

import support  # noqa: F401
import scan_match as SM  # noqa: E402

ROOM = (1.6, 1.2)
CONES = [(0.55, 0.45), (1.1, 0.8)]
CONE_R = 0.05


def trace(px, py, ang, room=ROOM, cones=CONES, r=CONE_R):
    """A plain, one-ray-at-a-time tracer: the nearest wall or cone along ang from (px, py)."""
    c, s = math.cos(ang), math.sin(ang)
    t = math.inf
    if c > 1e-9:
        t = min(t, (room[0] - px) / c)
    elif c < -1e-9:
        t = min(t, -px / c)
    if s > 1e-9:
        t = min(t, (room[1] - py) / s)
    elif s < -1e-9:
        t = min(t, -py / s)
    for cx, cy in cones:
        ox, oy = px - cx, py - cy
        b = ox * c + oy * s
        disc = b * b - (ox * ox + oy * oy - r * r)
        if disc > 0 and -b - math.sqrt(disc) > 0:
            t = min(t, -b - math.sqrt(disc))
    return t


class _TempCache(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self._old = SM._CACHE_DIR
        SM._CACHE_DIR = Path(self._tmp.name)
        SM._TABLES.clear()

    def tearDown(self):
        SM._CACHE_DIR = self._old
        SM._TABLES.clear()
        self._tmp.cleanup()


class Sliding(unittest.TestCase):
    def test_matches_brute_force(self):
        rng = np.random.default_rng(3)
        a = rng.random((7, 5, 3)).astype(np.float32)
        for axis in (0, 1):
            for w in range(1, 9):
                for fn in (np.minimum, np.maximum):
                    got = SM._sliding(a, w, axis, fn)
                    b = np.moveaxis(a, axis, 0)
                    n = b.shape[0]
                    want = np.stack([fn.reduce(b[[min(i + d, n - 1) for d in range(w)]], axis=0)
                                     for i in range(n)])
                    np.testing.assert_array_equal(got, np.moveaxis(want, 0, axis))


class Table(_TempCache):
    def test_thin_table_matches_plain_tracing(self):
        tab = SM.RangeTable(*ROOM, CONES, CONE_R, [0.0])
        rng = random.Random(1)
        for _ in range(400):
            i, j, a = rng.randrange(1, tab.nx - 1), rng.randrange(1, tab.ny - 1), rng.randrange(360)
            px, py = i * SM.RES_M, j * SM.RES_M
            got = float(tab.E[i + SM.PAD, j + SM.PAD, a])
            self.assertAlmostEqual(got, min(trace(px, py, math.radians(a)), SM._FAR), delta=1e-4)

    def test_beam_table_takes_the_nearest_line_of_the_beam(self):
        fan = list(np.linspace(-14.0, 14.0, 9))
        tab = SM.RangeTable(*ROOM, CONES, CONE_R, fan)
        rng = random.Random(2)
        for _ in range(200):
            i, j, a = rng.randrange(1, tab.nx - 1), rng.randrange(1, tab.ny - 1), rng.randrange(360)
            px, py = i * SM.RES_M, j * SM.RES_M
            want = min(trace(px, py, math.radians(a + f)) for f in fan)
            self.assertAlmostEqual(float(tab.E[i + SM.PAD, j + SM.PAD, a]), want, delta=1e-4)

    def test_table_is_saved_and_reloaded(self):
        SM.RangeTable(*ROOM, CONES, CONE_R, [0.0])
        self.assertEqual(len(list(SM._CACHE_DIR.glob("range_table_*.npy"))), 1)
        again = SM.RangeTable(*ROOM, CONES, CONE_R, [0.0])
        self.assertEqual(again.E.shape, (again.nxp, again.nyp, SM.N_ANG))


class Guarantee(_TempCache):
    """search() against scoring every single guess on the lattice."""

    def brute(self, tab, A, R, Wt, VX, VY, arm, sigma, bounds, forbid):
        i_lo, i_hi = SM.grid_span(bounds[0], bounds[1])
        j_lo, j_hi = SM.grid_span(bounds[2], bounds[3])
        out = []
        for t in range(int(round(360 / SM.LEAF_DEG))):
            th = math.radians(t * SM.LEAF_DEG)
            phi = th + A
            dx = math.cos(th) * VX - math.sin(th) * VY + arm * np.cos(phi)
            dy = math.sin(th) * VX + math.cos(th) * VY + arm * np.sin(phi)
            di = np.clip(np.rint(dx / SM.RES_M), -SM.PAD, SM.PAD).astype(int)
            dj = np.clip(np.rint(dy / SM.RES_M), -SM.PAD, SM.PAD).astype(int)
            ia = np.rint(np.degrees(phi)).astype(int) % SM.N_ANG
            for i in range(i_lo, i_hi + 1):
                for j in range(j_lo, j_hi + 1):
                    x, y = i * SM.RES_M, j * SM.RES_M
                    if any((x - cx) ** 2 + (y - cy) ** 2 < r * r for cx, cy, r in forbid):
                        continue
                    e = tab.E[i + di + SM.PAD, j + dj + SM.PAD, ia]
                    out.append((float((Wt * np.exp(-(e - R) ** 2 / (2 * sigma * sigma))).sum()), i, j, t))
        return out

    def check(self, fan, arm, sigma, seed):
        tab = SM.RangeTable(*ROOM, CONES, CONE_R, fan)
        rng = np.random.default_rng(seed)
        bounds = (0.15, ROOM[0] - 0.15, 0.15, ROOM[1] - 0.15)
        x0, y0, d0 = rng.uniform(0.3, 1.3), rng.uniform(0.3, 0.9), rng.uniform(-math.pi, math.pi)
        K = 40
        A = rng.uniform(-math.pi, math.pi, K)
        oyaw = rng.uniform(-0.3, 0.3, K)
        VX = 0.0835 * np.cos(oyaw) + rng.uniform(-0.02, 0.02, K)
        VY = 0.0835 * np.sin(oyaw) + rng.uniform(-0.02, 0.02, K)
        c, s = math.cos(d0), math.sin(d0)
        px = x0 + c * VX - s * VY + arm * np.cos(d0 + A)
        py = y0 + s * VX + c * VY + arm * np.sin(d0 + A)
        R = tab.ranges(px, py, d0 + A) + rng.normal(0, 0.03, K)
        R[:5] = rng.uniform(0.1, 2.0, 5)                       # a few wild readings
        Wt = np.where(R < 1.0, 6.0, 1.0)
        forbid = [(cx, cy, CONE_R + 0.12) for cx, cy in CONES]
        keep = 1.18
        X, Y, D, S = SM.search(tab, A, R, Wt, VX, VY, arm, sigma, bounds, keep=keep, forbid=forbid)
        allg = self.brute(tab, A, R, Wt, VX, VY, arm, sigma, bounds, forbid)
        best = max(g[0] for g in allg)
        self.assertAlmostEqual(S[0], best, delta=1e-3 * best)
        got = {(round(x / SM.RES_M), round(y / SM.RES_M), round(math.degrees(d) / SM.LEAF_DEG))
               for x, y, d in zip(X, Y, D)}
        must = {(i, j, t) for sc, i, j, t in allg if sc >= best / keep + 1e-3}
        may = {(i, j, t) for sc, i, j, t in allg if sc >= best / keep - 1e-3}
        self.assertTrue(must <= got, f"missed {len(must - got)} guesses within keep")
        self.assertTrue(got <= may, f"returned {len(got - may)} guesses outside keep")

    def test_thin_beam(self):
        for seed in range(3):
            self.check([0.0], 0.0, 0.16, seed)

    def test_lidar_window(self):
        self.check(list(np.linspace(-4, 4, 9)), 0.0, 0.26, 10)

    def test_ultrasonic_beam_and_arm(self):
        self.check(list(np.linspace(-14, 14, 9)), 0.04, 0.26, 20)


if __name__ == "__main__":
    unittest.main()
