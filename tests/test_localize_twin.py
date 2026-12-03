"""Start-up must not pick the wrong end of the room when the robot starts close to a wall.

The walls alone look the same after a half-turn about the room's centre, so a pose and its
twin (L - x, W - y, yaw + 180) can be told apart only by the cones. The coarse guess grid is
not symmetric under that half-turn, so near a wall the twin could land on a grid point while
the true pose's nearest grid point scored badly and was never refined. Eval seed 10106 (LiDAR,
random course) did exactly that: the true pose scored higher once refined, but the solver
never looked there, so the robot drove toward a goal 5.6 m from where it thought it was until
the time ran out."""

import math
import unittest

import support  # noqa: F401
import eval as sim_eval  # noqa: E402


class HalfTurnTwin(unittest.TestCase):
    def test_search_lattice_reaches_every_wall_alike(self):
        # Every legal start (the axle 0.20 m or more from each wall) has a guess within half a
        # grid step on each axis, near the top and right walls as much as the bottom and left.
        # (The old coarse grid stopped 43 cm short of the top wall.)
        import scan_match
        from localize import _EDGE
        for size in (6.096, 3.6576):
            lo, hi = scan_match.grid_span(_EDGE, size - _EDGE)
            lattice = [k * scan_match.RES_M for k in range(lo, hi + 1)]
            for x in [0.20 + k * 0.007 for k in range(int((size - 0.40) / 0.007) + 1)]:
                self.assertLessEqual(min(abs(x - g) for g in lattice), scan_match.RES_M / 2 + 1e-9)

    def test_eval_seed_10184_near_the_top_wall_is_not_flipped(self):
        # 20 cm from the top wall: the old grid's closest guess was 23 cm away.
        self._two_sweeps(10184)

    def test_eval_seed_10106_two_sweeps_are_not_flipped(self):
        self._two_sweeps(10106)

    def test_ultrasonic_seed_10032_wrong_pose_is_not_trusted(self):
        # A third place ties the winner here (the wide beam blurs the scan). The old one-rival
        # check reported 0.79 for a pose 2.6 m off, so the robot drove off from the wrong spot.
        from localize import STARTUP_CONF_MIN
        _env, w = support.make_world("sonar", seed=10032)
        x, y = w.x, w.y
        known = sim_eval._known_cones_xy(w)
        loc = sim_eval._spin_acquire(w, known)
        loc = sim_eval._spin_acquire(w, known, loc=loc)
        got = loc.solve()
        if got is not None and got[3] >= STARTUP_CONF_MIN:
            self.assertLess(math.hypot(got[0] - x, got[1] - y), 0.20, f"trusted a wrong pose {got}")

    def test_ultrasonic_corner_close_call_is_settled_by_exact_tracing(self):
        # Stress seed 30140 (edge starts): in a corner, two poses 17 cm and 10 degrees apart tied in
        # the 5 cm table, and the wrong one was taken with confidence 0.75. Exact tracing of both
        # nearby peaks shows the true one is better.
        import random
        import loc_stress
        cls = loc_stress._edge_env_class()
        env = cls("sonar", pinned=False, course_mode="random", localize_on_reset=False)
        cls.edge_rng = random.Random(30140 * 7919 + 13)
        env.reset(seed=30140)
        w = env.world
        loc = sim_eval._spin_acquire(w, sim_eval._known_cones_xy(w))
        got = loc.solve()
        self.assertLess(math.hypot(got[0] - w.x, got[1] - w.y), 0.08, f"solved {got}")
        # 10 degrees, not 5: since 2026-12-03 the sim's AS5600 has its off-centre-magnet error (up to
        # 3 degrees, once and twice per turn) and the servo lumps and snags, which bend the ultrasonic's
        # angles. The wrong pose this guards against was 17 cm away (the check above).
        self.assertLess(abs((got[2] - w.yaw + math.pi) % (2 * math.pi) - math.pi), math.radians(10))

    def _two_sweeps(self, seed):
        _env, w = support.make_world("lidar", seed=seed)
        x, y = w.x, w.y                                     # 30 cm from the end wall, facing it
        known = sim_eval._known_cones_xy(w)
        loc = sim_eval._spin_acquire(w, known)
        loc = sim_eval._spin_acquire(w, known, loc=loc)     # the two still sweeps of start-up
        got = loc.solve()
        self.assertIsNotNone(got)
        err = math.hypot(got[0] - x, got[1] - y)
        self.assertLess(err, 0.20, f"solved {got}, truth {(x, y, w.yaw)}")


if __name__ == "__main__":
    unittest.main()
