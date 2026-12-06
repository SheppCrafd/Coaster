"""The ultrasonic head sweeps the shared field of view back and forth and never goes round the
back, where the extender would bonk the AS5600 gantry (2026-12-06). Robot and simulation share the
turn-round rule (sensor_timing.sweep_direction)."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "src" / "robot", ROOT / "sim", ROOT / "sim" / "rl"):
    sys.path.insert(0, str(p))

from sensor_timing import SONAR_SWEEP_FROM_DEG, SONAR_SWEEP_TO_DEG, sweep_direction  # noqa: E402


class SweepRule(unittest.TestCase):
    def test_turns_round_at_the_edges_and_keeps_going_inside(self):
        self.assertEqual(sweep_direction(SONAR_SWEEP_TO_DEG + 1, 1), -1)
        self.assertEqual(sweep_direction(SONAR_SWEEP_FROM_DEG - 1, -1), 1)
        self.assertEqual(sweep_direction(0.0, 1), 1)
        self.assertEqual(sweep_direction(0.0, -1), -1)

    def test_from_behind_it_goes_back_the_short_way(self):
        self.assertEqual(sweep_direction(170.0, 1), -1)     # left of straight behind: back clockwise
        self.assertEqual(sweep_direction(-170.0, -1), 1)    # right of it: back anticlockwise


class SimHead(unittest.TestCase):
    def test_simulated_head_sweeps_and_never_reaches_the_gantry(self):
        import domain_randomization as dr
        import numpy as np
        from env import AvoidEnv
        for seed in range(6):
            env = AvoidEnv(sensor="sonar", seed=seed, course_mode="mini")
            env.reset(seed=seed)
            w = env.world
            lo, hi, flips, last = 999.0, -999.0, 0, w._head_dir
            for _ in range(500):                      # 10 s
                env.step(np.zeros(env.action_space.shape, dtype=np.float32))
                b = w.bearing_deg
                lo, hi = min(lo, b), max(hi, b)
                if w._head_dir != last:
                    flips, last = flips + 1, w._head_dir
            self.assertLess(hi, 140.0, f"seed {seed}: went to {hi:.0f}")
            self.assertGreater(lo, -115.0, f"seed {seed}: went to {lo:.0f}")
            self.assertLess(hi, 180.0)
            self.assertGreater(flips, 12, "it should turn round about twice a second")
            self.assertLess(SONAR_SWEEP_TO_DEG - 5, hi)
            self.assertGreater(SONAR_SWEEP_FROM_DEG + 5, lo)


if __name__ == "__main__":
    unittest.main()
