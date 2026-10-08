"""Checks the ultrasonic head's direction rules: anticlockwise is positive and straight ahead is 0, whichever
way the AS5600 counts and however the calibration found it was mounted."""
import unittest

import support  # noqa: F401  (import paths)
from src.robot import calibrate
from src.robot import sensors as S


def counts(deg):
    return int(round(deg * 4096 / 360.0)) % 4096


class SonarBearing(unittest.TestCase):
    def test_offset_from_calibration_reads_zero_dead_ahead_for_either_sign(self):
        for sign in (1, -1):
            for raw_ahead in (0, 421, 1500, 2048, 4000):
                # what `calibrate sonar-offset` prints with this sign in effect
                offset = S.sonar_bearing(raw_ahead, sign=sign, offset_deg=0.0)
                self.assertAlmostEqual(S.sonar_bearing(raw_ahead, sign=sign, offset_deg=offset),
                                       0.0, places=6, msg=f"sign {sign}, raw {raw_ahead}")

    def test_counter_clockwise_hand_turn_reads_plus_90(self):
        # the magnet can be mounted so that the raw count rises or falls when turned anticlockwise
        for raw_dir in (1, -1):
            r0 = 700
            r1 = (r0 + raw_dir * counts(90.0)) % 4096
            sign = calibrate.direction_sign(r0, r1)
            offset = S.sonar_bearing(r0, sign=sign, offset_deg=0.0)   # r0 is straight ahead
            self.assertAlmostEqual(S.sonar_bearing(r1, sign=sign, offset_deg=offset), 90.0, delta=0.1)

    def test_direction_sign_takes_the_short_way_across_zero(self):
        self.assertEqual(calibrate.direction_sign(4000, 100), 1)      # 196 counts upward, passing through 0
        self.assertEqual(calibrate.direction_sign(100, 4000), -1)

    def test_bearing_stays_in_range(self):
        for raw in range(0, 4096, 37):
            for sign in (1, -1):
                b = S.sonar_bearing(raw, sign=sign, offset_deg=123.4)
                self.assertGreaterEqual(b, -180.0)
                self.assertLess(b, 180.0)


if __name__ == "__main__":
    unittest.main()
