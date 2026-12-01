"""The scan matcher must trace from the same physical sensor origin as the robot."""

import unittest

import numpy as np

import support  # noqa: F401
from localize import SpinLocalizer  # noqa: E402


class SensorOrigin(unittest.TestCase):
    @staticmethod
    def predicted_range(loc, bearing_deg):
        score, inliers = loc._predict(
            np.array([1.0]), np.array([1.0]), np.array([0.0]),
            np.radians(np.array([bearing_deg])), np.array([1.0]), np.array([False]),
        )
        return score[0], inliers[0]

    def test_lidar_prediction_starts_at_the_forward_pedestal(self):
        loc = SpinLocalizer(beam_half_deg=4.0, known_cones=[], room_size=(2.0, 2.0))
        score, inliers = self.predicted_range(loc, 0.0)
        # With R=1.0, the 8.35 cm forward pedestal must produce a non-perfect fit to
        # the east wall (the predicted range is 0.9165 m, not 1.0 m).
        self.assertLess(score, 0.99)
        self.assertEqual(inliers, 1.0)

    def test_sonar_prediction_includes_its_rotating_arm(self):
        loc = SpinLocalizer(beam_half_deg=14.0, known_cones=[], room_size=(2.0, 2.0))
        score, inliers = self.predicted_range(loc, 90.0)
        # At +90 degrees the arm moves the transducer 4 cm toward the north wall, so a
        # 1 m reading cannot be a perfect centre-origin match.
        self.assertLess(score, 0.99)
        self.assertEqual(inliers, 1.0)


if __name__ == "__main__":
    unittest.main()
