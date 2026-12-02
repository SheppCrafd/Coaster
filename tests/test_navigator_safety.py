"""Safety overrides must beat a bad map or pose estimate."""

import math
import unittest

import support  # noqa: F401

from navigator import Navigator, _FEATURE_MAX_TICKS, _Grid


class EmergencyClearance(unittest.TestCase):
    def _action(self, *readings):
        nav = Navigator("lidar")
        nav.new_episode()
        for bearing_deg, distance_cm in readings:
            nav._feed_beam(bearing_deg, distance_cm)
        return nav.action(1.0, 1.0, 0.0, cones=())

    def test_left_obstacle_within_15_cm_stops_and_turns_right(self):
        v, w = self._action((45.0, 15.0))
        self.assertEqual(v, -1.0)
        self.assertLess(w, 0.0)

    def test_right_obstacle_within_15_cm_stops_and_turns_left(self):
        v, w = self._action((-45.0, 14.9))
        self.assertEqual(v, -1.0)
        self.assertGreater(w, 0.0)

    def test_front_obstacle_within_15_cm_stops(self):
        v, w = self._action((0.0, 10.0))
        self.assertEqual(v, -1.0)
        self.assertNotEqual(w, 0.0)

    def test_two_close_sides_turn_toward_the_clearer_one(self):
        v, w = self._action((45.0, 14.0), (-45.0, 10.0))
        self.assertEqual(v, -1.0)
        self.assertGreater(w, 0.0)

    def test_sixteen_cm_side_reading_keeps_normal_motion_available(self):
        v, _w = self._action((45.0, 16.0))
        self.assertGreater(v, -1.0)


class SmoothPathSteering(unittest.TestCase):
    def test_small_path_error_does_not_saturate_the_turn(self):
        nav = Navigator("lidar", goal_xy=(1.20, 1.0 + 0.20 * math.tan(math.radians(30.0))))
        _v, w = nav.action(1.0, 1.0, 0.0, cones=())
        self.assertGreater(w, 0.0)
        self.assertLess(w, 0.60)

    def test_sideways_path_error_does_not_command_a_full_rate_pivot(self):
        nav = Navigator("lidar", goal_xy=(1.0, 1.20))
        _v, w = nav.action(1.0, 1.0, 0.0, cones=())
        self.assertGreater(w, 0.0)
        self.assertLess(w, 0.5)


class FittedGeometryPlanner(unittest.TestCase):
    def test_wall_line_blocks_a_grid_strip(self):
        grid = _Grid((), "lidar", room_size=(2.0, 2.0), walls=((1.0, 0.25, 1.0, 1.75),))
        self.assertFalse(grid.free(*grid.cell(1.0, 1.0)))
        self.assertTrue(grid.free(*grid.cell(0.55, 1.0)))


class WallFeatureRecovery(unittest.TestCase):
    def test_front_wall_turn_needs_two_cones_and_two_walls(self):
        nav = Navigator("lidar", room_size=(2.0, 2.0), goal_xy=(1.5, 1.0))
        wall = ((0.0, 0.0, 0.0, 2.0),)
        v, w = nav.action(0.20, 1.0, math.pi, walls=wall, beam=(0.0, 20.0),
                          seen_cones=1, seen_walls=2)
        self.assertEqual((v, w), (-1.0, 0.60))
        nav.action(0.20, 1.0, math.pi, walls=wall, beam=(90.0, 100.0),
                   seen_cones=2, seen_walls=2)
        self.assertFalse(nav._feature_turn)

    def test_missed_features_cannot_restart_the_scan_timer_forever(self):
        nav = Navigator("lidar", room_size=(2.0, 2.0), goal_xy=(1.5, 1.0))
        wall = ((0.0, 0.0, 0.0, 2.0),)
        for _ in range(_FEATURE_MAX_TICKS + 1):
            nav.action(0.20, 1.0, math.pi, walls=wall, beam=(0.0, 20.0),
                       seen_cones=0, seen_walls=0)
        self.assertFalse(nav._feature_turn)


if __name__ == "__main__":
    unittest.main()
