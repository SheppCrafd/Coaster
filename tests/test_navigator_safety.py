"""Safety overrides must beat a bad map or pose estimate."""

import math
import unittest

import support  # noqa: F401

from navigator import Navigator, _Grid, _astar, _line_clear, _smooth_path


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
        self.assertLess(w, 0.16)

    def test_sideways_path_error_is_still_a_gentle_following_turn(self):
        nav = Navigator("lidar", goal_xy=(1.0, 1.20))
        _v, w = nav.action(1.0, 1.0, 0.0, cones=())
        self.assertGreater(w, 0.0)
        self.assertLessEqual(w, 0.16)

    def test_larger_heading_error_increases_turn_smoothly(self):
        nav_small = Navigator("lidar", goal_xy=(2.0, 1.0 + math.tan(math.radians(10.0))))
        nav_large = Navigator("lidar", goal_xy=(2.0, 1.0 + math.tan(math.radians(30.0))))
        for _ in range(10):
            _v, small = nav_small.action(1.0, 1.0, 0.0, cones=(), dt=0.02)
            _v, large = nav_large.action(1.0, 1.0, 0.0, cones=(), dt=0.02)
        self.assertGreater(large, small)
        self.assertGreater(small, 0.0)

    def test_replan_turns_change_gradually(self):
        nav = Navigator("lidar", goal_xy=(1.0, 2.5))
        _v, first = nav.action(1.0, 1.0, 0.0, cones=(), dt=0.02)
        _v, second = nav.action(1.0, 1.0, math.pi, cones=(), dt=0.02)
        self.assertLessEqual(abs(second - first), 0.75 * 0.02 + 1e-9)

    def test_close_obstacle_bypasses_gentle_turn_limit(self):
        nav = Navigator("lidar", goal_xy=(1.0, 2.5))
        nav.action(1.0, 1.0, 0.0, cones=(), dt=0.02)
        nav._feed_beam(45.0, 14.0)
        v, w = nav.action(1.0, 1.0, 0.0, cones=(), dt=0.02)
        self.assertEqual(v, -1.0)
        self.assertEqual(w, -1.0)


class PathGeometry(unittest.TestCase):
    def test_shortcuts_keep_the_full_body_clearance(self):
        # The cone lies directly between the start and target, so a valid route must bend
        # around its full-body keep-out.  Every shortcut segment is checked against that same
        # grid rather than merely drawing a nice-looking diagonal.
        grid = _Grid(((2.0, 1.0, 0.05),), "lidar", room_size=(4.0, 2.0))
        raw = _astar(grid, grid.cell(0.5, 1.0), grid.cell(3.5, 1.0))
        smooth = _smooth_path(grid, raw)
        self.assertLess(len(smooth), len(raw))
        self.assertTrue(all(_line_clear(grid, a, b) for a, b in zip(smooth, smooth[1:])))


if __name__ == "__main__":
    unittest.main()
