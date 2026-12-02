"""The persistent raw-dot map must use the robot's IMU/odometry pose, not body-frame dots."""

import math
import unittest

import support  # noqa: F401

from perception import FeatureSightings, FittedCourseMap, WorldMap


class WorldMapTests(unittest.TestCase):
    def test_pose_heading_turns_a_raw_dot_into_the_room_frame(self):
        world = WorldMap("lidar", bounds=(0.0, 4.0, 0.0, 4.0))
        world.feed(0.0, 100.0, 1.0, 1.0, math.pi / 2.0)
        x, y, hits = world.points()[0]
        self.assertAlmostEqual(x, 1.0, places=5)
        self.assertAlmostEqual(y, 1.0 + 0.0835 + 1.0, places=5)
        self.assertEqual(hits, 1)

    def test_same_viewpoint_within_two_point_five_degrees_redraws_one_dot(self):
        world = WorldMap("lidar", bounds=(0.0, 4.0, 0.0, 4.0))
        world.feed(0.0, 100.0, 1.0, 1.0, 0.0)
        world.feed(2.4, 100.0, 1.0, 1.0, 0.0)
        self.assertEqual(len(world.points()), 1)
        self.assertEqual(world.points()[0][2], 2)
        world.feed(2.6, 100.0, 1.0, 1.0, 0.0)
        self.assertEqual(len(world.points()), 2)

    def test_fitted_course_moves_walls_and_circles_not_raw_dots(self):
        fitted = FittedCourseMap((0.0, 4.0, 0.0, 3.0), [(1.0, 1.0, 0.05), (3.0, 2.0, 0.05)])
        # Dots on all four walls, made from a slightly shifted/turned/expanded copy of the
        # measured map.  This is exactly the input shape from the persistent world map.
        scale, turn, tx, ty = 1.004, math.radians(0.4), 0.012, -0.009
        c, s = math.cos(turn), math.sin(turn)

        def moved(x, y):
            return scale * (c * x - s * y) + tx, scale * (s * x + c * y) + ty

        dots = []
        for x in (0.4, 0.9, 1.4, 1.9, 2.4, 2.9, 3.4):
            dots.extend((moved(x, 0.0), moved(x, 3.0)))
        for y in (0.4, 0.9, 1.4, 1.9, 2.4):
            dots.extend((moved(0.0, y), moved(4.0, y)))

        self.assertTrue(fitted.fit(dots))
        _scale, _turn, _tx, _ty, updates = fitted.state()
        self.assertEqual(updates, 1)
        self.assertNotEqual((_scale, _turn, _tx, _ty), (1.0, 0.0, 0.0, 0.0))
        self.assertEqual(len(fitted.walls()), 4)
        self.assertEqual(len(fitted.cones()), 2)
        self.assertEqual(fitted.cones()[0][2], fitted.cones()[1][2])

    def test_fitted_course_refines_a_cone_radius_without_moving_the_room(self):
        fitted = FittedCourseMap((0.0, 4.0, 0.0, 4.0), [(2.0, 2.0, 0.10)])
        dots = [(2.0 + 0.125 * math.cos(math.tau * k / 32.0),
                 2.0 + 0.125 * math.sin(math.tau * k / 32.0)) for k in range(32)]
        self.assertFalse(fitted.fit(dots))     # no wall evidence: the room correctly stays fixed
        self.assertEqual(fitted.state()[-1], 0)
        self.assertGreater(fitted.cones()[0][2], 0.10)

    def test_feature_sightings_need_matching_live_cone_and_wall_rays(self):
        seen = FeatureSightings("lidar", [(2.0, 2.0, 0.05)], (0.0, 4.0, 0.0, 4.0))
        seen.feed(0.0, 86.65, 1.0, 2.0, 0.0)      # near face of the cone
        seen.feed(90.0, 200.0, 1.0, 2.0, 0.0)     # north wall
        self.assertEqual(seen.counts(), (1, 1))

if __name__ == "__main__":
    unittest.main()
