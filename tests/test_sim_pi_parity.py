"""The physical Hero/Mini map must be exactly the map given to the simulator controller."""

import unittest

import support  # noqa: F401

import course
from env import AvoidEnv
from eval import _known_cone_radius, _known_cones_xy, _planner_cones


class SimPiMapParity(unittest.TestCase):
    def test_hero_uses_the_shared_robot_course_not_the_sim_layout(self):
        env = AvoidEnv("lidar", pinned=False, course_mode="hero", localize_on_reset=False)
        env.reset(seed=10000)
        self.assertEqual(_known_cones_xy(env.world), list(course.STANDARD_COURSE.cones_xy))
        self.assertEqual(_known_cone_radius(env.world), course.STANDARD_COURSE.cone_radius_m)
        self.assertEqual(_planner_cones(env.world),
                         [(x, y, course.STANDARD_COURSE.cone_radius_m)
                          for x, y in course.STANDARD_COURSE.cones_xy])

    def test_mini_uses_the_shared_robot_course_not_the_sim_layout(self):
        env = AvoidEnv("lidar", pinned=False, course_mode="mini", localize_on_reset=False)
        env.reset(seed=10000)
        self.assertEqual(_known_cones_xy(env.world), list(course.MINI_COURSE.cones_xy))
        self.assertEqual(_known_cone_radius(env.world), course.MINI_COURSE.cone_radius_m)


if __name__ == "__main__":
    unittest.main()
