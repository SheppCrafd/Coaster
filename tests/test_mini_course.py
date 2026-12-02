"""Small checks for the optional practice arena shared by simulation and robot code."""
import unittest
import math

import support  # noqa: F401

import course  # noqa: E402
import footprint  # noqa: E402
import localize  # noqa: E402
from env import AvoidEnv  # noqa: E402
from render_course_map import build_hero_course  # noqa: E402
from navigator import Navigator  # noqa: E402
from src.robot.range_view import RangeView  # noqa: E402
from src.robot import run_trial  # noqa: E402


class MiniCourse(unittest.TestCase):
    def setUp(self):
        self.spec = course.MINI_COURSE

    def test_geometry_is_buildable(self):
        self.assertEqual((self.spec.length_m, self.spec.width_m), (3.048, 1.8288))
        self.assertEqual(len(self.spec.cones_xy), 7)
        self.assertEqual(self.spec.goal_xy, (2.794, 0.9144))
        hero = course.STANDARD_COURSE
        self.assertAlmostEqual(self.spec.spawn[0] / self.spec.length_m,
                               hero.spawn[0] / hero.length_m)
        self.assertAlmostEqual(self.spec.spawn[1] / self.spec.width_m,
                               hero.spawn[1] / hero.width_m)

    def test_hero_reference_uses_even_inches(self):
        layout, _ = build_hero_course()
        self.assertAlmostEqual(layout.spawn_x, course.STANDARD_COURSE.spawn[0])
        self.assertAlmostEqual(layout.spawn_y, course.STANDARD_COURSE.spawn[1])
        self.assertAlmostEqual(math.degrees(layout.spawn_heading_rad),
                               course.STANDARD_COURSE.spawn[2])
        self.assertAlmostEqual(layout.spawn_x * 39.3701 % 2, 0.0, places=3)
        self.assertAlmostEqual(layout.spawn_y * 39.3701 % 2, 0.0, places=3)

    def test_navigator_uses_the_mini_bounds_and_goal(self):
        nav = Navigator("lidar", room_size=(self.spec.length_m, self.spec.width_m),
                        goal_xy=self.spec.goal_xy)
        self.assertEqual(nav._room_size, (3.048, 1.8288))
        self.assertEqual(nav._goal_xy, self.spec.goal_xy)

    def test_simulator_uses_the_shared_mini_layout(self):
        env = AvoidEnv("lidar", pinned=True, course_mode="mini", localize_on_reset=False)
        env.reset(seed=1)
        world = env.world
        self.assertEqual((world.layout.length_m, world.layout.width_m),
                         (self.spec.length_m, self.spec.width_m))
        self.assertEqual([(c.x, c.y) for c in world.layout.cones], list(self.spec.cones_xy))

    def test_startup_search_covers_the_marked_start(self):
        loc = localize.SpinLocalizer(known_cones=self.spec.cones_xy,
                                     cone_radius=self.spec.cone_radius_m,
                                     room_size=(self.spec.length_m, self.spec.width_m))
        import scan_match
        sx, sy, _ = self.spec.spawn
        for v, size in ((sx, loc._length), (sy, loc._width)):
            lo, hi = scan_match.grid_span(localize._EDGE, size - localize._EDGE)
            self.assertLessEqual(lo * scan_match.RES_M, v + scan_match.RES_M / 2)
            self.assertGreaterEqual(hi * scan_match.RES_M, v - scan_match.RES_M / 2)
        # and the start is not inside the area kept clear around a cone
        self.assertTrue(all(math.hypot(sx - cx, sy - cy) >= self.spec.cone_radius_m + localize._CONE_CLEAR_M
                            for cx, cy in self.spec.cones_xy))

    def test_pi_cli_accepts_the_mini_option(self):
        args = run_trial.build_parser().parse_args(
            ["--sensor", "fake", "--session", "practice", "--run", "01", "--mini-course"]
        )
        self.assertTrue(args.mini_course)

    def test_range_3d_reports_the_mini_arena(self):
        view = RangeView("lidar", course_spec=self.spec)
        state = view.state()
        self.assertEqual(state["room"], [3.048, 1.8288])
        self.assertEqual(len(state["cones"]), 7)
        self.assertEqual(state["goal"][:2], [2.794, 0.9144])

    def test_course_boundaries_and_goal(self):
        self.assertFalse(self.spec.out_of_bounds(1.0, 1.0, 0.0, "lidar"))
        self.assertTrue(self.spec.out_of_bounds(3.1, 1.0, 0.0, "lidar"))
        self.assertTrue(self.spec.in_goal(*self.spec.goal_xy, 0.0, "lidar"))

    def test_marked_start_cannot_drive_straight_to_goal(self):
        sx, sy, _ = self.spec.spawn
        gx, gy = self.spec.goal_xy
        # At least one cone lies inside the physical LiDAR robot's swept radius plus
        # the cone base, so a straight drive from the marked start hits an obstacle.
        line_dists = []
        for cx, cy in self.spec.cones_xy:
            t = ((cx - sx) * (gx - sx) + (cy - sy) * (gy - sy)) / ((gx - sx) ** 2 + (gy - sy) ** 2)
            px, py = sx + t * (gx - sx), sy + t * (gy - sy)
            line_dists.append(math.hypot(cx - px, cy - py))
        self.assertLess(min(line_dists),
                        footprint.bounding_radius("lidar") + self.spec.cone_radius_m)

    def test_cones_are_clear_of_the_target(self):
        gx, gy = self.spec.goal_xy
        for cx, cy in self.spec.cones_xy:
            self.assertGreater(math.hypot(cx - gx, cy - gy),
                               self.spec.goal_radius_m + self.spec.cone_radius_m)


if __name__ == "__main__":
    unittest.main()
