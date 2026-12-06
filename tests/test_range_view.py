"""RANGE 3D: the live state the page reads, the files it needs, and nothing else served."""
import json
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

import support  # noqa: F401  (import paths)
from src.robot import sensors
from src.robot.range_view import FILES, RangeView


class RangeViewTests(unittest.TestCase):
    def test_state_carries_the_pose_the_beams_and_the_arena(self):
        v = RangeView("ultrasonic")
        self.assertIsNone(v.state()["pose"])
        v.beam(30.0, 55.0)
        v.beam(-90.0, sensors.BIG_CM)               # no echo: drawn as a dim ray, no hit
        v.pose(1.0, 2.0, 0.5, 0.9)
        v.drive(0.2, -0.4)
        v.world_map([(1.1, 2.1, 2)])
        v.fitted_map([(0.0, 0.0, 1.0, 0.0)], [(0.5, 0.5, 0.05)])
        s = v.state()
        self.assertEqual(s["pose"]["x"], 1.0)
        self.assertEqual([b[:2] for b in s["beams"]], [[30.0, 0.55], [-90.0, None]])
        self.assertEqual(len(s["cones"]), 14)
        self.assertEqual(s["arm"], 0.0483)   # the HC-SR04 in us_extender (5 mm board, 2026-12-06)
        self.assertEqual(s["blind_half_deg"], sensors.FOV_BLIND_HALF_DEG)
        self.assertEqual(s["cmd"], (0.2, -0.4))
        self.assertEqual(s["map_dots"], [(1.1, 2.1, 2)])
        self.assertEqual(s["ghost_map"]["walls"], [[0.0, 0.0, 1.0, 0.0]])
        self.assertEqual(s["ghost_map"]["cones"], [[0.5, 0.5, 0.05]])

    def test_every_file_the_page_needs_exists(self):
        for path, (f, _ctype) in FILES.items():
            self.assertTrue(f.exists(), path)

    def test_serves_the_page_and_refuses_anything_else(self):
        v = RangeView("lidar")
        v.serve(0)
        port = v._server.server_port
        try:
            with urlopen(f"http://127.0.0.1:{port}/3d") as r:
                self.assertIn(b"RANGE 3D", r.read())
            with urlopen(f"http://127.0.0.1:{port}/state") as r:
                self.assertEqual(json.loads(r.read())["sensor"], "lidar")
            for bad in ("/range3d/../sensors.py", "/etc/passwd", "/range3d/vendor/"):
                with self.assertRaises(HTTPError):
                    urlopen(f"http://127.0.0.1:{port}{bad}")
        finally:
            v.close()


if __name__ == "__main__":
    unittest.main()
