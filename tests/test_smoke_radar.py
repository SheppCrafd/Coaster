"""Hardware-independent tests for the shared LiDAR/ultrasonic radar data feed."""
import importlib.util
import json
import sys
import threading
import time
from http.server import ThreadingHTTPServer
import unittest
from pathlib import Path
from types import SimpleNamespace
from urllib.request import urlopen
from unittest.mock import patch

import support  # noqa: F401  (import paths)

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))
RADAR_PATH = REPO / "hardware" / "smoke-tests" / "radar.py"
SPEC = importlib.util.spec_from_file_location("smoke_radar", RADAR_PATH)
radar_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(radar_module)


class RadarDataTests(unittest.TestCase):
    def test_ultrasonic_reads_legacy_sensor_api_and_refreshes_timestamp_on_new_sample(self):
        class LegacySensor:
            readings = iter([(35.0, 40.0), (35.0, 40.0), (36.0, 41.0)])

            def read_stream(self):
                return next(self.readings)

        radar = radar_module.Radar.__new__(radar_module.Radar)
        radar.device = LegacySensor()
        radar._last_sonar_sample = None
        radar._last_sonar_sample_at = None
        radar._last_ping_at = None

        with patch.object(radar_module.time, "monotonic", side_effect=[10.0, 20.0]):
            first = radar._read_sonar_sample()
            repeated = radar._read_sonar_sample()
            next_ping = radar._read_sonar_sample()

        self.assertEqual(first, (35.0, 40.0, 10.0))
        self.assertEqual(repeated, (35.0, 40.0, 10.0))
        self.assertEqual(next_ping, (36.0, 41.0, 20.0))

    def test_legacy_ultrasonic_samples_are_added_to_the_cloud(self):
        class LegacySensor:
            def read_stream(self, dt=0.02):
                return 42.0, 55.0

        class StopAfterWait:
            stopped = False

            def is_set(self):
                return self.stopped

            def wait(self, _timeout):
                self.stopped = True

        radar = radar_module.Radar.__new__(radar_module.Radar)
        radar.sensor_name = "ultrasonic"
        radar.device = radar.sensor = LegacySensor()
        radar._lock = threading.Lock()
        radar._cloud = {}
        radar._stream = []
        radar._last_ping_at = None
        radar._last_sonar_sample = None
        radar._last_sonar_sample_at = None
        radar._stopping = StopAfterWait()

        with patch.object(radar_module.time, "monotonic", return_value=25.0):
            radar._scan_loop()

        self.assertEqual(radar._cloud, {42: (55.0, 25.0)})
        # the same reading also went to the position finder
        self.assertEqual(radar._stream, [(42.0, 55.0)])

    def test_ultrasonic_uses_timestamped_sensor_api_when_available(self):
        radar = radar_module.Radar.__new__(radar_module.Radar)
        radar.device = SimpleNamespace(
            latest_reading=lambda: (45.0, 52.0, 123.0),
        )

        self.assertEqual(radar._read_sonar_sample(), (45.0, 52.0, 123.0))

    def test_lidar_uses_the_calibrated_offset_from_sensors_py(self):
        # One copy of the offset only: recalibrating sensors.py must move the radar too.
        with patch.object(radar_module.sensors.lidar_ld19, "LD19") as lidar, \
                patch.object(radar_module.sensors, "LIDAR_FORWARD_OFFSET_DEG", 12.5):
            radar = radar_module.Radar("lidar")

        lidar.assert_called_once_with(
            radar_module.sensors.LIDAR_PORT,
            forward_offset_deg=12.5,
        )
        self.assertIs(radar.device, lidar.return_value)
        self.assertEqual(radar.max_range_cm, 1200)
        self.assertFalse(hasattr(radar_module, "LIDAR_FORWARD_OFFSET_DEG"))

    def test_ultrasonic_points_outlive_one_full_turn_of_the_head(self):
        # A point must still be on screen when the head comes round to refresh it,
        # even with the servo at the slow end of what was measured (0.91 turns/s).
        slowest_turn_s = 1.0 / (0.85 * radar_module.sensors.SONAR_SPIN_HZ)
        self.assertGreater(radar_module.SONAR_FRESHNESS_S, slowest_turn_s)

    def test_cloud_is_emitted_in_order_with_stale_and_no_echo_points_invalid(self):
        now = time.monotonic()
        cloud = {
            0: (55.0, now),
            1: (80.0, now - 2.0),
            2: (radar_module.sensors.BIG_CM, now),
        }

        points = radar_module.format_cloud(
            cloud, now, freshness_s=1.2,
            no_echo_cm=radar_module.sensors.BIG_CM,
        )

        self.assertEqual(len(points), 360)
        self.assertEqual((points[0]["angle"], points[-1]["angle"]), (-180, 179))
        self.assertEqual(points[180], {"angle": 0, "distance": 55.0, "valid": True})
        self.assertEqual(points[181], {"angle": 1, "distance": None, "valid": False})
        self.assertEqual(points[182], {"angle": 2, "distance": None, "valid": False})

    def test_ultrasonic_feed_uses_a_thread_safe_snapshot_of_ping_data(self):
        now = time.monotonic()
        radar = radar_module.Radar.__new__(radar_module.Radar)
        radar.sensor_name = "ultrasonic"
        radar.freshness_s = 1.2
        radar.no_echo_cm = radar_module.sensors.BIG_CM
        radar._lock = threading.Lock()
        radar._cloud = {45: (73.0, now)}

        points = radar.get_data()

        point = points[225]
        self.assertEqual(point, {"angle": 45, "distance": 73.0, "valid": True})

    def test_lidar_feed_uses_recent_driver_samples(self):
        radar = radar_module.Radar.__new__(radar_module.Radar)
        radar.sensor_name = "lidar"
        radar.freshness_s = 0.25
        radar.no_echo_cm = radar_module.sensors.BIG_CM
        radar.device = type(
            "FakeLidar",
            (),
            {"sample": lambda _self, angle, **_kwargs: 61.0 if angle == -90 else 1200.0},
        )()

        points = radar.get_data()

        self.assertEqual(points[90], {"angle": -90, "distance": 61.0, "valid": True})
        self.assertFalse(points[0]["valid"])

    def test_ultrasonic_web_page_has_same_zoomable_radar_and_serves_scan_data(self):
        points = [{"angle": 0, "distance": 52.0, "valid": True}]
        server = ThreadingHTTPServer(("127.0.0.1", 0), radar_module.Handler)
        server.radar = SimpleNamespace(
            sensor_name="ultrasonic",
            max_range_cm=400,
            get_data=lambda: points,
        )
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()

        try:
            base_url = f"http://127.0.0.1:{server.server_port}"
            with urlopen(base_url) as response:
                page = response.read().decode("utf-8")
            with urlopen(base_url + "/data") as response:
                data = json.loads(response.read())

            self.assertIn("ULTRASONIC / LIVE RADAR", page)
            self.assertIn("const MAX_RANGE = 400;", page)
            self.assertIn('addEventListener("wheel"', page)
            self.assertIn('addEventListener("pointermove"', page)
            self.assertEqual(data, points)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=1.0)


def _ray_cm(x, y, a, course):
    """The distance from (x, y) along direction a to the first wall or cone, in cm."""
    import math
    dx, dy = math.cos(a), math.sin(a)
    best = []
    for t in ((-x / dx if dx < 0 else (course.COURSE_LEN_X - x) / dx) if dx else 1e9,
              (-y / dy if dy < 0 else (course.COURSE_WID_Y - y) / dy) if dy else 1e9):
        best.append(t)
    r = course.CONE_RADIUS_M
    for cx, cy in course.CONES_XY:
        fx, fy = x - cx, y - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - r * r)
        if disc >= 0 and -b - math.sqrt(disc) > 0:
            best.append(-b - math.sqrt(disc))
    return min(best) * 100.0


class RoomMapTests(unittest.TestCase):
    def bare_radar(self, sensor_name="lidar"):
        radar = radar_module.Radar.__new__(radar_module.Radar)
        radar.sensor_name = sensor_name
        radar._lock = threading.Lock()
        radar._pose = None
        radar._windows = 0
        return radar

    def test_finds_a_known_spot_from_one_window_of_lidar_readings(self):
        import math
        course = radar_module.course
        from localize import LIDAR_FWD_M
        x, y, yaw = 2.0, 1.6, math.radians(30)
        # The LD19 sits LIDAR_FWD_M ahead of the axle, so its lines start there. (Tracing them
        # from the axle made data no real robot could produce, and the answer came out 6 cm off
        # and just under the confidence bar.)
        sx, sy = x + LIDAR_FWD_M * math.cos(yaw), y + LIDAR_FWD_M * math.sin(yaw)
        # One window of the robot's stream: 80 readings (1.6 s at 50 Hz), 9 degrees apart.
        n = int(round(radar_module.SPIN_SECONDS / radar_module.STREAM_DT_S))
        readings = []
        for k in range(n):
            bearing = (k * 9.0 + 180.0) % 360.0 - 180.0
            readings.append((bearing, _ray_cm(sx, sy, yaw + math.radians(bearing), course)))

        radar = self.bare_radar()
        best, finished = radar.locate_once(radar.new_localizer(), readings, None)

        self.assertTrue(finished)
        bx, by, byaw, conf = best
        self.assertLess(math.hypot(bx - x, by - y), 0.10)
        self.assertLess(abs((byaw - yaw + math.pi) % (2 * math.pi) - math.pi), math.radians(4))
        self.assertGreaterEqual(conf, radar_module.STARTUP_CONF_MIN)
        pose = radar.get_pose()["pose"]
        self.assertAlmostEqual(pose["x"], bx)

    def test_unsure_answers_add_windows_up_to_the_startup_limit(self):
        radar = self.bare_radar("ultrasonic")
        loc = SimpleNamespace(feed=lambda *a: None, solve=lambda: (1.0, 1.0, 0.0, 0.2))
        best = None
        for window in range(1, radar_module.STARTUP_MAX_WINDOWS):
            best, finished = radar.locate_once(loc, [], best)
            self.assertFalse(finished)
            self.assertIsNone(radar.get_pose()["pose"])          # nothing shown until it is done
        best, finished = radar.locate_once(loc, [], best)
        self.assertTrue(finished)
        pose = radar.get_pose()
        self.assertEqual(pose["windows"], radar_module.STARTUP_MAX_WINDOWS)
        self.assertEqual(pose["pose"]["conf"], 0.2)                # shown, marked unsure on the page

    def test_pose_feed_carries_the_room_and_cones_and_is_served(self):
        radar = self.bare_radar()
        radar.max_range_cm = 1200
        info = radar.get_pose()
        self.assertEqual(info["room"], [radar_module.course.COURSE_LEN_X, radar_module.course.COURSE_WID_Y])
        self.assertEqual(len(info["cones"]), 14)
        self.assertIsNone(info["pose"])

        server = ThreadingHTTPServer(("127.0.0.1", 0), radar_module.Handler)
        server.radar = radar
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with urlopen(f"http://127.0.0.1:{server.server_port}/pose") as response:
                self.assertEqual(json.loads(response.read())["cones"], info["cones"])
            with urlopen(f"http://127.0.0.1:{server.server_port}/") as response:
                self.assertIn("WHERE IT THINKS IT IS", response.read().decode("utf-8"))
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=1.0)


if __name__ == "__main__":
    unittest.main()
