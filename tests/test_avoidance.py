"""Unit tests for the frozen reference avoidance behavior."""
import unittest
from unittest.mock import Mock, patch

import support  # noqa: F401  (import paths)
from src.robot import avoidance


class DecisionTests(unittest.TestCase):
    def test_decide_moves_forward_only_when_front_is_clear(self):
        self.assertEqual(avoidance.decide(30.01, 0.0, 0.0), "forward")
        self.assertEqual(avoidance.decide(30.0, 0.0, 0.0), "left")

    def test_decide_turns_toward_the_more_open_side(self):
        self.assertEqual(avoidance.decide(20.0, 80.0, 60.0), "left")
        self.assertEqual(avoidance.decide(20.0, 60.0, 80.0), "right")
        self.assertEqual(avoidance.decide(20.0, 60.0, 60.0), "left")

    def test_sectors_include_zone_edges_and_take_the_nearest_return(self):
        pairs = [
            (-20, 50), (20, 40), (0, 45),
            (30, 70), (90, 60), (45, 80),
            (-30, 55), (-90, 65), (-45, 75),
            (21, 1),
        ]
        self.assertEqual(avoidance.sectors(pairs), (40, 60, 55))

    def test_empty_scan_reports_open_space_in_each_sector(self):
        self.assertEqual(avoidance.sectors([]), (400.0, 400.0, 400.0))


class RunTests(unittest.TestCase):
    def test_run_dispatches_actions_reports_latency_and_stops(self):
        sensor = Mock()
        sensor.read.side_effect = [(31.0, 0.0, 0.0), (20.0, 40.0, 0.0), (20.0, 0.0, 40.0)]
        sensor.last_scan_latency_ms = 20.0
        drive = Mock()
        seen = []
        ticks = [0.0, 0.0, 0.1, 0.2, 1.0, 1.0]

        with patch("time.perf_counter", side_effect=ticks):
            result = avoidance.run(
                sensor, drive, timeout_s=0.5,
                on_step=lambda readings, action: seen.append((readings, action)),
            )

        drive.forward.assert_called_once_with()
        drive.pivot_left.assert_called_once_with()
        drive.pivot_right.assert_called_once_with()
        drive.stop.assert_called_once_with()
        self.assertEqual([action for _readings, action in seen],
                         ["forward", "left", "right"])
        self.assertEqual(result["turns"], 2)
        self.assertEqual(result["scan_latency_ms"], 20.0)


if __name__ == "__main__":
    unittest.main()
