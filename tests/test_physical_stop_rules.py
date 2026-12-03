"""Safety-stop rules for physical policy runs."""
import unittest
from unittest import mock

import support  # noqa: F401


class _NearSensor:
    last_scan_latency_ms = 0.0

    def read_stream(self, _dt):
        from sensor_timing import RAW_STOP_CM
        return 0.0, RAW_STOP_CM              # right at the LiDAR's stop distance

    def close(self):
        pass


class _Drive:
    fault = None

    def __init__(self):
        self.stops = 0

    def stop(self):
        self.stops += 1


class _Odom:
    def close(self):
        pass


class PhysicalStopRules(unittest.TestCase):
    def test_raw_nine_centimetre_reading_stops_the_run(self):
        from src.robot import policy_runner as pr

        drive = _Drive()
        with mock.patch.object(pr, "_resolve_startup_pose", return_value=(1.0, 1.0, 0.0, 1.0)):
            tele = pr.run_policy(
                "lidar", sensor_override=_NearSensor(), drive_override=drive,
                odometry_override=_Odom(), motor_feedback=False,
            )
        self.assertEqual(tele["outcome"], "sensor_too_close")
        self.assertGreaterEqual(drive.stops, 1)


if __name__ == "__main__":
    unittest.main()
