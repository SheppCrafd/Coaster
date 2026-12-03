"""Calibration must be SAVED, not just printed: one file, read by the robot and the simulation."""

import json
import tempfile
import unittest
from pathlib import Path

import support  # noqa: F401
from src.robot import calibration  # noqa: E402


class Saved(unittest.TestCase):
    def test_save_keeps_other_values_and_dates_the_new_one(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "calibration.json"
            p.write_text(json.dumps({"ENC_CPR": 1440.0, "GYRO_SIGN": 1, "_measured": {}}), encoding="utf-8")
            calibration.save({"ENC_CPR": 523.4}, path=p)
            data = calibration.load(p)
            self.assertEqual(data["ENC_CPR"], 523.4)
            self.assertEqual(data["GYRO_SIGN"], 1)
            self.assertIn("ENC_CPR", data["_measured"])
            self.assertIn("GYRO_SIGN", calibration.unmeasured(p))
            self.assertNotIn("ENC_CPR", calibration.unmeasured(p))

    def test_the_modules_read_the_file(self):
        import odometry
        from src.robot import motors, sensors
        cal = calibration.load()
        self.assertEqual(odometry.ENC_CPR, float(cal["ENC_CPR"]))
        self.assertEqual(odometry.GYRO_SIGN, int(cal["GYRO_SIGN"]))
        self.assertEqual(motors.DRIVE_SPEED, float(cal["DRIVE_SPEED"]))
        self.assertEqual(sensors.SONAR_SPIN_SIGN, int(cal["SONAR_SPIN_SIGN"]))

    def test_lidar_arrow_reads_left(self):
        # The LD19's arrow (its 0 degrees) is mounted pointing 90 degrees left, the only way it fits.
        from src.robot import lidar_ld19, sensors
        self.assertAlmostEqual(lidar_ld19.robot_bearing(0.0, sensors.LIDAR_FORWARD_OFFSET_DEG), 90.0)

    def test_the_simulation_uses_the_calibrated_encoder(self):
        import math
        import odometry
        _env, w = support.make_world("lidar", seed=1)
        self.assertAlmostEqual(w.dyn.enc_m_per_count, 2 * math.pi * odometry.WHEEL_RADIUS_M / odometry.ENC_CPR)


if __name__ == "__main__":
    unittest.main()
