"""Tests for the run-start motor-battery voltage guard."""
import math
import unittest

import support  # noqa: F401  (import paths)
from src.robot.run_trial import battery_voltage_in_range


class BatteryVoltageTests(unittest.TestCase):
    def test_includes_protocol_boundaries(self):
        self.assertTrue(battery_voltage_in_range(7.2))
        self.assertTrue(battery_voltage_in_range(8.0))

    def test_rejects_values_outside_the_protocol_band(self):
        self.assertFalse(battery_voltage_in_range(7.19))
        self.assertFalse(battery_voltage_in_range(8.01))

    def test_rejects_non_finite_values(self):
        self.assertFalse(battery_voltage_in_range(math.nan))
        self.assertFalse(battery_voltage_in_range(math.inf))


if __name__ == "__main__":
    unittest.main()
