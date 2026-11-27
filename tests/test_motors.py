"""Hardware-independent tests for wheel-drive commands."""
import sys
import types
import unittest
from unittest.mock import Mock, patch

import support  # noqa: F401  (import paths)
from src.robot import motors as M


class DriveTests(unittest.TestCase):
    def setUp(self):
        self.robot = Mock()
        self.robot_factory = Mock(return_value=self.robot)
        self.left_motor, self.right_motor = Mock(name="left"), Mock(name="right")
        self.motor_factory = Mock(side_effect=[self.left_motor, self.right_motor])
        self.gpiozero = types.SimpleNamespace(Robot=self.robot_factory, Motor=self.motor_factory)
        with patch.dict(sys.modules, {"gpiozero": self.gpiozero}):
            self.drive = M.Drive()

    def test_hardware_drive_uses_configured_motor_pins(self):
        # Each motor gets its two direction pins and its enable (PWM) pin, so the L298N's
        # ENA/ENB jumpers can stay off and the speed really is set by PWM.
        self.assertEqual(self.motor_factory.call_count, 2)
        for call, pins in zip(self.motor_factory.call_args_list, (M.LEFT, M.RIGHT)):
            self.assertEqual(call.kwargs, {"forward": pins[0], "backward": pins[1],
                                           "enable": pins[2], "pwm": True})
        self.robot_factory.assert_called_once_with(left=self.left_motor, right=self.right_motor)

    def test_forward_applies_trims_and_clamps_motor_power(self):
        with patch.object(M, "LEFT_TRIM", 1.5), patch.object(M, "RIGHT_TRIM", 0.5):
            self.drive.forward(0.8)
            self.assertEqual(self.robot.value, (1.0, 0.4))

            self.drive.forward(-0.2)
            self.assertEqual(self.robot.value, (0.0, 0.0))

    def test_velocity_maps_reference_speed_to_full_motor_power(self):
        self.drive.velocity(M.V_REF, 0.0)
        self.assertEqual(self.robot.value, (1.0, 1.0))

    def test_velocity_saturates_each_motor_independently(self):
        with patch.object(M, "LEFT_TRIM", 1.0), patch.object(M, "RIGHT_TRIM", 1.0):
            self.drive.velocity(2.0 * M.V_REF, 0.0)
            self.assertEqual(self.robot.value, (1.0, 1.0))

            self.drive.velocity(0.0, 100.0)
            self.assertEqual(self.robot.value, (-1.0, 1.0))

    def test_pivots_drive_wheels_in_opposite_directions_then_stop(self):
        with patch.object(M.time, "sleep") as sleep:
            self.drive.pivot_left(240)
            self.assertEqual(self.robot.value, (-M.PIVOT_SPEED, M.PIVOT_SPEED))
            sleep.assert_called_with(0.24)
            self.robot.stop.assert_called_once()

            self.robot.stop.reset_mock()
            self.drive.pivot_right(350)
            self.assertEqual(self.robot.value, (M.PIVOT_SPEED, -M.PIVOT_SPEED))
            sleep.assert_called_with(0.35)
            self.robot.stop.assert_called_once()

    def test_close_stops_and_closes_the_robot_driver(self):
        self.drive.close()
        self.robot.stop.assert_called_once()
        self.robot.close.assert_called_once()

    def test_simulation_mode_does_not_create_gpio_hardware(self):
        with patch.dict(sys.modules, {"gpiozero": None}):
            drive = M.Drive(simulate=True)
        self.assertIsNone(drive._robot)
        with patch("builtins.print"):
            drive.forward()
            drive.velocity(0.1, 0.2)
            drive.pivot_left()
            drive.stop()
            drive.close()
        self.assertIsNone(drive._robot)


if __name__ == "__main__":
    unittest.main()
