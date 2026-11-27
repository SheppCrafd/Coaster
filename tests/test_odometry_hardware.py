"""Hardware-independent tests for the IMU and wheel-encoder adapter."""
import sys
import types
import unittest
from unittest.mock import Mock, patch

import support  # noqa: F401  (import paths)
from src.robot import odometry as O


class OdometryHardwareTests(unittest.TestCase):
    def bare_odometry(self):
        odo = O.Odometry.__new__(O.Odometry)
        odo.simulate = False
        odo._w_est = 0.0
        odo._v_lag = 0.0
        odo._bias_z = 0.0
        odo._bus = Mock()
        odo._pi = Mock()
        odo._lcnt = odo._rcnt = 0
        odo._lprev = odo._rprev = 0
        return odo

    def test_gyro_converts_signed_counts_to_radians_and_subtracts_bias(self):
        odo = self.bare_odometry()
        odo._bus.read_byte_data.side_effect = [0x00, 0x83]
        odo._bias_z = 0.01

        self.assertAlmostEqual(odo._gyro_z(), O._DEG2RAD - 0.01)
        self.assertEqual(
            odo._bus.read_byte_data.call_args_list,
            [
                unittest.mock.call(O.MPU_ADDR, O.MPU_GYRO_ZOUT_H),
                unittest.mock.call(O.MPU_ADDR, O.MPU_GYRO_ZOUT_H + 1),
            ],
        )

    def test_gyro_handles_negative_signed_readings_and_mount_sign(self):
        odo = self.bare_odometry()
        odo._bus.read_byte_data.side_effect = [0xFF, 0x7D]  # -131
        with patch.object(O, "GYRO_SIGN", -1):
            self.assertAlmostEqual(odo._gyro_z(), O._DEG2RAD)

    def test_encoder_callbacks_apply_direction_from_quadrature_channel(self):
        odo = self.bare_odometry()
        odo._pi.read.side_effect = [1, 0, 0, 1]

        odo._cb_l(O.ENC_LEFT_A, 1, 100)
        odo._cb_l(O.ENC_LEFT_A, 1, 200)
        odo._cb_r(O.ENC_RIGHT_A, 0, 300)
        odo._cb_r(O.ENC_RIGHT_A, 0, 400)

        self.assertEqual(odo._lcnt, 0)
        self.assertEqual(odo._rcnt, 0)
        self.assertEqual(
            odo._pi.read.call_args_list,
            [
                unittest.mock.call(O.ENC_LEFT_B),
                unittest.mock.call(O.ENC_LEFT_B),
                unittest.mock.call(O.ENC_RIGHT_B),
                unittest.mock.call(O.ENC_RIGHT_B),
            ],
        )

    def test_real_update_uses_gyro_and_average_encoder_distance(self):
        odo = self.bare_odometry()
        odo._gyro_z = Mock(return_value=0.25)
        odo._lcnt, odo._lprev = 100, 40
        odo._rcnt, odo._rprev = 80, 20

        yaw_rate, forward_speed, display_turn = odo.update(0.1, 0.2, 1.0)

        expected_speed = 60 * O._WHEEL_M_PER_COUNT / 0.1
        self.assertEqual(yaw_rate, 0.25)
        self.assertAlmostEqual(forward_speed, expected_speed)
        self.assertAlmostEqual(display_turn, 0.1 / O.MOTOR_TAU)
        self.assertEqual((odo._lprev, odo._rprev), (100, 80))

    def test_constructor_configures_imu_and_encoder_inputs(self):
        bus = Mock()
        pi = Mock()
        pigpio = types.SimpleNamespace(INPUT=0, PUD_UP=1, EITHER_EDGE=2, pi=Mock(return_value=pi))
        smbus2 = types.SimpleNamespace(SMBus=Mock(return_value=bus))

        with patch.dict(sys.modules, {"smbus2": smbus2, "pigpio": pigpio}), patch.object(
            O.time, "sleep"
        ):
            odo = O.Odometry()

        smbus2.SMBus.assert_called_once_with(1)
        bus.write_byte_data.assert_any_call(O.MPU_ADDR, O.MPU_PWR_MGMT_1, 0x00)
        bus.write_byte_data.assert_any_call(O.MPU_ADDR, O.MPU_CONFIG, 0x03)
        bus.write_byte_data.assert_any_call(O.MPU_ADDR, O.MPU_GYRO_CONFIG, 0x00)
        self.assertEqual(pi.set_mode.call_count, 4)
        self.assertEqual(pi.set_pull_up_down.call_count, 4)
        self.assertEqual(pi.callback.call_count, 2)
        self.assertIs(odo._bus, bus)

    def test_simulation_mode_updates_without_hardware_dependencies(self):
        with patch.dict(sys.modules, {"smbus2": None, "pigpio": None}):
            odo = O.Odometry(simulate=True)

        yaw_rate, forward_speed, display_turn = odo.update(0.06, 0.25, 1.0)
        self.assertAlmostEqual(display_turn, 0.06 / O.MOTOR_TAU)
        self.assertEqual(yaw_rate, display_turn)
        self.assertAlmostEqual(forward_speed, 0.25 * 0.06 / O.MOTOR_TAU)

    def test_close_releases_gpio_and_i2c_resources(self):
        odo = self.bare_odometry()
        pi, bus = odo._pi, odo._bus

        odo.close()

        pi.stop.assert_called_once()
        bus.close.assert_called_once()
        self.assertIsNone(odo._pi)
        self.assertIsNone(odo._bus)


if __name__ == "__main__":
    unittest.main()
