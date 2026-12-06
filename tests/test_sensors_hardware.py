"""Hardware-independent tests for the real sensor adapters."""
import types
import threading
import time
import unittest
from unittest.mock import Mock, patch

import support  # noqa: F401  (import paths)
from src.robot import sensors as S


class EchoDistance(unittest.TestCase):
    def test_missing_edges_are_no_echo(self):
        self.assertEqual(S._echo_distance_cm(None, None), S.BIG_CM)
        self.assertEqual(S._echo_distance_cm(100, None), S.BIG_CM)
        self.assertEqual(S._echo_distance_cm(None, 200), S.BIG_CM)

    def test_valid_echo_converts_microseconds_to_centimetres(self):
        distance = S._echo_distance_cm(1000, 2000)
        self.assertAlmostEqual(
            distance, S.SPEED_OF_SOUND_MPS * 0.001 / 2.0 * 100.0
        )

    def test_tick_counter_wraparound_preserves_echo_duration(self):
        rise = 0xFFFFFF00
        fall = (rise + 1000) & 0xFFFFFFFF
        self.assertAlmostEqual(
            S._echo_distance_cm(rise, fall),
            S.SPEED_OF_SOUND_MPS * 0.001 / 2.0 * 100.0,
        )

    def test_out_of_range_echoes_are_reported_as_no_echo(self):
        self.assertEqual(S._echo_distance_cm(0, 100), S.BIG_CM)
        self.assertEqual(S._echo_distance_cm(0, 24000), S.BIG_CM)


class UltrasonicSensorTests(unittest.TestCase):
    def bare_sensor(self):
        sensor = S.UltrasonicSensor.__new__(S.UltrasonicSensor)
        sensor._latest_lock = threading.Lock()
        sensor._rise = None
        sensor._fall = None
        sensor._latest = (0.0, S.BIG_CM)
        sensor._latest_at = time.monotonic()
        return sensor

    def test_echo_callback_records_rising_and_falling_ticks(self):
        sensor = self.bare_sensor()
        sensor._on_echo_edge(S.ECHO_PIN, 1, 1234)
        sensor._on_echo_edge(S.ECHO_PIN, 0, 2345)
        self.assertEqual((sensor._rise, sensor._fall), (1234, 2345))

    def test_angle_reads_the_as5600_twelve_bit_value(self):
        sensor = self.bare_sensor()
        sensor._bus = Mock()
        sensor._bus.read_byte_data.side_effect = [0x0F, 0xFF]
        with patch.object(S, "SONAR_SPIN_SIGN", 1), patch.object(
            S, "SONAR_FORWARD_OFFSET_DEG", 0.0
        ):
            self.assertAlmostEqual(sensor.angle_deg(), S.sonar_bearing(4095))
        self.assertEqual(
            sensor._bus.read_byte_data.call_args_list,
            [
                unittest.mock.call(S.AS5600_ADDR, 0x0C),
                unittest.mock.call(S.AS5600_ADDR, 0x0D),
            ],
        )

    def test_ping_cycle_stores_distance_with_the_measured_angle(self):
        sensor = self.bare_sensor()
        sensor._running = True
        sensor._latest = (0.0, S.BIG_CM)
        sensor._pi = Mock()
        sensor.angle_deg = Mock(return_value=-35.0)

        def finish_echo(*_args):
            sensor._on_echo_edge(S.ECHO_PIN, 1, 1000)
            sensor._on_echo_edge(S.ECHO_PIN, 0, 2000)
            sensor._running = False

        sensor._pi.gpio_trigger.side_effect = finish_echo
        sensor._ping_loop()

        self.assertEqual(sensor._latest[0], -35.0)
        self.assertAlmostEqual(
            sensor._latest[1], S.SPEED_OF_SOUND_MPS * 0.001 / 2.0 * 100.0
        )
        sensor._pi.gpio_trigger.assert_called_once_with(S.TRIG_PIN, 10, 1)

    def test_stream_masks_mount_shadow_and_passes_through_other_returns(self):
        sensor = self.bare_sensor()
        sensor._latest = (-179.0, 52.0)
        self.assertEqual(sensor.read_stream(), (-179.0, S.BIG_CM))

        sensor._latest = (35.0, 52.0)
        self.assertEqual(sensor.read_stream(), (35.0, 52.0))

    def test_latest_reading_includes_the_ping_timestamp(self):
        sensor = self.bare_sensor()
        sensor._latest = (45.0, 61.0)
        sensor._latest_at = 123.5
        self.assertEqual(sensor.latest_reading(), (45.0, 61.0, 123.5))

    def test_hardware_constructor_uses_expected_pins_and_bus(self):
        servo = Mock()
        bus = Mock()
        bus.read_byte_data.return_value = 0          # the head points straight ahead: it starts sweeping anticlockwise
        pi = Mock()
        callback = Mock()
        pi.callback.return_value = callback
        modules = {
            "gpiozero": types.SimpleNamespace(Servo=Mock(return_value=servo)),
            "pigpio": types.SimpleNamespace(
                OUTPUT=1, INPUT=0, EITHER_EDGE=2, pi=Mock(return_value=pi)
            ),
            "smbus2": types.SimpleNamespace(SMBus=Mock(return_value=bus)),
        }

        with patch.dict("sys.modules", modules), patch.object(S.time, "sleep"):
            with patch.object(S.threading, "Thread") as thread:
                sensor = S.UltrasonicSensor()

        modules["gpiozero"].Servo.assert_called_once_with(
            S.CRSERVO_PIN, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3
        )
        modules["smbus2"].SMBus.assert_called_once_with(S.AS5600_I2C_BUS)
        pi.set_mode.assert_any_call(S.TRIG_PIN, modules["pigpio"].OUTPUT)
        pi.set_mode.assert_any_call(S.ECHO_PIN, modules["pigpio"].INPUT)
        pi.callback.assert_called_once_with(
            S.ECHO_PIN, modules["pigpio"].EITHER_EDGE, sensor._on_echo_edge
        )
        self.assertEqual(servo.value, S.SONAR_SPIN_VALUE)
        self.assertEqual(thread.return_value.start.call_count, 2)   # the sweep thread and the ping thread

    def test_close_stops_servo_callback_pi_and_i2c_bus(self):
        sensor = self.bare_sensor()
        sensor._servo = Mock()
        sensor._echo_cb = Mock()
        sensor._pi = Mock()
        sensor._bus = Mock()
        sensor._thread = Mock()
        sensor._running = True
        sensor.close()

        self.assertFalse(sensor._running)
        sensor._servo.detach.assert_called_once()
        sensor._thread.join.assert_called_once_with(timeout=1.0)
        sensor._echo_cb.cancel.assert_called_once()
        sensor._pi.stop.assert_called_once()
        sensor._bus.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
