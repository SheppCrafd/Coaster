import time
import unittest

from src.robot.motor_feedback import MotorFeedbackDrive


class FakeDrive:
    simulate = False

    def __init__(self):
        self.power = (0.0, 0.0)
        self.stopped = False

    def set_wheel_power(self, left, right):
        self.power = (left, right)
        self.stopped = False

    def stop(self):
        self.power = (0.0, 0.0)
        self.stopped = True


class FakeOdometry:
    def __init__(self, left=0.0, right=0.0):
        self.left = left
        self.right = right

    def wheel_speeds(self):
        return self.left, self.right

    def motion_feedback(self):
        return self.left, self.right, 0.0


class MotorFeedbackTests(unittest.TestCase):
    def test_slow_left_wheel_gets_more_power(self):
        drive = FakeDrive()
        odo = FakeOdometry(left=0.07, right=0.10)
        controller = MotorFeedbackDrive(drive, odo)

        for _ in range(35):
            controller.velocity(0.10, 0.0)
            time.sleep(0.01)

        self.assertGreater(drive.power[0], drive.power[1])

    def test_missing_encoder_feedback_stops_both_wheels(self):
        drive = FakeDrive()
        odo = FakeOdometry()
        controller = MotorFeedbackDrive(
            drive, odo, stall_timeout_s=0.02
        )

        controller.velocity(0.10, 0.0)
        time.sleep(0.03)
        controller.velocity(0.10, 0.0)

        self.assertIsNotNone(controller.fault)
        self.assertTrue(drive.stopped)
        self.assertEqual(drive.power, (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
