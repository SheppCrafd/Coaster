"""The simulation and the robot must agree about time: when the clock for a run starts, when the gyro's constant
offset is measured, and when each sensor's data arrives."""
import math
import time
import unittest
from unittest import mock

import support  # noqa: F401  (import paths)
from support import make_world, quiet, silence_sensor_noise


class EpisodeClock(unittest.TestCase):
    def test_sim_timeout_counts_from_start_clock(self):
        """Start-up time before start_clock() must not shorten the 120 s driving limit."""
        from world2d import EP_LEN_S
        env, w = make_world("lidar")
        for _ in range(500):                      # 10 s of start-up sweeps and turns
            w.step(0.0, 0.0)
        env.start_clock()
        steps, info = 0, {}
        while True:
            _o, _r, term, trunc, info = env.step([-1.0, 0.0])   # parked: the speed is 0
            steps += 1
            if term or trunc:
                break
        self.assertEqual(info["outcome"], "timeout")
        self.assertGreaterEqual(info["t_s"], EP_LEN_S)
        self.assertLess(info["t_s"], EP_LEN_S + 0.2)

    def test_robot_timeout_counts_from_driving(self):
        """policy_runner's clock starts after the start-up, however long the start-up took."""
        from src.robot import policy_runner as pr

        def slow_startup(*_a, **_k):
            time.sleep(0.6)
            return (0.5, 0.5, 0.0, 0.9)

        with mock.patch.object(pr, "_resolve_startup_pose", slow_startup), quiet():
            tele = pr.run_policy("fake", timeout_s=0.5)
        self.assertEqual(tele["outcome"], "timeout")
        self.assertGreater(tele["hz"], 0.0)                 # the control loop really ran
        self.assertGreaterEqual(tele["elapsed_s"], 0.45)
        self.assertLess(tele["elapsed_s"], 0.9)


class GyroCalibration(unittest.TestCase):
    def test_bias_measured_once_before_any_turn(self):
        from src.robot import policy_runner as pr
        calls = []
        odo = mock.Mock()
        odo.calibrate.side_effect = lambda *a, **k: calls.append("calibrate")
        low = (1.0, 1.0, 0.0, 0.0)                          # never confident, so every turn runs

        def scan(*_a, **_k):
            calls.append("scan")
            return low

        def turn(*_a, **_k):
            calls.append("turn")
            return (0.0, 0.0, 0.0)

        with mock.patch.object(pr, "_scan_from_here", scan), \
                mock.patch.object(pr, "_turn_in_place", turn):
            pr._resolve_startup_pose(mock.Mock(), mock.Mock(), odo, "lidar")
        self.assertEqual(calls.count("calibrate"), 1)
        self.assertEqual(calls[0], "calibrate")
        self.assertIn("turn", calls)

    def test_wall_heavy_mid_confidence_pose_turns_before_driving(self):
        from src.robot import policy_runner as pr
        odo = mock.Mock()
        drive = mock.Mock()
        drive.fault = None
        # each solve gives where start-up BEGAN; the code carries it through the 0.7 rad turn
        scans = iter(((1.0, 1.0, 0.0, 0.589), (1.0, 1.0, 0.0, 0.90)))
        with mock.patch.object(pr, "_scan_from_here", side_effect=lambda *_a, **_k: next(scans)) as scan, \
                mock.patch.object(pr, "_turn_in_place", return_value=(0.0, 0.0, 0.70)) as turn:
            pose = pr._resolve_startup_pose(mock.Mock(), drive, odo, "lidar")
        turn.assert_called_once()
        self.assertEqual(scan.call_count, 2)
        for got, want in zip(pose, (1.0, 1.0, 0.7, 0.90)):
            self.assertAlmostEqual(got, want)

    def test_spin_window_does_not_recalibrate(self):
        from src.robot import policy_runner as pr
        from src.robot.sensors import FakeSensor
        odo = mock.Mock()
        with quiet():
            pr._spin_acquire(FakeSensor(), mock.Mock(), odo, "fake", spin_seconds=0.05)
        odo.calibrate.assert_not_called()


class SonarPingTiming(unittest.TestCase):
    def test_range_updates_at_the_ping_rate_and_pairs_with_the_angle_at_the_ping(self):
        from sensor_timing import SONAR_PING_PERIOD_S
        _env, w = make_world("sonar")
        silence_sensor_noise(w)
        w.sen.blind_half_deg = 0.0
        seq = iter(range(50, 10_000, 7))
        w._echo_m = lambda *a, **k: next(seq) / 100.0       # every ping returns a new distance
        done_times, seen = [], set()
        for _ in range(400):
            w.step(0.0, 0.0)
            b, r = w.beam_reading()
            if w._ping_cm is not None:
                self.assertEqual(b, w._ping_bearing)         # the direction is the head's angle when the ping was sent
            if w._ping_pending is not None and w._ping_pending[3] not in seen:
                seen.add(w._ping_pending[3])
                done_times.append(w._ping_pending[3])        # when each ping was sent
            if w._ping_cm is not None and r < 1199.0:
                self.assertEqual(r, w._ping_cm)              # the newest FINISHED ping, held until the next one
        gaps = [b - a for a, b in zip(done_times, done_times[1:])]
        self.assertGreater(len(gaps), 20)
        # consecutive pings are sent at least one ping period apart
        self.assertGreaterEqual(min(gaps), SONAR_PING_PERIOD_S - 1e-9)

    def test_no_reading_before_the_first_ping_finishes(self):
        _env, w = make_world("sonar")
        self.assertIsNone(w._ping_cm)
        self.assertGreaterEqual(w.beam_reading()[1], 1199.0)


class LidarSampleAge(unittest.TestCase):
    def test_reading_while_turning_comes_from_the_capture_pose(self):
        from sensor_timing import LD19_WINDOW_DEG
        _env, w = make_world("lidar")
        silence_sensor_noise(w)
        w.sen.blind_half_deg = 0.0                         # this test is about age, not the blind arc
        for _ in range(25):
            w.step(0.0, 0.0)
        differs = 0
        for _ in range(60):
            w.step(0.0, 2.0)                               # turning hard
            b, r = w.beam_reading()
            b0 = int(round(b))
            expect, now = 1200.0, 1200.0
            for d in range(-LD19_WINDOW_DEG, LD19_WINDOW_DEG + 1):
                k = (b0 + d + 180) % 360 - 180
                hz = w.sen.scan_hz
                head = w._lidar_phase_deg - 360.0 * hz * w.t
                age = ((k - head) % 360.0) / (360.0 * hz)
                expect = min(expect, 100.0 * w._echo_m(float(k), 0.0, *w._pose_at(w.t - age)))
                now = min(now, 100.0 * w._echo_m(float(k), 0.0, w.x, w.y, w.yaw))
            self.assertAlmostEqual(r, expect, places=6)
            differs += abs(now - expect) > 1.0
        self.assertGreater(differs, 0)                     # the age of the readings shows while turning

    def test_rotor_speed_drawn_for_the_episode_sets_the_age(self):
        """The randomly varied LD19 head speed must reach the model of how old a reading is."""
        rates = set()
        for seed in range(10003, 10013):
            env, w = make_world("lidar", seed=seed)
            self.assertTrue(7.0 <= w.sen.scan_hz <= 12.0)       # the range in domain_randomization.py
            rates.add(round(w.sen.scan_hz, 3))
        self.assertGreater(len(rates), 1)

    def test_slot_age_never_exceeds_the_driver_limit(self):
        from sensor_timing import LD19_MAX_AGE_S
        _env, w = make_world("lidar")
        silence_sensor_noise(w)
        w._echo_m = lambda *a, **k: 1200.0                 # never a good return
        seen = []
        w._pose_at = lambda t: (seen.append(w.t - t), (w.x, w.y, w.yaw))[1]
        w.step(0.0, 0.0)
        w._ld19_slot(10)
        self.assertTrue(seen and max(seen) < LD19_MAX_AGE_S)


if __name__ == "__main__":
    unittest.main()
