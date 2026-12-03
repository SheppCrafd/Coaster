"""The raised rear roof's blind arcs: the robot and the simulation blank the same angles, and
those angles cover the roof's shadow worked out from the body geometry (with a little margin)."""
import sys
import unittest
from pathlib import Path

import support  # noqa: F401  (import paths)

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "hardware"))
sys.path.insert(0, str(REPO / "src"))
sys.path.insert(0, str(REPO / "sim"))
import params as P  # noqa: E402
import domain_randomization as dr  # noqa: E402
from robot import sensors  # noqa: E402


class RearRoofTests(unittest.TestCase):
    def test_robot_and_sim_blank_the_same_arcs(self):
        self.assertEqual(sensors.ROOF_BLIND_HALF_DEG_LIDAR, dr.ROOF_BLIND_HALF_DEG_LIDAR)
        self.assertEqual(sensors.ROOF_BLIND_HALF_DEG_SONAR, dr.ROOF_BLIND_HALF_DEG_SONAR)

    def test_arcs_cover_the_roof_shadow_with_a_small_margin(self):
        lidar = P.rear_roof_shadow_half_deg(0.0, (0.0,), 0)
        sonar = P.rear_roof_shadow_half_deg(P.SONAR_ARM_RADIUS,
                                            (-P.HCSR04_CAN_PITCH / 2, P.HCSR04_CAN_PITCH / 2), 15)
        for blanked, shadow in ((sensors.ROOF_BLIND_HALF_DEG_LIDAR, lidar),
                                (sensors.ROOF_BLIND_HALF_DEG_SONAR, sonar)):
            self.assertGreaterEqual(blanked, shadow)
            self.assertLessEqual(blanked, shadow + 3.0)

    def test_both_sensors_share_one_field_of_view_in_robot_and_sim(self):
        # Measured 2026-12-02: the ultrasonic hears the robot itself from +103 round the back to -77.
        # Both sensors are blanked from +98 round the back to -72, in the robot and in the simulation.
        self.assertEqual((sensors.FOV_BLIND_CENTER_DEG, sensors.FOV_BLIND_HALF_DEG),
                         (dr.FOV_BLIND_CENTER_DEG, dr.FOV_BLIND_HALF_DEG))
        _e, wl = __import__("support").make_world("lidar")
        _e, ws = __import__("support").make_world("sonar")
        for w in (wl, ws):
            self.assertEqual((w.sen.blind_center_deg, w.sen.blind_half_deg),
                             (sensors.FOV_BLIND_CENTER_DEG, sensors.FOV_BLIND_HALF_DEG))
        arc = lambda b: sensors._in_blind_arc(b, sensors.FOV_BLIND_CENTER_DEG, sensors.FOV_BLIND_HALF_DEG)
        for b in (103.0, 180.0, -77.0, -90.0, -110.0):      # where the head heard itself (offset 26.5)
            self.assertTrue(arc(b), b)
        for b in (0.0, 90.0, 95.0, -65.0, -30.0):           # the front and the sides that are kept
            self.assertFalse(arc(b), b)

    def test_the_roof_really_is_above_the_sensor_plane(self):
        self.assertGreater(P.REAR_ROOF_TOP_Z, P.SENSOR_PLANE_Z)

    def test_readings_behind_are_blanked_on_the_robot(self):
        self.assertTrue(sensors._in_blind_arc(180.0 - 50.0, sensors.SONAR_BLIND_CENTER_DEG, sensors.SONAR_BLIND_EFF_DEG))
        self.assertFalse(sensors._in_blind_arc(90.0, sensors.SONAR_BLIND_CENTER_DEG, sensors.SONAR_BLIND_EFF_DEG))
        self.assertTrue(sensors._in_blind_arc(-140.0, sensors.LIDAR_BLIND_CENTER_DEG, sensors.LIDAR_BLIND_EFF_DEG))

    def test_the_sims_roof_and_window_match_the_robot(self):
        import sensor_timing
        self.assertEqual(dr.LD19_WINDOW_DEG, sensor_timing.LD19_WINDOW_DEG)
        self.assertEqual(sensors.LIDAR_BLIND_EFF_DEG, dr.LIDAR_ROOF_BLANK_DEG)
        self.assertAlmostEqual(dr.ROOF_X0_M, P.REAR_ROOF_X0 / 1000.0)
        self.assertAlmostEqual(dr.ROOF_X1_M, P.REAR_ROOF_X1 / 1000.0)
        self.assertAlmostEqual(dr.ROOF_HW_M, P.BODY_HW / 1000.0)

    def test_lidar_window_never_reaches_the_roof_from_outside_the_thrown_away_arc(self):
        # the nearest kept direction, looking LD19_WINDOW_DEG either side, stays clear of the roof's shadow
        lidar_shadow = P.rear_roof_shadow_half_deg(0.0, (0.0,), 0)
        self.assertGreater(sensors.LIDAR_BLIND_EFF_DEG - sensors.LD19_WINDOW_DEG, lidar_shadow)

    def test_a_sonar_ping_behind_echoes_off_the_roof_quickly_and_is_thrown_away(self):
        from support import make_world, silence_sensor_noise
        _e, w = make_world("sonar")
        silence_sensor_noise(w)
        self.assertLess(w._roof_echo_m(180.0), 0.10)          # the roof is a few cm behind the head
        self.assertGreaterEqual(w._roof_echo_m(0.0), 3.9)     # facing forward the beam never meets it
        w.bearing_deg = 178.0
        w._ping_pending, w._ping_next_t = None, 0.0
        w._ping_cycle()
        t_done, r_cm, bearing, t_fire = w._ping_pending
        self.assertLess(t_done - t_fire, 0.002)                # back in about a millisecond, not the 38 ms timeout
        w._ping_cm, w._ping_bearing = r_cm, bearing
        self.assertGreaterEqual(w.beam_reading()[1], sensors.BIG_CM - 1)   # and the robot's code throws it away


if __name__ == "__main__":
    unittest.main()
