"""The sim's physics: motor force, grip from the weight on each wheel, mass and turning inertia."""
import math
import unittest
import xml.etree.ElementTree as ET

from support import REPO, make_world


def plain(w, mu=0.9, mass=None):
    """A world with no random motor effects, so only the physics acts."""
    d = w.dyn
    d.motor_gain, d.motor_tau, d.heading_bias, d.gain_sag = 1.0, 0.12, 0.0, 0.0
    d.motor_deadband, d.ctrl_hz_jitter, d.latency_spike_prob = 0.0, 0.0, 0.0
    d.mu = mu
    d.wheel_imbalance = d.deadband_imbalance = d.load_sag = 0.0
    w.wheel_ctrl = None                  # the bare motors: no MotorFeedbackDrive (tested on its own below)
    if mass is not None:
        d.mass_kg = mass
    w.v = w.w = 0.0
    return w


def drive(w, v, om, steps):
    for _ in range(steps):
        w.step(v, om)


class Physics(unittest.TestCase):
    def test_body_numbers_match_the_urdf(self):
        import world2d as W
        root = ET.parse(REPO / "sim" / "lekiwi_bot.urdf").getroot()
        off = {"base_link": (0.0, 0.0, 0.0)}
        for _ in range(5):
            for j in root.findall("joint"):
                p, c = j.find("parent").get("link"), j.find("child").get("link")
                o = j.find("origin")
                xyz = [float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()]
                if p in off:
                    off[c] = tuple(a + b for a, b in zip(off[p], xyz))
        mass = iz = mx = 0.0
        for link in root.findall("link"):
            i = link.find("inertial")
            if i is None:
                continue
            m = float(i.find("mass").get("value"))
            o = i.find("origin")
            xyz = [float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()]
            x, y = [a + b for a, b in zip(off.get(link.get("name"), (0, 0, 0)), xyz)][:2]
            mass += m
            mx += m * x
            iz += float(i.find("inertia").get("izz")) + m * (x * x + y * y)
        import sys
        sys.path.insert(0, str(REPO / "hardware"))
        import params as P
        self.assertAlmostEqual(W.ROBOT_MASS_KG, mass, places=3)
        self.assertAlmostEqual(W.ROBOT_IZ_AXLE, iz, places=5)
        drive_frac = (P.CASTER_X / 1000 - mx / mass) / (P.CASTER_X / 1000)
        self.assertAlmostEqual(W.DRIVE_LOAD_FRAC, drive_frac, places=3)

    def test_straight_drive_reaches_the_calibrated_speed_with_the_measured_lag(self):
        import world2d as W
        _e, w = make_world("lidar")
        plain(w)
        drive(w, min(W.V_REF, W.V_MAX), 0.0, 6)                      # 6 steps of ~20 ms: about one motor_tau
        self.assertGreater(w.v, 0.5 * min(W.V_REF, W.V_MAX))
        self.assertLess(w.v, 0.8 * min(W.V_REF, W.V_MAX))
        drive(w, min(W.V_REF, W.V_MAX), 0.0, 100)
        self.assertAlmostEqual(w.v, min(W.V_REF, W.V_MAX), delta=0.005)
        self.assertAlmostEqual(w._wheel_l, w.v, delta=1e-9)   # no slip: the wheel rolls with the ground

    def test_a_slippery_floor_spins_the_wheels_and_fools_the_encoders(self):
        import world2d as W
        _e, w = make_world("lidar")
        plain(w, mu=0.05)
        drive(w, 0.0, W.W_MAX, 5)                      # hard spin from standing on ice
        ground_diff = w.w * w.dyn.wheel_base          # how fast the wheels really move apart over the floor
        self.assertGreater(w._wheel_r - w._wheel_l, ground_diff + 0.05)

    def test_a_heavier_robot_speeds_up_more_slowly(self):
        import world2d as W
        _e, w = make_world("lidar")
        plain(w)
        drive(w, min(W.V_REF, W.V_MAX), 0.0, 4)
        light = w.v
        _e, w = make_world("lidar")
        plain(w, mass=W.ROBOT_MASS_KG * 1.5)
        drive(w, min(W.V_REF, W.V_MAX), 0.0, 4)
        self.assertLess(w.v, light)

    def test_spin_in_place_reaches_the_commanded_turn_rate(self):
        # A slow spin asks each wheel for less than motors.MIN_MOVING_POWER, so it gets the floor:
        # the slowest spin the robot can make (the real motors do not turn at all below it).
        import world2d as W
        from motors import MIN_MOVING_POWER
        _e, w = make_world("lidar")
        plain(w)
        drive(w, 0.0, 1.0, 150)
        floor_rate = MIN_MOVING_POWER * W.V_REF / (W.WHEEL_BASE_M / 2.0)
        self.assertAlmostEqual(w.w, max(1.0, floor_rate), delta=0.25)   # the build varies a little

    def test_drive_imbalance_cannot_turn_a_parked_robot(self):
        _e, w = make_world("lidar")
        plain(w)
        w.dyn.heading_bias = 0.8
        yaw0 = w.yaw
        drive(w, 0.0, 0.0, 200)
        self.assertAlmostEqual(w.yaw, yaw0, delta=1e-12)

    def test_drive_imbalance_bends_a_moving_path(self):
        import world2d as W
        _e, w = make_world("lidar")
        plain(w)
        w.dyn.heading_bias = 0.8
        drive(w, min(W.V_REF, W.V_MAX), 0.0, 50)
        self.assertGreater(w.yaw, 0.5)


if __name__ == "__main__":
    unittest.main()


class RobotFeedbackInTheSim(unittest.TestCase):
    """The robot's own MotorFeedbackDrive runs in the sim (policy_runner's default)."""

    def _straight(self, feedback):
        from motor_feedback import MotorFeedbackDrive
        import world2d as W
        _e, w = make_world("lidar")
        plain(w)
        w.dyn.wheel_imbalance = 0.08                  # the right motor 8% stronger
        if feedback:
            w.wheel_ctrl = MotorFeedbackDrive(W._SimMotors(w), W._SimWheelSensors(w), clock=lambda: w.t)
        drive(w, W.V_MAX, 0.0, 500)                   # 10 s straight
        return w._wheel_r - w._wheel_l

    def test_feedback_narrows_unequal_motors_but_the_floor_limits_it(self):
        # At V_MAX (0.15 m/s) each wheel's power is exactly motors.MIN_MOVING_POWER, so the feedback
        # cannot LOWER the stronger wheel (the floor lifts it back): it can only raise the weaker one.
        # The gap shrinks but stays; the heading steering (gyro) cancels the remaining pull.
        open_loop = abs(self._straight(False))
        closed = abs(self._straight(True))
        self.assertGreater(open_loop, 0.010)          # without it the stronger wheel runs ahead
        self.assertLess(closed, 0.75 * open_loop)     # with it the gap narrows
        self.assertGreater(closed, 0.002)             # but the floor keeps part of it

    def test_env_runs_the_robot_feedback_by_default(self):
        _e, w = make_world("lidar")
        self.assertIsNotNone(w.wheel_ctrl)
