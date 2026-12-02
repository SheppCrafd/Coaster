"""The position finder's picture of a reading must match what the simulated sensor really reads.

localize.SpinLocalizer predicts each reading by tracing from where it thinks the sensor was. The
simulation traces from where the sensor really was. With every random effect switched off and
the true map handed to the localizer, the two must agree to the millimetre, including after the
robot has turned and moved since its counting frame began. (They did not: the sensor's forward
offset pointed along the frame's heading instead of the robot's heading at that reading, so
after a half-turn every reading started 16.7 cm from where the sensor really was, and while
driving the LiDAR was always placed 8.35 cm towards +x, whichever way the robot faced.)"""

import math
import random
import unittest

import numpy as np

import support  # noqa: F401
from localize import SpinLocalizer, carry_pose  # noqa: E402


def _one(loc, pose0, odom, bearing_deg):
    ox, oy, oyaw = odom
    return float(loc._expected(np.array([pose0[0]]), np.array([pose0[1]]), np.array([pose0[2]]),
                               np.array([oyaw + math.radians(bearing_deg)]),
                               np.array([ox]), np.array([oy]), np.array([oyaw]))[0, 0])


class ModelParity(unittest.TestCase):
    def world(self, sensor):
        from env import AvoidEnv
        env = AvoidEnv(sensor, pinned=True, course_mode="hero", localize_on_reset=False)  # nominal: no random build
        env.reset(seed=5)
        w = env.world
        support.silence_sensor_noise(w)
        w.sen.dropout = w.sen.specular_dropout = 0.0
        w.sen.pitch_deg = 0.0
        return w

    def cases(self, w, n, seed):
        rng = random.Random(seed)
        L, W = w.layout.length_m, w.layout.width_m
        out = []
        while len(out) < n:
            pose0 = (rng.uniform(0.4, L - 0.4), rng.uniform(0.4, W - 0.4), rng.uniform(-math.pi, math.pi))
            odom = (rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), rng.uniform(-math.pi, math.pi))
            q = carry_pose(pose0, odom)
            if not (0.3 < q[0] < L - 0.3 and 0.3 < q[1] < W - 0.3):
                continue
            if any(math.hypot(q[0] - c[0], q[1] - c[1]) < c[2] + 0.2 for c in w._cones_s):
                continue
            out.append((pose0, odom, q, rng.uniform(-180.0, 180.0)))
        return out

    def test_lidar_line_after_turning_and_moving(self):
        w = self.world("lidar")
        zs = w.sen.beam_z_m
        cx, cy, r0, _r02, r1, h = w._cones_s[0]
        eff = r0 + (r1 - r0) / h * zs                     # the cone's radius at the beam's height
        loc = SpinLocalizer(beam_half_deg=0.5, known_cones=[(c[0], c[1]) for c in w._cones_s],
                            cone_radius=eff, room_size=(w.layout.length_m, w.layout.width_m))
        for pose0, odom, q, b in self.cases(w, 300, 1):
            sim = w._echo_m(b, 0.0, *q)
            if sim >= w.sen.max_range_m:
                continue
            self.assertAlmostEqual(_one(loc, pose0, odom, b), sim, delta=0.002,
                                   msg=f"frame {pose0} odom {odom} bearing {b:.1f}")

    def test_ultrasonic_beam_and_arm_after_turning(self):
        w = self.world("sonar")
        w._cones_s = []                                   # walls only: the beam's geometry, not the cone model
        loc = SpinLocalizer(beam_half_deg=w.sen.beam_half_deg, known_cones=np.zeros((0, 2)),
                            room_size=(w.layout.length_m, w.layout.width_m))
        for pose0, odom, q, b in self.cases(w, 300, 2):
            sim = w._echo_m(b, w.sen.beam_half_deg, *q)
            if sim >= w.sen.max_range_m:
                continue
            self.assertAlmostEqual(_one(loc, pose0, odom, b), sim, delta=0.002,
                                   msg=f"frame {pose0} odom {odom} bearing {b:.1f}")


if __name__ == "__main__":
    unittest.main()
