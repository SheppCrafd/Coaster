"""Tests src/robot/lidar_ld19.py against a fake serial port. The port carries made-up data packets that pass the damage check (CRC)."""
import random
import struct
import sys
import time
import types
import unittest

import support  # noqa: F401  (import paths)


class FakeSerial:
    """A fake port that works like pyserial's: everything put in `data` is already waiting to be read."""

    def __init__(self, *a, **k):
        self.data = bytearray()

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n):
        out = bytes(self.data[:n])
        del self.data[:n]
        return out

    def close(self):
        pass


class TimedSerial(FakeSerial):
    """A fake port that releases bytes at the LD19's real speed (230400 baud, 8N1, which is 23040 bytes a
    second). read(n) waits until n bytes have arrived or `timeout` passes, as pyserial does."""
    RATE = 23040.0

    def __init__(self, stream, timeout=0.1):
        super().__init__()
        self.stream, self.t0, self.pos, self.timeout = stream, time.perf_counter(), 0, timeout

    def _avail(self):
        return min(len(self.stream), int((time.perf_counter() - self.t0) * self.RATE)) - self.pos

    @property
    def in_waiting(self):
        return max(0, self._avail())

    def read(self, n):
        end = time.perf_counter() + self.timeout
        while self._avail() < n and time.perf_counter() < end:
            time.sleep(0.0005)
        k = max(0, min(n, self._avail()))
        out = self.stream[self.pos:self.pos + k]
        self.pos += k
        return out


sys.modules.setdefault("serial", types.SimpleNamespace(Serial=FakeSerial))
from src.robot import lidar_ld19 as L  # noqa: E402


def packet(start_deg, end_deg, dists_mm, inten=200, speed=3600):
    body = struct.pack("<BBHH", L.HEADER, L.VERLEN, speed, int(round(start_deg * 100)) % 36000)
    for d in dists_mm:
        body += struct.pack("<HB", d, inten)
    body += struct.pack("<HH", int(round(end_deg * 100)) % 36000, 0)
    return body + bytes([L.crc8(body)])


def rev(dist=1000, first=0.0):
    """One full turn: 30 packets of 12 points each, covering 12 degrees per packet, starting at `first`."""
    return b"".join(packet((first + 12 * k) % 360, (first + 12 * k + 11) % 360, [dist] * 12)
                    for k in range(30))


def device(port=None):
    d = L.LD19.__new__(L.LD19)
    d._ser = port or FakeSerial()
    d._off = 0.0
    d._buf = bytearray()
    d._cloud = {}
    return d


class Framing(unittest.TestCase):
    def test_false_header_does_not_swallow_the_next_packet(self):
        d = device()
        d._ser.data += bytes([0x54, 0x2C, 1, 2, 3]) + packet(0, 11, [800] * 12)
        d.poll(max_ms=20)
        self.assertEqual(len(d._cloud), 12)

    def test_impossible_angle_packet_does_not_swallow_next_packet(self):
        d = device()

        false_packet = bytearray(packet(0, 11, [800] * 12))
        struct.pack_into("<H", false_packet, 4, 64420)
        false_packet[46] = L.crc8(false_packet[:46])

        d._ser.data += false_packet + packet(20, 31, [900] * 12)

        got = list(d._packets(time.monotonic() + 0.01))

        self.assertEqual(len(got), 1)
        self.assertEqual(
            struct.unpack_from("<H", got[0], 4)[0],
            2000
        )


    def test_noise_never_loses_a_valid_packet(self):
        rnd = random.Random(7)
        for _ in range(300):
            d = device()
            n_valid = 0
            for _ in range(rnd.randint(1, 6)):
                noise = bytes(rnd.randrange(256) for _ in range(rnd.randint(0, 60)))
                if rnd.random() < 0.5:
                    noise = bytes([0x54, 0x2C]) + noise
                d._ser.data += noise
                s = rnd.uniform(0, 359)
                d._ser.data += packet(s, (s + 8) % 360, [rnd.randint(30, 5000) for _ in range(12)])
                n_valid += 1
            got = list(d._packets(time.monotonic() + 0.01))
            self.assertEqual(len(got), n_valid)

    def test_stopping_early_does_not_replay_old_packets(self):
        d = device()
        d._ser.data += rev(1000, first=30.0) + rev(500, first=30.0)
        self.assertEqual(d.read_sectors(timeout_s=0.2)[0], 100.0)
        d._ser.data += rev(500, first=30.0)
        self.assertEqual(d.read_sectors(timeout_s=0.2)[0], 50.0)


class Revolution(unittest.TestCase):
    def test_full_revolution_detected_whatever_the_start_angle(self):
        for first in (0.0, 5.0, 9.9, 30.0, 200.0, 355.0):
            d = device()
            d._ser.data += rev(1000, first=first) + rev(400, first=first) * 3
            t = time.monotonic()
            front = d.read_sectors(timeout_s=0.5)[0]
            self.assertLess(time.monotonic() - t, 0.25, f"start {first}")
            self.assertEqual(front, 100.0, f"start {first}: only the first revolution")


class Cloud(unittest.TestCase):
    def test_returns_near_180_deg_are_sampled(self):
        d = device()
        d._ser.data += packet(179.5, 179.9, [700] * 12)
        d.poll(max_ms=20)
        self.assertNotIn(180, d._cloud)
        self.assertEqual(d.sample(180.0, window=0), 70.0)
        self.assertEqual(d.sample(-180.0, window=0), 70.0)


class Handedness(unittest.TestCase):
    """The LD19 counts angles clockwise, but the robot counts them anticlockwise (+90 is left)."""

    def test_clockwise_angle_becomes_counter_clockwise_bearing(self):
        self.assertAlmostEqual(L.robot_bearing(90.0), -90.0)      # 90 degrees clockwise on the LD19 is the robot's right
        self.assertAlmostEqual(L.robot_bearing(270.0), 90.0)      # 270 clockwise is the robot's left
        self.assertAlmostEqual(L.robot_bearing(0.0), 0.0)

    def test_a_return_on_the_right_lands_in_the_right_sector(self):
        d = device()
        # 12 readings from raw angles 80 to 91 degrees clockwise: the robot's right-hand side
        d._ser.data += packet(80.0, 91.0, [600] * 12) + packet(0.0, 11.0, [0] * 12) * 30
        front, left, right, _rpm = d.read_sectors(timeout_s=0.2)
        self.assertEqual(right, 60.0)
        self.assertEqual(left, L.BIG_CM)

    def test_cloud_and_calibration_agree(self):
        d = device()
        d._ser.data += packet(265.0, 275.0, [500] * 12)          # a dowel on the robot's left
        d.poll(max_ms=20)
        self.assertEqual(d.sample(90.0, window=5), 50.0)
        d2 = device()
        d2._ser.data += packet(265.0, 275.0, [500] * 12)
        bearing, dist = d2.nearest_bearing(timeout_s=0.05)
        self.assertAlmostEqual(bearing, 90.0, delta=6.0)
        self.assertEqual(dist, 50.0)

    def test_forward_offset_round_trip(self):
        d = device()
        d._ser.data += packet(10.0, 10.0, [450] * 12)           # a dowel straight ahead, with the mount turned 10 degrees
        offset, _ = d.nearest_bearing(timeout_s=0.05)
        d2 = device()
        d2._off = offset
        d2._ser.data += packet(10.0, 10.0, [450] * 12)
        d2.poll(max_ms=20)
        self.assertEqual(d2.sample(0.0, window=0), 45.0)


class Budget(unittest.TestCase):
    def test_poll_returns_within_its_budget_at_the_real_byte_rate(self):
        d = device(TimedSerial(rev(1000) * 40))
        time.sleep(0.05)
        took = []
        for _ in range(40):
            t = time.perf_counter()
            d.poll(6.0)
            took.append((time.perf_counter() - t) * 1000.0)
            time.sleep(0.008)
        took.sort()
        # the median is used, so that one short delay on a busy computer cannot fail the test. The old
        # driver's median was about 14 ms
        self.assertLess(took[len(took) // 2], 8.0)
        self.assertGreater(len(d._cloud), 100)


if __name__ == "__main__":
    unittest.main()
