"""
lidar_ld19.py  --  a small driver for the LDROBOT LD19 (also sold as the D300 and STL-19P).

It uses no threads and builds no full map of points. read_sectors() reads the data
packets for one full turn and returns just three numbers: the nearest reading straight
ahead, to the left, and to the right. That is all avoidance.decide() needs.

The LD19 sends 47-byte data packets at 230400 baud (8 data bits, no parity, 1 stop bit),
with no handshake. Each packet holds a header, 12 samples of (distance in mm, strength),
a start angle and an end angle (in hundredths of a degree), a time stamp, and a check
value ("CRC-8") over the first 46 bytes. The check uses LDROBOT's table, which is the
same on the LD06, LD19 and D300.

    dev = LD19("/dev/serial0", forward_offset_deg=OFFSET)
    front, left, right, rpm = dev.read_sectors()   # cm, cm, cm, rev/min
    dev.close()
"""

from __future__ import annotations

import struct
import time

try:
    from sensor_timing import LD19_MAX_AGE_S, LD19_WINDOW_DEG
except ImportError:             # package import on the robot (src.robot.*)
    from .sensor_timing import LD19_MAX_AGE_S, LD19_WINDOW_DEG

HEADER = 0x54
VERLEN = 0x2C
PACKET_LEN = 47
POINTS = 12
BIG_CM = 1200.0     # at least world2d.BEAM_MAX_M*100. It means "no echo" (the LD19 reaches 12 m)
MIN_INTENSITY = 5

# The three zones, as angles in the robot's frame: FRONT |a| <= 20, LEFT 30 to 90, RIGHT -90 to -30 (degrees)
FRONT_ARC = 20
SIDE_MIN, SIDE_MAX = 30, 90

_CRC = [
    0x00, 0x4d, 0x9a, 0xd7, 0x79, 0x34, 0xe3, 0xae, 0xf2, 0xbf, 0x68, 0x25, 0x8b, 0xc6, 0x11, 0x5c,
    0xa9, 0xe4, 0x33, 0x7e, 0xd0, 0x9d, 0x4a, 0x07, 0x5b, 0x16, 0xc1, 0x8c, 0x22, 0x6f, 0xb8, 0xf5,
    0x1f, 0x52, 0x85, 0xc8, 0x66, 0x2b, 0xfc, 0xb1, 0xed, 0xa0, 0x77, 0x3a, 0x94, 0xd9, 0x0e, 0x43,
    0xb6, 0xfb, 0x2c, 0x61, 0xcf, 0x82, 0x55, 0x18, 0x44, 0x09, 0xde, 0x93, 0x3d, 0x70, 0xa7, 0xea,
    0x3e, 0x73, 0xa4, 0xe9, 0x47, 0x0a, 0xdd, 0x90, 0xcc, 0x81, 0x56, 0x1b, 0xb5, 0xf8, 0x2f, 0x62,
    0x97, 0xda, 0x0d, 0x40, 0xee, 0xa3, 0x74, 0x39, 0x65, 0x28, 0xff, 0xb2, 0x1c, 0x51, 0x86, 0xcb,
    0x21, 0x6c, 0xbb, 0xf6, 0x58, 0x15, 0xc2, 0x8f, 0xd3, 0x9e, 0x49, 0x04, 0xaa, 0xe7, 0x30, 0x7d,
    0x88, 0xc5, 0x12, 0x5f, 0xf1, 0xbc, 0x6b, 0x26, 0x7a, 0x37, 0xe0, 0xad, 0x03, 0x4e, 0x99, 0xd4,
    0x7c, 0x31, 0xe6, 0xab, 0x05, 0x48, 0x9f, 0xd2, 0x8e, 0xc3, 0x14, 0x59, 0xf7, 0xba, 0x6d, 0x20,
    0xd5, 0x98, 0x4f, 0x02, 0xac, 0xe1, 0x36, 0x7b, 0x27, 0x6a, 0xbd, 0xf0, 0x5e, 0x13, 0xc4, 0x89,
    0x63, 0x2e, 0xf9, 0xb4, 0x1a, 0x57, 0x80, 0xcd, 0x91, 0xdc, 0x0b, 0x46, 0xe8, 0xa5, 0x72, 0x3f,
    0xca, 0x87, 0x50, 0x1d, 0xb3, 0xfe, 0x29, 0x64, 0x38, 0x75, 0xa2, 0xef, 0x41, 0x0c, 0xdb, 0x96,
    0x42, 0x0f, 0xd8, 0x95, 0x3b, 0x76, 0xa1, 0xec, 0xb0, 0xfd, 0x2a, 0x67, 0xc9, 0x84, 0x53, 0x1e,
    0xeb, 0xa6, 0x71, 0x3c, 0x92, 0xdf, 0x08, 0x45, 0x19, 0x54, 0x83, 0xce, 0x60, 0x2d, 0xfa, 0xb7,
    0x5d, 0x10, 0xc7, 0x8a, 0x24, 0x69, 0xbe, 0xf3, 0xaf, 0xe2, 0x35, 0x78, 0xd6, 0x9b, 0x4c, 0x01,
    0xb4, 0xf9, 0x2e, 0x63, 0xcd, 0x80, 0x57, 0x1a, 0x46, 0x0b, 0xdc, 0x91, 0x3f, 0x72, 0xa5, 0xe8,
]


def robot_bearing(raw_deg: float, offset_deg: float = 0.0) -> float:
    """Turns an LD19 angle into the robot's direction, in degrees between -180 and 180.

    The LD19 counts angles CLOCKWISE as seen from above (the LDROBOT LD19 manual calls
    this a "left-handed coordinate system"). The robot, its position tracking, the
    position-finding step and the simulation all count ANTICLOCKWISE, where +90 is to
    the left. So the angle is flipped here. `offset_deg` is the anticlockwise direction
    that the LD19 reports for a target straight ahead (sensors.LIDAR_FORWARD_OFFSET_DEG: -90,
    because the mount only fits with the LD19's arrow, its 0 degrees, pointing 90 degrees left)."""
    return ((-raw_deg - offset_deg + 180.0) % 360.0) - 180.0


def crc8(data: bytes) -> int:
    crc = 0

    for byte in data:
        crc ^= byte

        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x4D) & 0xFF
            else:
                crc = (crc << 1) & 0xFF

    return crc

class LD19:
    def __init__(self, port: str = "/dev/serial0", baud: int = 230400,
                 forward_offset_deg: float = 0.0):
        import serial
        self._ser = serial.Serial(port, baud, timeout=0.1)
        self._off = forward_offset_deg
        self._buf = bytearray()
        self._cloud: dict[int, tuple[float, float]] = {}   # whole degrees -> (distance in cm, time it was read)

    def close(self) -> None:
        self._ser.close()

    def _take_packets(self) -> list:
        """Returns every complete packet in the buffer that passes the check, oldest first.
        The buffer is trimmed before returning, so no packet is read twice."""
        b = self._buf
        out = []
        i, n = 0, len(b)
        while n - i >= PACKET_LEN:
            if b[i] != HEADER or b[i + 1] != VERLEN:
                i += 1
                continue
            p = bytes(b[i:i + PACKET_LEN])
            if crc8(p[:46]) == p[46]:
                start = struct.unpack_from("<H", p, 4)[0]
                end = struct.unpack_from("<H", p, 42)[0]

                if start < 36000 and end < 36000:
                    out.append(p)
                    i += PACKET_LEN
                    continue

            i += 1
        del b[:i]
        return out

    def _packets(self, deadline: float):
        """Hands over each good 47-byte packet, until `deadline`. It reads only the bytes
        already waiting, so a call never waits past its deadline for the serial port."""
        while True:
            waiting = self._ser.in_waiting
            if waiting:
                self._buf += self._ser.read(waiting)
            yield from self._take_packets()
            if time.monotonic() >= deadline:
                return
            if not waiting:
                time.sleep(0.0005)

    def read_sectors(self, timeout_s: float = 0.5):
        """Reads one full turn and returns (front_cm, left_cm, right_cm, turns per minute).
        A zone with no reading gets the value BIG_CM."""
        f = l = r = BIG_CM
        speed_dps = 0.0
        prev_start = None
        swept = 0.0                 # degrees turned since the first packet of this call
        t0 = time.monotonic()
        for p in self._packets(t0 + timeout_s):
            speed_dps, start = struct.unpack_from("<HH", p, 2)
            start /= 100.0
            if prev_start is not None:
                swept += (start - prev_start) % 360.0
            prev_start = start
            if swept >= 360.0:          # this packet starts the next turn
                break
            end = struct.unpack_from("<H", p, 42)[0] / 100.0
            step = ((end - start) % 360.0) / (POINTS - 1)
            for k in range(POINTS):
                dist_mm, inten = struct.unpack_from("<HB", p, 6 + k * 3)
                if dist_mm == 0 or inten < MIN_INTENSITY:
                    continue
                a = robot_bearing(start + step * k, self._off)
                d = dist_mm / 10.0
                if -FRONT_ARC <= a <= FRONT_ARC:
                    f = min(f, d)
                elif SIDE_MIN <= a <= SIDE_MAX:
                    l = min(l, d)
                elif -SIDE_MAX <= a <= -SIDE_MIN:
                    r = min(r, d)
        return f, l, r, speed_dps / 6.0

    # -- streaming mode: the controller gets one pretend single-beam reading per step -- #
    def poll(self, max_ms: float = 6.0) -> None:
        """Takes in whatever packets are waiting, and stores their readings for a short time."""
        for p in self._packets(time.monotonic() + max_ms / 1000.0):
            _, start = struct.unpack_from("<HH", p, 2)
            start /= 100.0
            end = struct.unpack_from("<H", p, 42)[0] / 100.0
            step = ((end - start) % 360.0) / (POINTS - 1)
            now = time.monotonic()
            for k in range(POINTS):
                dist_mm, inten = struct.unpack_from("<HB", p, 6 + k * 3)
                if dist_mm == 0 or inten < MIN_INTENSITY:
                    continue
                a = robot_bearing(start + step * k, self._off)
                key = (int(round(a)) + 180) % 360 - 180      # 179.5 to 180 becomes -180, the way sample() looks it up
                self._cloud[key] = (dist_mm / 10.0, now)

    def sample(self, bearing_deg: float, window: int = LD19_WINDOW_DEG,
               max_age_s: float = LD19_MAX_AGE_S) -> float:
        """Returns the nearest recent reading within +/-window degrees of `bearing_deg`, in cm
        (BIG_CM if there is none)."""
        b = int(round(bearing_deg))
        now = time.monotonic()
        best = BIG_CM
        for d in range(-window, window + 1):
            v = self._cloud.get((b + d + 180) % 360 - 180)
            if v and now - v[1] < max_age_s and v[0] < best:
                best = v[0]
        return best

    def nearest_bearing(self, timeout_s: float = 2.0, lo_cm: float = 20.0,
                        hi_cm: float = 80.0):
        """FOR CALIBRATION ONLY. Finds the single closest reading between lo_cm and hi_cm
        and returns its direction (degrees, anticlockwise, with no forward offset applied).
        Stand a dowel straight ahead and run this; the direction it returns is the forward
        offset. It returns (direction_deg, distance_cm), or None if nothing is found."""
        best = None
        for p in self._packets(time.monotonic() + timeout_s):
            _, start = struct.unpack_from("<HH", p, 2)
            start /= 100.0
            end = struct.unpack_from("<H", p, 42)[0] / 100.0
            step = ((end - start) % 360.0) / (POINTS - 1)
            for k in range(POINTS):
                dist_mm, inten = struct.unpack_from("<HB", p, 6 + k * 3)
                d = dist_mm / 10.0
                if dist_mm == 0 or inten < MIN_INTENSITY or not (lo_cm <= d <= hi_cm):
                    continue
                a = robot_bearing(start + step * k)
                if best is None or d < best[1]:
                    best = (a, d)
        return best
