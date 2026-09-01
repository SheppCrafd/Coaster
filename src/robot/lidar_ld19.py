"""
lidar_ld19.py  --  complete driver for the LDROBOT LD19 / D300 / STL-19P.

The module streams fixed 47-byte packets at 230400 8N1 with no handshake. Each
packet carries 12 (distance, intensity) samples plus a start and end angle; the
per-sample angle is linearly interpolated between them. Byte 47 is a CRC-8 over
the first 46 bytes (LDROBOT's table, identical across LD06/LD19/D300).

Public API:

    dev = LD19("/dev/ttyUSB0")
    dev.start()                       # spawns the read thread
    cloud = dev.latest_cloud()        # {int_deg_in_robot_frame: (dist_cm, intensity)}
    rpm   = dev.speed_rpm()
    dev.stop()

Angles are converted to the robot frame here: 0 = straight ahead, + = left,
range [-180, 180). Set FORWARD_OFFSET_DEG (or pass forward_offset_deg=) to the
LD19 raw angle that points at "robot forward" -- find it with calibrate.py.
"""

from __future__ import annotations

import struct
import threading
import time

HEADER = 0x54
VERLEN = 0x2C            # 12 points per packet
PACKET_LEN = 47
POINTS = 12

# LDROBOT CRC-8 table (poly 0x4D, from the official LD06/LD19 SDK)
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

FORWARD_OFFSET_DEG = 0.0     # LD19 raw angle that points at robot-forward (calibrate.py)
MIN_INTENSITY = 5           # drop very weak returns (dark / edge / rain artefacts)


def crc8(data: bytes) -> int:
    c = 0
    for b in data:
        c = _CRC[(c ^ b) & 0xFF]
    return c


class LD19:
    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 230400,
                 forward_offset_deg: float = FORWARD_OFFSET_DEG):
        import serial
        self._ser = serial.Serial(port, baud, timeout=0.2)
        self._offset = forward_offset_deg
        self._buf = bytearray()
        self._cloud: dict[int, tuple[float, int]] = {}
        self._acc: dict[int, tuple[float, int]] = {}
        self._last_start = None
        self._speed_dps = 0.0
        self._lock = threading.Lock()
        self._run = False
        self._thread: threading.Thread | None = None
        self._last_packet_t = 0.0

    # -- lifecycle ------------------------------------------------------- #
    def start(self) -> None:
        self._run = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._run = False
        if self._thread:
            self._thread.join(timeout=1.0)
        self._ser.close()

    # -- reads --------------------------------------------------------- #
    def latest_cloud(self) -> dict[int, tuple[float, int]]:
        with self._lock:
            return dict(self._cloud)

    def speed_rpm(self) -> float:
        return self._speed_dps / 6.0

    def is_fresh(self, max_age_s: float = 0.5) -> bool:
        return (time.monotonic() - self._last_packet_t) < max_age_s

    # -- internals --------------------------------------------------- #
    def _reader(self) -> None:
        while self._run:
            chunk = self._ser.read(512)
            if not chunk:
                continue
            self._buf += chunk
            self._consume()

    def _consume(self) -> None:
        b = self._buf
        i = 0
        n = len(b)
        while n - i >= PACKET_LEN:
            if b[i] != HEADER or b[i + 1] != VERLEN:
                i += 1
                continue
            pkt = bytes(b[i:i + PACKET_LEN])
            if crc8(pkt[:46]) != pkt[46]:
                i += 1
                continue
            self._parse(pkt)
            i += PACKET_LEN
        del b[:i]

    def _parse(self, p: bytes) -> None:
        speed, start_a = struct.unpack_from("<HH", p, 2)
        end_a = struct.unpack_from("<H", p, 42)[0]
        self._speed_dps = speed
        self._last_packet_t = time.monotonic()

        start = start_a / 100.0
        end = end_a / 100.0
        span = (end - start) % 360.0
        step = span / (POINTS - 1) if span else 0.0

        for k in range(POINTS):
            dist_mm, inten = struct.unpack_from("<HB", p, 6 + k * 3)
            if dist_mm == 0 or inten < MIN_INTENSITY:
                continue
            raw = (start + step * k) % 360.0
            a = ((raw - self._offset + 180.0) % 360.0) - 180.0     # robot frame
            key = int(round(a))
            prev = self._acc.get(key)
            if prev is None or dist_mm / 10.0 < prev[0]:
                self._acc[key] = (dist_mm / 10.0, inten)

        # a revolution completes when the start angle wraps past the first one seen
        if self._last_start is None:
            self._last_start = start
        elif start < self._last_start - 10.0:                       # wrapped
            with self._lock:
                self._cloud = self._acc
            self._acc = {}
            self._last_start = start
        else:
            self._last_start = start


def nearest(cloud: dict[int, tuple[float, int]], target: float, window: int = 3) -> float:
    """Nearest measured distance (cm) to `target` degrees, else +inf."""
    best = float("inf")
    t = int(round(target))
    for d in range(-window, window + 1):
        v = cloud.get((t + d + 180) % 360 - 180)
        if v is not None and v[0] < best:
            best = v[0]
    return best
