"""
sensors.py  —  the ONLY thing that differs between the two experimental conditions.

Both classes expose exactly the same method:

    scan() -> list[tuple[float, float]]      # [(angle_deg, distance_cm), ...]

angle_deg 0 = straight ahead, + = left, - = right, for the angles in ANGLES.
avoidance.py consumes that list and never knows which sensor produced it.

STATUS: skeleton. The LiDAR packet parser and the servo timing need to be
finished and bench-tested in Week 3 (see docs/build-guide.md). Run the selftests:

    python -m src.robot.sensors --selftest lidar
    python -m src.robot.sensors --selftest ultrasonic
"""

from __future__ import annotations

import sys
import time
from dataclasses import dataclass

ANGLES = [-90, -75, -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60, 75, 90]

LIDAR_PORT = "/dev/ttyUSB0"
LIDAR_BAUD = 230400
LIDAR_FORWARD_OFFSET_DEG = 0.0   # measured in Week 3: value that puts the module's
                                 # 0 mark at "robot forward"

TRIG_PIN = 23
ECHO_PIN = 24
SERVO_PIN = 25
SOUND_CM_PER_S = 34300.0


# --------------------------------------------------------------------------- #
class LidarSensor:
    """LDROBOT LD19 / D300. Streams 47-byte packets, 12 points each, ~10 Hz."""

    def __init__(self, port: str = LIDAR_PORT, baud: int = LIDAR_BAUD):
        import serial  # pyserial
        self._ser = serial.Serial(port, baud, timeout=1.0)
        self._latest: dict[int, float] = {}   # int(angle_deg) -> distance_cm
        self.last_scan_latency_ms = 0.0

    # -- packet parsing -------------------------------------------------------
    # Packet layout (little-endian):
    #   0x54 | ver/len | speed(2) | start_angle(2, deg*100) |
    #   12 x [dist(2, mm) | intensity(1)] | end_angle(2, deg*100) | ts(2) | crc(1)
    def _read_one_revolution(self) -> None:
        t0 = time.perf_counter()
        seen_start = None
        pts: dict[int, float] = {}
        while True:
            if self._ser.read(1) != b"\x54":
                continue
            hdr = self._ser.read(46)
            if len(hdr) != 46:
                continue
            start = int.from_bytes(hdr[3:5], "little") / 100.0
            end = int.from_bytes(hdr[43:45], "little") / 100.0
            span = (end - start) % 360.0
            step = span / 11.0 if span else 0.0
            for i in range(12):
                off = 5 + i * 3
                dist_mm = int.from_bytes(hdr[off:off + 2], "little")
                ang = (start + step * i) % 360.0
                if dist_mm > 0:
                    # convert to robot frame: forward = 0, + = left
                    a = ((ang - LIDAR_FORWARD_OFFSET_DEG + 180) % 360) - 180
                    pts[round(a)] = dist_mm / 10.0
            if seen_start is None:
                seen_start = start
            elif abs(((start - seen_start + 180) % 360) - 180) < step * 1.5:
                break
        self._latest = pts
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0

    @staticmethod
    def _nearest(pts: dict[int, float], target: int, window: int = 3) -> float:
        cands = [pts[a] for a in range(target - window, target + window + 1) if a in pts]
        return min(cands) if cands else float("inf")

    def scan(self) -> list[tuple[float, float]]:
        self._read_one_revolution()
        return [(float(a), self._nearest(self._latest, a)) for a in ANGLES]

    def close(self) -> None:
        self._ser.close()


# --------------------------------------------------------------------------- #
class UltrasonicSensor:
    """HC-SR04 on an SG90 servo, swept through ANGLES to build the same map."""

    def __init__(self):
        from gpiozero import DistanceSensor, AngularServo
        # DistanceSensor handles TRIG/ECHO timing; max_distance in metres
        self._us = DistanceSensor(echo=ECHO_PIN, trigger=TRIG_PIN,
                                  max_distance=3.0, queue_len=3)
        self._servo = AngularServo(SERVO_PIN, min_angle=-90, max_angle=90,
                                   min_pulse_width=0.5e-3, max_pulse_width=2.4e-3)
        self._servo.angle = 0
        time.sleep(0.4)
        self.last_scan_latency_ms = 0.0
        self.settle_s = 0.12    # servo move + acoustic settle; measure in Week 3

    def scan(self) -> list[tuple[float, float]]:
        t0 = time.perf_counter()
        out: list[tuple[float, float]] = []
        for a in ANGLES:                      # sweep in order (then reverse next call)
            self._servo.angle = a
            time.sleep(self.settle_s)
            d_cm = self._us.distance * 100.0   # gpiozero returns metres
            if d_cm <= 0 or d_cm >= 300:
                d_cm = float("inf")            # no echo == treat as clear
            out.append((float(a), d_cm))
        ANGLES.reverse()                       # serpentine: halves servo travel
        out.sort(key=lambda p: ANGLES_SORT.index(int(p[0])))
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return out

    def close(self) -> None:
        self._servo.angle = 0


ANGLES_SORT = sorted(ANGLES)


# --------------------------------------------------------------------------- #
@dataclass
class FakeSensor:
    """Offline stub so avoidance.py can be dry-run on the laptop with no hardware."""
    wall_cm: float = 45.0
    last_scan_latency_ms: float = 0.0

    def scan(self) -> list[tuple[float, float]]:
        return [(float(a), self.wall_cm if abs(a) <= 20 else 200.0) for a in ANGLES_SORT]

    def close(self) -> None:  # noqa: D401
        pass


def make_sensor(name: str):
    return {"lidar": LidarSensor, "ultrasonic": UltrasonicSensor,
            "fake": FakeSensor}[name]()


# --------------------------------------------------------------------------- #
def _selftest(name: str) -> None:
    s = make_sensor(name)
    try:
        for _ in range(5):
            rows = s.scan()
            line = " ".join(f"{a:+4.0f}:{d:4.0f}" if d != float('inf') else f"{a:+4.0f}:  --"
                            for a, d in rows)
            print(f"[{s.last_scan_latency_ms:6.1f} ms] {line}")
            time.sleep(0.2)
    finally:
        s.close()


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--selftest":
        _selftest(sys.argv[2])
    else:
        print(__doc__)
