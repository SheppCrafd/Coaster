"""
sensors.py  —  the ONLY thing that differs between the two experimental conditions.

Both classes expose exactly the same method:

    scan() -> list[tuple[float, float]]      # [(angle_deg, distance_cm), ...]

angle_deg 0 = straight ahead, + = left, - = right, for the angles in ANGLES.
avoidance.py consumes that list and never knows which sensor produced it.

BOTH sensors are 360-degree spinning scanners: the LD19 spins its laser; the
ultrasonic spins the HC-SR04 on a continuous-rotation servo, with an AS5600
magnetic encoder reporting the true rotor angle (the analogue of the LD19's own
angle output) and a slip ring carrying the HC-SR04's wires.

STATUS: skeleton. The LiDAR packet parser, the AS5600 read, and the spin-speed
calibration need bench work in Week 3 (see docs/build-guide.md). Selftests:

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
LIDAR_FORWARD_OFFSET_DEG = 0.0   # measured in Week 3: puts the module's 0 mark at "robot forward"

TRIG_PIN = 23
ECHO_PIN = 24
CRSERVO_PIN = 25                 # continuous-rotation servo PWM
SOUND_CM_PER_S = 34300.0

AS5600_ADDR = 0x36              # I2C; RAW ANGLE registers 0x0C (hi) / 0x0D (lo), 12-bit
AS5600_I2C_BUS = 1
SONAR_FORWARD_OFFSET_DEG = 0.0  # measured: AS5600 reading when the HC-SR04 faces robot-forward
SONAR_SPIN_VALUE = 0.35        # CR-servo `.value` for ~1.25 rev/s -- CALIBRATE in Week 3
SONAR_SPIN_SIGN = +1           # flip if the encoder angle runs backwards vs the spin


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
    """
    A 360-degree spinning sonar: a continuous-rotation servo spins the HC-SR04;
    an AS5600 magnetic encoder gives the rotor angle; a slip ring carries the
    HC-SR04 wires. scan() collects one revolution of (angle, distance) points
    and resamples them to ANGLES -- exactly like LidarSensor.
    """

    def __init__(self):
        from gpiozero import DistanceSensor, Servo
        import smbus2
        self._us = DistanceSensor(echo=ECHO_PIN, trigger=TRIG_PIN,
                                  max_distance=4.0, queue_len=1)   # queue_len 1 = fast
        self._servo = Servo(CRSERVO_PIN, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3)
        self._bus = smbus2.SMBus(AS5600_I2C_BUS)
        self._servo.value = SONAR_SPIN_VALUE                       # start spinning
        time.sleep(1.0)                                            # spin-up
        self.last_scan_latency_ms = 0.0

    def _angle_deg(self) -> float:
        hi = self._bus.read_byte_data(AS5600_ADDR, 0x0C)
        lo = self._bus.read_byte_data(AS5600_ADDR, 0x0D)
        raw = ((hi & 0x0F) << 8) | lo                             # 0..4095
        a = SONAR_SPIN_SIGN * raw * 360.0 / 4096.0 - SONAR_FORWARD_OFFSET_DEG
        return ((a + 180.0) % 360.0) - 180.0                      # -> [-180, 180), + = left

    @staticmethod
    def _nearest(cloud: list[tuple[float, float]], target: float, window: float = 12.0) -> float:
        cands = [d for a, d in cloud if abs(((a - target + 180) % 360) - 180) <= window]
        return min(cands) if cands else float("inf")

    def scan(self) -> list[tuple[float, float]]:
        t0 = time.perf_counter()
        cloud: list[tuple[float, float]] = []
        a0 = self._angle_deg()
        unwrapped = 0.0
        prev = a0
        # keep pinging until the rotor has covered a full turn
        while abs(unwrapped) < 362.0 and (time.perf_counter() - t0) < 3.0:
            d_cm = self._us.distance * 100.0                      # gpiozero returns metres
            a = self._angle_deg()
            if d_cm <= 2.0 or d_cm >= 395.0:
                d_cm = float("inf")                               # no echo -> clear
            cloud.append((a, d_cm))
            step = ((a - prev + 180) % 360) - 180
            unwrapped += step
            prev = a
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return [(float(t), self._nearest(cloud, t)) for t in ANGLES]

    def close(self) -> None:
        self._servo.value = 0.0
        self._servo.detach()
        self._bus.close()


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
