"""
sensors.py  --  the ONLY thing that differs between the two experimental conditions.

Both classes expose exactly the same method:

    scan() -> list[tuple[float, float]]      # [(angle_deg, distance_cm), ...] at ANGLES

angle_deg 0 = straight ahead, + = left, - = right.  avoidance.decide() consumes
that list and never knows which sensor produced it.

BOTH sensors are 360-degree spinning scanners:
  * LidarSensor      -- LDROBOT LD19, driver in lidar_ld19.py (packet + CRC + threaded reader)
  * UltrasonicSensor -- HC-SR04 on an FS90R continuous-rotation servo, rotor angle
                        from an AS5600 magnetic encoder (I2C), wires via a slip ring

Bench test (on the Pi):
    python -m src.robot.sensors --selftest lidar
    python -m src.robot.sensors --selftest ultrasonic
Calibrate offsets / speed first with:  python -m src.robot.calibrate
"""

from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass

from . import lidar_ld19

ANGLES = [-90, -75, -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60, 75, 90]
ANGLES_SORT = sorted(ANGLES)

# ---- pins / bus (BCM numbering) ------------------------------------------- #
LIDAR_PORT = "/dev/ttyUSB0"
TRIG_PIN = 23
ECHO_PIN = 24
CRSERVO_PIN = 25
AS5600_ADDR = 0x36
AS5600_I2C_BUS = 1

# ---- calibrated constants (set by src/robot/calibrate.py) --------------- #
LIDAR_FORWARD_OFFSET_DEG = 0.0
SONAR_FORWARD_OFFSET_DEG = 0.0
SONAR_SPIN_VALUE = 0.35       # FS90R .value for ~1.25 rev/s
SONAR_SPIN_SIGN = +1          # +1 if encoder angle increases with the spin, else -1

CLEAR_CM = 400.0             # "no return / too far" sentinel handed to avoidance


# --------------------------------------------------------------------------- #
class LidarSensor:
    """LDROBOT LD19 -- threaded reader; scan() resamples the latest cloud to ANGLES."""

    def __init__(self, port: str = LIDAR_PORT):
        self._dev = lidar_ld19.LD19(port, forward_offset_deg=LIDAR_FORWARD_OFFSET_DEG)
        self._dev.start()
        self.last_scan_latency_ms = 0.0
        t0 = time.monotonic()
        while not self._dev.is_fresh() and time.monotonic() - t0 < 3.0:
            time.sleep(0.05)

    def scan(self) -> list[tuple[float, float]]:
        t0 = time.perf_counter()
        cloud = self._dev.latest_cloud()
        rpm = self._dev.speed_rpm()
        self.last_scan_latency_ms = (1000.0 / (rpm / 60.0)) if rpm > 30 else 100.0
        out = []
        for a in ANGLES:
            d = lidar_ld19.nearest(cloud, a)
            out.append((float(a), CLEAR_CM if math.isinf(d) else d))
        # perf_counter delta here is just the resample cost, not the scan time
        _ = time.perf_counter() - t0
        return out

    def close(self) -> None:
        self._dev.stop()


# --------------------------------------------------------------------------- #
class UltrasonicSensor:
    """
    HC-SR04 spun continuously by an FS90R; AS5600 gives the rotor angle. scan()
    collects one revolution of (angle, distance) and resamples to ANGLES.
    """

    def __init__(self):
        from gpiozero import DistanceSensor, Servo
        import smbus2
        self._us = DistanceSensor(echo=ECHO_PIN, trigger=TRIG_PIN,
                                  max_distance=4.0, queue_len=1)
        self._servo = Servo(CRSERVO_PIN, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3)
        self._bus = smbus2.SMBus(AS5600_I2C_BUS)
        self._servo.value = SONAR_SPIN_VALUE
        self.last_scan_latency_ms = 0.0
        time.sleep(1.0)                       # spin-up

    def angle_deg(self) -> float:
        hi = self._bus.read_byte_data(AS5600_ADDR, 0x0C)
        lo = self._bus.read_byte_data(AS5600_ADDR, 0x0D)
        raw = ((hi & 0x0F) << 8) | lo                        # 0..4095
        a = SONAR_SPIN_SIGN * raw * 360.0 / 4096.0 - SONAR_FORWARD_OFFSET_DEG
        return ((a + 180.0) % 360.0) - 180.0

    @staticmethod
    def _nearest(cloud: list[tuple[float, float]], target: float, window: float = 12.0) -> float:
        best = float("inf")
        for a, d in cloud:
            if abs(((a - target + 180) % 360) - 180) <= window and d < best:
                best = d
        return best

    def scan(self) -> list[tuple[float, float]]:
        t0 = time.perf_counter()
        cloud: list[tuple[float, float]] = []
        prev = self.angle_deg()
        unwrapped = 0.0
        while abs(unwrapped) < 362.0 and (time.perf_counter() - t0) < 3.0:
            d_cm = self._us.distance * 100.0                 # gpiozero -> metres
            a = self.angle_deg()
            if d_cm <= 2.0 or d_cm >= 395.0:
                d_cm = CLEAR_CM
            cloud.append((a, d_cm))
            unwrapped += ((a - prev + 180) % 360) - 180
            prev = a
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return [(float(t), min(self._nearest(cloud, t), CLEAR_CM)) for t in ANGLES]

    def close(self) -> None:
        try:
            self._servo.value = 0.0
            self._servo.detach()
        finally:
            self._bus.close()


# --------------------------------------------------------------------------- #
@dataclass
class FakeSensor:
    """Offline stub so avoidance.py can be dry-run on a laptop with no hardware."""
    wall_cm: float = 45.0
    last_scan_latency_ms: float = 0.0

    def scan(self) -> list[tuple[float, float]]:
        return [(float(a), self.wall_cm if abs(a) <= 20 else CLEAR_CM) for a in ANGLES_SORT]

    def close(self) -> None:
        pass


def make_sensor(name: str):
    return {"lidar": LidarSensor, "ultrasonic": UltrasonicSensor, "fake": FakeSensor}[name]()


# --------------------------------------------------------------------------- #
def _selftest(name: str) -> None:
    s = make_sensor(name)
    try:
        for _ in range(10):
            rows = s.scan()
            line = " ".join(f"{a:+4.0f}:{d:4.0f}" if d < CLEAR_CM else f"{a:+4.0f}:  --"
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
