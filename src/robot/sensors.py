"""
sensors.py  --  the ONLY thing that differs between the two experimental conditions.

Both classes expose exactly the same method:

    read() -> (front_cm, left_cm, right_cm)

= the nearest obstacle straight ahead, to the left, to the right. That is the
entire input to avoidance.decide(). No point cloud, no angle list.

  * LidarSensor      -- LDROBOT LD19 (lidar_ld19.py): one revolution -> 3 minima
  * UltrasonicSensor -- HC-SR04 on an FS90R continuous servo; rotor angle from an
                        AS5600 encoder (I2C); one revolution -> 3 minima

Bench test on the Pi:
    python -m src.robot.sensors --selftest lidar
    python -m src.robot.sensors --selftest ultrasonic
Calibrate the offsets / speed first:  python -m src.robot.calibrate
"""

from __future__ import annotations

import sys
import threading
import time
from dataclasses import dataclass

from . import lidar_ld19
from .sensor_timing import (SONAR_MAX_DISTANCE_M, SONAR_PING_PERIOD_S, SONAR_NO_ECHO_PULSE_S,
                            SPEED_OF_SOUND_MPS)
from .avoidance import FRONT_ARC, SIDE_MIN, SIDE_MAX

# ---- pins / bus (BCM) --------------------------------------------------- #
LIDAR_PORT = "/dev/serial0"  # LD19 wires direct to the Pi 4 GPIO UART (not the USB adapter)
TRIG_PIN = 23
ECHO_PIN = 24
CRSERVO_PIN = 25
AS5600_ADDR = 0x36
AS5600_I2C_BUS = 1

# ---- calibrated constants (set by src/robot/calibrate.py) ------------- #
LIDAR_FORWARD_OFFSET_DEG = 0.0
SONAR_FORWARD_OFFSET_DEG = 0.0
SONAR_SPIN_VALUE = 0.35     # servo command; its sign makes the rotor turn counter-clockwise
SONAR_SPIN_SIGN = +1        # AS5600 raw direction that reads counter-clockwise as positive

BIG_CM = 1200.0     # >= world2d.BEAM_MAX_M*100 -> maps to "no echo" (LD19 rated 12 m)
STREAM_SWEEP_DPS = 450.0     # virtual single-beam sweep rate (deg/s); 9 deg/step at 50 Hz.
                            # MUST match sim/rl/world2d.LIDAR_STREAM_SWEEP_DPS

# ---- self-occlusion: a fixed body-frame arc where the sensor sees its own
# structure (sonar: the AS5600 encoder gantry; lidar: the LD19 ribbon sector), not
# the room -> report "no echo". RTSG: these MUST equal hardware/params.py
# (SONAR_BLIND_*) and sim/domain_randomization.py's PINNED values -- the sim
# (sim/rl/world2d.beam_reading) nulls the identical arc. hardware/verify_fit.py
# asserts SONAR_BLIND_HALF_DEG == the CAD shadow and that this file and the
# simulator use the same value.
SONAR_BLIND_HALF_DEG = 2.92
SONAR_BLIND_CENTER_DEG = 180.0      # dead astern, in the raw AS5600 (rotor-vs-base) frame
LIDAR_BLIND_HALF_DEG = 0.0
LIDAR_BLIND_CENTER_DEG = 180.0


def sonar_bearing(raw_counts: int, sign: int = None, offset_deg: float = None) -> float:
    """AS5600 raw count (0..4095) -> rotor bearing, degrees counter-clockwise from
    dead ahead, in [-180, 180). `sign` makes counter-clockwise positive (set by
    `calibrate sonar-dir`); `offset_deg` is sign * raw angle with the head dead ahead
    (`calibrate sonar-offset`)."""
    sign = SONAR_SPIN_SIGN if sign is None else sign
    offset_deg = SONAR_FORWARD_OFFSET_DEG if offset_deg is None else offset_deg
    a = sign * raw_counts * 360.0 / 4096.0 - offset_deg
    return ((a + 180.0) % 360.0) - 180.0


def _in_blind_arc(deg: float, center: float, half: float) -> bool:
    return half > 0.0 and abs((deg - center + 180.0) % 360.0 - 180.0) <= half


# --------------------------------------------------------------------------- #
class LidarSensor:
    def __init__(self, port: str = LIDAR_PORT):
        self._dev = lidar_ld19.LD19(port, forward_offset_deg=LIDAR_FORWARD_OFFSET_DEG)
        self.last_scan_latency_ms = 0.0
        self._vbear = 0.0

    def read(self) -> tuple[float, float, float]:
        """Reflex baseline: one revolution -> (front, left, right) minima."""
        t0 = time.perf_counter()
        f, l, r, rpm = self._dev.read_sectors()
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return f, l, r

    def read_stream(self, dt: float = 0.02) -> tuple[float, float]:
        """ONE (bearing_deg, range_cm) from a virtual single beam, for the 50 Hz controller."""
        t0 = time.perf_counter()
        self._dev.poll(6.0)
        self._vbear = (self._vbear + STREAM_SWEEP_DPS * dt + 180.0) % 360.0 - 180.0
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        # self-occlusion: the LD19's own ribbon-exit sector -> no return (RTSG:
        # sim/rl/world2d.beam_reading nulls the identical arc)
        if _in_blind_arc(self._vbear, LIDAR_BLIND_CENTER_DEG, LIDAR_BLIND_HALF_DEG):
            return self._vbear, BIG_CM
        r = self._dev.sample(self._vbear)
        return self._vbear, (BIG_CM if r >= BIG_CM else r)

    def close(self) -> None:
        self._dev.close()


# --------------------------------------------------------------------------- #
class UltrasonicSensor:
    def __init__(self):
        from gpiozero import Servo
        import pigpio
        import smbus2
        self._servo = Servo(CRSERVO_PIN, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3)
        self._bus = smbus2.SMBus(AS5600_I2C_BUS)
        self._pi = pigpio.pi()
        self._pi.set_mode(TRIG_PIN, pigpio.OUTPUT)
        self._pi.set_mode(ECHO_PIN, pigpio.INPUT)
        self._rise = None
        self._fall = None
        self._echo_cb = self._pi.callback(ECHO_PIN, pigpio.EITHER_EDGE, self._on_echo_edge)
        self._latest = (0.0, BIG_CM)          # (rotor bearing when pinged, range_cm)
        self._running = True
        self._servo.value = SONAR_SPIN_VALUE
        self.last_scan_latency_ms = 0.0
        time.sleep(1.0)                       # spin-up
        self._thread = threading.Thread(target=self._ping_loop, daemon=True)
        self._thread.start()

    def _on_echo_edge(self, gpio, level, tick):
        if level == 1:
            self._rise = tick
        elif level == 0:
            self._fall = tick

    def _ping_loop(self) -> None:
        """Every SONAR_PING_PERIOD_S (or when the last echo pulse ends): read the rotor angle, fire a 10 us
        trigger, time the echo pulse with pigpio's microsecond edge ticks, and publish
        (angle at the ping, range). sim/rl/world2d._ping_cycle models exactly this."""
        while self._running:
            self._rise = self._fall = None
            angle = self.angle_deg()
            t_fire = time.perf_counter()
            self._pi.gpio_trigger(TRIG_PIN, 10, 1)
            t_end = time.perf_counter() + SONAR_NO_ECHO_PULSE_S + 0.002
            while self._fall is None and time.perf_counter() < t_end:
                time.sleep(0.0005)
            rise, fall = self._rise, self._fall
            if rise is not None and fall is not None:
                dt_us = (fall - rise) & 0xFFFFFFFF
                d_cm = dt_us * 1e-6 * SPEED_OF_SOUND_MPS / 2.0 * 100.0
            else:
                d_cm = BIG_CM
            self._latest = (angle, d_cm if 2.0 < d_cm < SONAR_MAX_DISTANCE_M * 100.0 - 5.0 else BIG_CM)
            time.sleep(max(0.0, t_fire + SONAR_PING_PERIOD_S - time.perf_counter()))

    def angle_deg(self) -> float:
        hi = self._bus.read_byte_data(AS5600_ADDR, 0x0C)
        lo = self._bus.read_byte_data(AS5600_ADDR, 0x0D)
        return sonar_bearing(((hi & 0x0F) << 8) | lo)

    def read(self) -> tuple[float, float, float]:
        t0 = time.perf_counter()
        f = l = r = BIG_CM
        prev = self.angle_deg()
        unwrapped = 0.0
        while abs(unwrapped) < 362.0 and (time.perf_counter() - t0) < 3.0:
            a, d_cm = self._latest
            if d_cm < BIG_CM and not _in_blind_arc(a, SONAR_BLIND_CENTER_DEG, SONAR_BLIND_HALF_DEG):
                if -FRONT_ARC <= a <= FRONT_ARC:
                    f = min(f, d_cm)
                elif SIDE_MIN <= a <= SIDE_MAX:
                    l = min(l, d_cm)
                elif -SIDE_MAX <= a <= -SIDE_MIN:
                    r = min(r, d_cm)
            unwrapped += ((a - prev + 180) % 360) - 180
            prev = a
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return f, l, r

    def read_stream(self, dt: float = 0.02) -> tuple[float, float]:
        """The latest finished ping -> (rotor bearing when it was fired, range_cm), for the
        50 Hz controller. Never blocks: the ping thread does the waiting."""
        t0 = time.perf_counter()
        a, d_cm = self._latest
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        # self-occlusion: the AS5600 encoder gantry -> no echo in a fixed rear arc
        # (RTSG: sim/rl/world2d.beam_reading nulls the identical arc)
        if _in_blind_arc(a, SONAR_BLIND_CENTER_DEG, SONAR_BLIND_HALF_DEG):
            return a, BIG_CM
        return a, d_cm

    def close(self) -> None:
        self._running = False
        try:
            self._servo.value = 0.0
            self._servo.detach()
        finally:
            self._echo_cb.cancel()
            self._pi.stop()
            self._bus.close()


# --------------------------------------------------------------------------- #
@dataclass
class FakeSensor:
    """Offline stub -- a wall straight ahead, sides open."""
    wall_cm: float = 45.0
    last_scan_latency_ms: float = 0.0
    _b: float = 0.0

    def read(self) -> tuple[float, float, float]:
        return self.wall_cm, BIG_CM, BIG_CM

    def read_stream(self, dt: float = 0.02) -> tuple[float, float]:
        self._b = (self._b + STREAM_SWEEP_DPS * dt + 180.0) % 360.0 - 180.0
        return self._b, (self.wall_cm if abs(self._b) <= 20 else BIG_CM)

    def close(self) -> None:
        pass


def make_sensor(name: str):
    return {"lidar": LidarSensor, "ultrasonic": UltrasonicSensor, "fake": FakeSensor}[name]()


# --------------------------------------------------------------------------- #
def _selftest(name: str) -> None:
    s = make_sensor(name)
    try:
        for _ in range(15):
            f, l, r = s.read()
            g = lambda v: f"{v:5.0f}" if v < BIG_CM else "  -- "
            print(f"[{s.last_scan_latency_ms:6.1f} ms]  front {g(f)}  left {g(l)}  right {g(r)}")
            time.sleep(0.15)
    finally:
        s.close()


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--selftest":
        _selftest(sys.argv[2])
    else:
        print(__doc__)
