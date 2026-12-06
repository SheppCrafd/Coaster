"""
sensors.py  --  the ONLY thing that differs between the two test conditions.

Both sensor classes have exactly the same method:

    read() -> (front_cm, left_cm, right_cm)

It gives the distance to the nearest thing straight ahead, to the left, and to the
right. That is all the input avoidance.decide() gets. There is no list of points and no
list of angles.

  * LidarSensor      -- the LDROBOT LD19 (lidar_ld19.py): one turn gives 3 smallest distances
  * UltrasonicSensor -- an HC-SR04 on an FS90R continuous-turn servo. An AS5600 angle
                        sensor (on the I2C bus) reports the angle of the turning head.
                        One turn gives 3 smallest distances.

To test a sensor on the bench, run this on the Pi:
    python -m src.robot.sensors --selftest lidar
    python -m src.robot.sensors --selftest ultrasonic
Calibrate the offsets and the speed first:  python -m src.robot.calibrate
"""

from __future__ import annotations

import sys
import threading
import time
from dataclasses import dataclass

from . import calibration as _cal
from . import lidar_ld19
from .sensor_timing import (LD19_WINDOW_DEG, SONAR_MAX_DISTANCE_M, SONAR_PING_PERIOD_S, SONAR_NO_ECHO_PULSE_S,
                            SPEED_OF_SOUND_MPS, SONAR_MIN_VALID_CM, SONAR_SWEEP_FROM_DEG, SONAR_SWEEP_TO_DEG,
                            SONAR_SWEEP_POLL_S, sweep_direction)
from .avoidance import FRONT_ARC, SIDE_MIN, SIDE_MAX

# ---- pins and bus (Pi GPIO numbers) ------------------------------------- #
LIDAR_PORT = "/dev/serial0"  # the LD19 is wired straight to the Pi 4's serial pins (not through the USB adapter)
TRIG_PIN = 23
ECHO_PIN = 24
CRSERVO_PIN = 25
AS5600_ADDR = 0x36
AS5600_I2C_BUS = 1

# ---- values saved by calibration (src/robot/calibrate.py) in calibration.json ---------------- #
# The LD19's 0 degrees is the arrow on its top. Its mount only fits one way, with the arrow pointing
# 90 degrees to the robot's LEFT, so this is fixed by the build, not calibrated. (robot_bearing =
# -raw - offset: the arrow must read +90, so the offset is -90.) The LiDAR selftest checks it.
LIDAR_FORWARD_OFFSET_DEG = -90.0
SONAR_FORWARD_OFFSET_DEG = _cal.get("SONAR_FORWARD_OFFSET_DEG", 0.0)
SONAR_SPIN_VALUE = _cal.get("SONAR_SPIN_VALUE", -0.50)   # the servo setting. Its sign makes the head turn anticlockwise
SONAR_SPIN_SIGN = _cal.get("SONAR_SPIN_SIGN", 1)        # which way the AS5600's raw count must be read so that anticlockwise is positive
# Nominal head speed in turns per second. Verify it with `calibrate spin` on the assembled
# robot. The simulation uses the same nominal value through `sonar_spin_hz`.
SONAR_SPIN_HZ = 1.0

BIG_CM = 1200.0     # at least world2d.BEAM_MAX_M*100. It means "no echo" (the LD19 reaches 12 m)
STREAM_SWEEP_DPS = 450.0     # the speed of the pretend single beam, in degrees per second. That is 9 degrees per step at 50 Hz.
                            # It MUST match sim/rl/world2d.LIDAR_STREAM_SWEEP_DPS

# ---- parts that block the view ------------------------------------------ #
# Each sensor can see part of its own mount at one fixed angle, not the room. At that
# angle it must report "no echo". The simulation has to be identical to the real robot,
# so these numbers MUST equal hardware/params.py (SONAR_BLIND_*) and the fixed values in
# sim/domain_randomization.py. The simulation (sim/rl/world2d.beam_reading) blanks out the
# same angles. hardware/verify_fit.py checks that SONAR_BLIND_HALF_DEG equals the shadow in
# the 3D design, and that this file and the simulation use the same value.
# Ultrasonic: the AS5600 gantry blocks the view. LiDAR: the place where the LD19's ribbon cable leaves it.
SONAR_BLIND_HALF_DEG = 2.74
SONAR_BLIND_CENTER_DEG = 180.0      # straight behind, in the raw AS5600 frame (the head relative to the base)
LIDAR_BLIND_HALF_DEG = 0.0
LIDAR_BLIND_CENTER_DEG = 180.0
# The rear roof rises above the sensor plane behind the head, so both sensors see the robot
# over a wide arc straight behind.
# The robot and the simulation blank out that arc (no reading), exactly like the gantry slice.
# hardware/params.rear_roof_shadow_half_deg() works these out; tests/test_rear_roof.py checks them.
ROOF_BLIND_HALF_DEG_LIDAR = 41.0
ROOF_BLIND_HALF_DEG_SONAR = 56.4
SONAR_BLIND_EFF_DEG = max(SONAR_BLIND_HALF_DEG, ROOF_BLIND_HALF_DEG_SONAR)   # what is blanked
# LD19.sample takes the nearest return within +-LD19_WINDOW_DEG, so near the arc's edge it would
# pick up the tub's back wall (6 to 8 cm away): the thrown-away arc is widened by that window.
LIDAR_BLIND_EFF_DEG = max(LIDAR_BLIND_HALF_DEG, ROOF_BLIND_HALF_DEG_LIDAR + LD19_WINDOW_DEG)

# THE SHARED FIELD OF VIEW. Measured 2026-12-02 on the assembled robot, in open space: the
# ultrasonic head hears the robot ITSELF (the raised rear roof, and something on its right side)
# from +103 degrees round the back to -77 degrees (with the head's angle offset corrected to 26.5). Its readings there are thrown away. So that the
# two sensors see exactly the same part of the room (a fair comparison; Micah's decision), the LiDAR
# is blanked over the SAME arc. With 5 degrees of margin: from +98 anticlockwise round the back to
# +288 (= -72). It covers each sensor's own shadows (the roof arcs and the gantry slice above).
FOV_BLIND_FROM_DEG, FOV_BLIND_TO_DEG = 98.0, 288.0
FOV_BLIND_CENTER_DEG = (FOV_BLIND_FROM_DEG + FOV_BLIND_TO_DEG) / 2.0      # 193
FOV_BLIND_HALF_DEG = (FOV_BLIND_TO_DEG - FOV_BLIND_FROM_DEG) / 2.0        # 95
for _c, _h in ((SONAR_BLIND_CENTER_DEG, SONAR_BLIND_EFF_DEG), (LIDAR_BLIND_CENTER_DEG, LIDAR_BLIND_EFF_DEG)):
    assert FOV_BLIND_FROM_DEG <= _c - _h and _c + _h <= FOV_BLIND_TO_DEG, "the shared arc must cover each sensor's own shadow"
# The ultrasonic head sweeps exactly the shared field of view (sensor_timing.sweep_direction).
assert (SONAR_SWEEP_TO_DEG, SONAR_SWEEP_FROM_DEG) == (FOV_BLIND_FROM_DEG, FOV_BLIND_TO_DEG - 360.0), \
    "the sweep's edges must be the shared field of view's edges"


def sonar_bearing(raw_counts: int, sign: int = None, offset_deg: float = None) -> float:
    """Turns the AS5600's raw count (0 to 4095) into the direction of the head, in degrees
    anticlockwise from straight ahead, between -180 and 180. `sign` makes anticlockwise
    positive (set by `calibrate sonar-dir`). `offset_deg` is sign times the raw angle when
    the head points straight ahead (set by `calibrate sonar-offset`)."""
    sign = SONAR_SPIN_SIGN if sign is None else sign
    offset_deg = SONAR_FORWARD_OFFSET_DEG if offset_deg is None else offset_deg
    a = sign * raw_counts * 360.0 / 4096.0 - offset_deg
    return ((a + 180.0) % 360.0) - 180.0


def _in_blind_arc(deg: float, center: float, half: float) -> bool:
    return half > 0.0 and abs((deg - center + 180.0) % 360.0 - 180.0) <= half


def _echo_distance_cm(rise: int | None, fall: int | None) -> float:
    if rise is None or fall is None:
        return BIG_CM

    dt_us = (fall - rise) & 0xFFFFFFFF
    distance_cm = dt_us * 1e-6 * SPEED_OF_SOUND_MPS / 2.0 * 100.0
    if SONAR_MIN_VALID_CM < distance_cm < SONAR_MAX_DISTANCE_M * 100.0 - 5.0:
        return distance_cm
    return BIG_CM


# --------------------------------------------------------------------------- #
class LidarSensor:
    def __init__(self, port: str = LIDAR_PORT):
        self._dev = lidar_ld19.LD19(port, forward_offset_deg=LIDAR_FORWARD_OFFSET_DEG)
        self.last_scan_latency_ms = 0.0
        self._vbear = 0.0

    def read(self) -> tuple[float, float, float]:
        """The simple reference program's reading: one full turn gives the smallest
        distance in front, to the left, and to the right."""
        t0 = time.perf_counter()
        f, l, r, rpm = self._dev.read_sectors()
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return f, l, r

    def read_stream(self, dt: float = 0.02) -> tuple[float, float]:
        """ONE reading, as (direction in degrees, distance in cm), from a pretend single
        beam. The 50-times-a-second controller uses this."""
        t0 = time.perf_counter()
        self._dev.poll(6.0)
        self._vbear = (self._vbear + STREAM_SWEEP_DPS * dt + 180.0) % 360.0 - 180.0
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        # The LD19 can see its own cable exit at one angle, so it gets no return there.
        # The simulation (sim/rl/world2d.beam_reading) blanks out the same angles.
        if _in_blind_arc(self._vbear, FOV_BLIND_CENTER_DEG, FOV_BLIND_HALF_DEG):
            return self._vbear, BIG_CM
        r = self._dev.sample(self._vbear)
        return self._vbear, (BIG_CM if r >= BIG_CM else r)

    def close(self) -> None:
        self._dev.close()


# --------------------------------------------------------------------------- #
class UltrasonicSensor:
    _bus_lock = threading.Lock()   # one I2C bus: the sweep and ping threads both read the AS5600
    _sweep_thread = None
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
        self._latest_lock = threading.Lock()
        self._latest = (0.0, BIG_CM)          # (the head's direction when pinged, the distance in cm)
        self._latest_at = time.monotonic()
        self._running = True
        # The head sweeps the field of view back and forth (sensor_timing.sweep_direction): it starts
        # whichever way leads into the field of view the short way, and the sweep thread turns it round.
        self._dir = sweep_direction(self.angle_deg(), 1)
        self.reversals = 0                    # how many times the head has turned round (read() counts passes with it)
        self._servo.value = SONAR_SPIN_VALUE * self._dir     # SONAR_SPIN_VALUE's sign turns it anticlockwise
        self.last_scan_latency_ms = 0.0
        self._sweep_thread = threading.Thread(target=self._sweep_loop, daemon=True)
        self._sweep_thread.start()
        time.sleep(1.0)                       # wait for the head to reach full speed
        self._thread = threading.Thread(target=self._ping_loop, daemon=True)
        self._thread.start()

    def _sweep_loop(self) -> None:
        """Every SONAR_SWEEP_POLL_S: read the head's angle and, once it is past an edge of the field
        of view, reverse the servo. sim/rl/world2d models exactly this."""
        while self._running:
            new = sweep_direction(self.angle_deg(), self._dir)
            if new != self._dir:
                self._dir = new
                self._servo.value = SONAR_SPIN_VALUE * new
                self.reversals += 1
            time.sleep(SONAR_SWEEP_POLL_S)

    def _on_echo_edge(self, gpio, level, tick):
        if level == 1:
            self._rise = tick
        elif level == 0:
            self._fall = tick

    def _ping_loop(self) -> None:
        """Repeats every SONAR_PING_PERIOD_S, or when the last echo signal ends. Each time
        it reads the head's angle, sends a 10-microsecond trigger pulse, times the echo
        signal using pigpio's microsecond timestamps, and stores the angle at the moment
        of the ping together with the distance. sim/rl/world2d._ping_cycle models exactly
        this."""
        while self._running:
            self._rise = self._fall = None
            angle = self.angle_deg()
            t_fire = time.perf_counter()
            self._pi.gpio_trigger(TRIG_PIN, 10, 1)
            t_end = time.perf_counter() + SONAR_NO_ECHO_PULSE_S + 0.002
            while self._fall is None and time.perf_counter() < t_end:
                time.sleep(0.0005)
            rise, fall = self._rise, self._fall
            with self._latest_lock:
                self._latest = (angle, _echo_distance_cm(rise, fall))
                self._latest_at = time.monotonic()
            time.sleep(max(0.0, t_fire + SONAR_PING_PERIOD_S - time.perf_counter()))

    def latest_reading(self) -> tuple[float, float, float]:
        """Return the newest completed ping as (bearing, distance_cm, monotonic_time)."""
        with self._latest_lock:
            return self._latest[0], self._latest[1], self._latest_at

    def angle_deg(self) -> float:
        with self._bus_lock:
            hi = self._bus.read_byte_data(AS5600_ADDR, 0x0C)
            lo = self._bus.read_byte_data(AS5600_ADDR, 0x0D)
        return sonar_bearing(((hi & 0x0F) << 8) | lo)

    def read(self) -> tuple[float, float, float]:
        """The simple reference program's reading: one whole pass of the field of view (the head
        turns round twice, so every direction in it has been crossed), as the smallest distance in
        front, on the left and on the right."""
        t0 = time.perf_counter()
        f = l = r = BIG_CM
        start = self.reversals
        while self.reversals - start < 2 and (time.perf_counter() - t0) < 3.0:
            a, d_cm, _sampled_at = self.latest_reading()
            if d_cm < BIG_CM and not _in_blind_arc(a, FOV_BLIND_CENTER_DEG, FOV_BLIND_HALF_DEG):
                if -FRONT_ARC <= a <= FRONT_ARC:
                    f = min(f, d_cm)
                elif SIDE_MIN <= a <= SIDE_MAX:
                    l = min(l, d_cm)
                elif -SIDE_MAX <= a <= -SIDE_MIN:
                    r = min(r, d_cm)
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        return f, l, r

    def read_stream(self, dt: float = 0.02) -> tuple[float, float]:
        """Returns the newest finished ping as (the head's direction when it was sent, the
        distance in cm), for the 50-times-a-second controller. It never waits: the ping
        thread does the waiting."""
        t0 = time.perf_counter()
        a, d_cm, _sampled_at = self.latest_reading()
        self.last_scan_latency_ms = (time.perf_counter() - t0) * 1000.0
        # Behind and to the right the head hears the robot itself, so those readings are thrown
        # away (the shared field of view above). The simulation (sim/rl/world2d.beam_reading) blanks
        # out the same angles.
        if _in_blind_arc(a, FOV_BLIND_CENTER_DEG, FOV_BLIND_HALF_DEG):
            return a, BIG_CM
        return a, d_cm

    def close(self) -> None:
        self._running = False
        try:
            self._servo.value = 0.0
            self._servo.detach()
            self._servo.close()          # release GPIO25, so the next sensor (after run_trial's pre-check) can claim it
        finally:
            self._thread.join(timeout=1.0)
            if self._sweep_thread is not None:
                self._sweep_thread.join(timeout=1.0)
            self._echo_cb.cancel()
            self._pi.stop()
            self._bus.close()


# --------------------------------------------------------------------------- #
@dataclass
class FakeSensor:
    """A pretend sensor for testing without hardware. It sees a wall straight ahead and
    open space to the sides."""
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
