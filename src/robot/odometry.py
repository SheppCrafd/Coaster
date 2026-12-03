"""
odometry.py  --  works out how the robot has moved, from a turn sensor (gyro) and the wheel sensors.

Between position corrections, the controller steers by this estimate ("dead reckoning").
One way to estimate it is to take the speeds the controller COMMANDED and pass them
through a model of how slowly the motors respond. Over an 18 s trip that drifts by about
20 to 30 degrees of heading and about 0.7 m of position. This file uses the MEASURED
turn rate (from the gyro) and the MEASURED wheel speed (from the wheel sensors) instead.
That cuts the drift to about 1 to 3 degrees and about 0.1 m.

sim/rl/world2d.World.step adds up the same quantities. It includes the wheel sensors'
whole counts and the gyro's 16-bit, 44 Hz-filtered output:
    oyaw += gyro_yaw_rate * dt
    ox   += enc_speed * cos(oyaw) * dt ;  oy += enc_speed * sin(oyaw) * dt
    ow    = low_pass(w_cmd, MOTOR_TAU)          # for display only

THE HARDWARE (see hardware/params.py and hardware/README.md)
  Turn sensor (IMU)  An MPU-6050 board on the I2C bus (address 0x68). Only its Z gyro
            is used. Range +-250 degrees per second, filtered at about 44 Hz. It is
            screwed flat under the undertray's spine, below the clear plate, chip down
            (Z axis vertical), on the robot's centre line 3 mm ahead of the wheel axle.
            That position keeps the sideways push of the robot's acceleration from
            leaking into the turn rate. Upside down, it reads turns with the opposite
            sign; calibration sets GYRO_SIGN to match.
  Wheel sensors (encoders)  Two Hall-effect sensors with two signal channels each, one on
            each drive motor, powered from 3.3 V. ENC_CPR is the counts per wheel
            turn. The direction signs below are also set by
            `python -m src.robot.calibrate odometry`. Forward speed is the average of
            the two wheel speeds.

BENCH MODE  Odometry(simulate=True) uses no I2C and no GPIO pins. The turn rate and
speed come from the motor-delay model of the commands. This lets
run_trial.py --controller policy run with nothing wired up.

IN SHORT (two paragraphs)
-------------------------
Between the moments when the robot checks its position against the room, it keeps track of
where it is the way you would with your eyes shut: "I was here, I turned this much, I went
this far forward, so now I'm about here." ("Dead reckoning" is the old sailors' name for
this.) Two sensors measure the movement. The gyro on the MPU-6050 chip measures how fast the
robot is turning. Each drive wheel has an encoder, a magnet and sensor that tick about 1440 times
per wheel turn (calibration sets the exact number, ENC_CPR), so counting ticks gives how
far each wheel rolled. The forward speed is the average of the two wheels. On every control step, policy_runner adds "turn rate x time" to
the heading, then moves the position forward along that heading by "speed x time".

Every small error in those measurements adds up, so the estimate slowly drifts from the
truth. That is why localize.TrackingLocalizer keeps correcting it. Measuring the movement
keeps the drift small: about 1 to 3 degrees and 10 cm over a trip, against 20 to 30 degrees
and 70 cm when guessing from the motor commands alone. The biggest error source is the
gyro's offset: it reads a tiny turn even when standing still. So calibrate() measures that
offset at power-on, while the robot is perfectly still, and subtracts it from every reading.

THE WIRING WORDS
  * I2C: a two-wire connection the Pi uses to talk to small chips like the MPU-6050.
  * GPIO pins: the Pi's general-purpose pins; here they read the encoders' on/off signals.
  * Two channels (A and B) per encoder: A says "a tick happened"; B, which is a quarter
    tick behind, says which way the wheel was turning.
"""

from __future__ import annotations

import time
import threading

try:                           # the robot imports this as a package; the simulation imports it plainly
    from . import calibration as _cal
except ImportError:
    import calibration as _cal

# --- turn sensor (IMU) -------------------------------------------------- #
MPU_ADDR = 0x68
MPU_PWR_MGMT_1 = 0x6B
MPU_GYRO_CONFIG = 0x1B
MPU_CONFIG = 0x1A
MPU_GYRO_ZOUT_H = 0x47
_GYRO_LSB_250DPS = 131.0          # counts per degree per second, in the +-250 range
_DEG2RAD = 3.141592653589793 / 180.0
GYRO_BIAS_CAL_S = 1.0            # at power-on, average the gyro for this long while the robot is perfectly still

# --- wheel sensors (encoders) ------------------------------------------ #
# Pi GPIO pin numbers. They do not overlap the pins in motors.py (5, 6, 12, 13, 19, 18) or sensors.py (23, 24, 25).
ENC_LEFT_A, ENC_LEFT_B = 16, 20
ENC_RIGHT_A, ENC_RIGHT_B = 21, 26
ENC_CPR = _cal.get("ENC_CPR", 1440.0)   # counts per WHEEL turn, as counted below (calibration.json)
# The two drive motors are mirror images, so one wheel sensor counts "backwards" when the
# robot drives forward. These signs fix that: forward travel counts up on both sides, and
# a turn to the left (seen from above) gives a positive turn rate.
ENC_LEFT_SIGN = _cal.get("ENC_LEFT_SIGN", 1)     # saved by: python -m src.robot.calibrate odometry
ENC_RIGHT_SIGN = _cal.get("ENC_RIGHT_SIGN", -1)
GYRO_SIGN = _cal.get("GYRO_SIGN", 1)
WHEEL_RADIUS_M = 0.035          # radius of the TT wheel: 70 mm across / 2 (measured; hardware/params.py WHEEL_DIAMETER)
_WHEEL_M_PER_COUNT = (2.0 * 3.141592653589793 * WHEEL_RADIUS_M) / ENC_CPR

# The "w_est" value is a smoothed copy of the turn command, the same as world2d.ow. It
# MUST match world2d.MOTOR_TAU_ODO and policy_runner.MOTOR_TAU.
MOTOR_TAU = 0.12

# Transition table indexed by (previous_state << 2) | current_state.
# State bits are A=bit 1 and B=bit 0. Invalid two-bit transitions are ignored.
_QUAD_DELTA = (
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0,
)


class Odometry:
    """update(dt, v_cmd, w_cmd) returns (turn_rate_rad_per_s, forward_speed_m_per_s, w_est_for_display).
    policy_runner adds the turn rate and the forward speed up into (x, y, yaw). w_est only
    fills one slot of the program's input."""

    def __init__(self, simulate: bool = False) -> None:
        self.simulate = simulate
        self._w_est = 0.0
        self._v_lag = 0.0            # used only in bench mode
        self._bias_z = 0.0
        self._bus = None
        self._pi = None
        self._lcnt = self._rcnt = 0
        self._lprev = self._rprev = 0
        self._left_speed_mps = 0.0
        self._right_speed_mps = 0.0
        self._yaw_rate_radps = 0.0
        self._enc_lock = threading.Lock()
        self._enc_state_left = 0
        self._enc_state_right = 0
        self._enc_callbacks = []
        if not simulate:
            import smbus2
            self._bus = smbus2.SMBus(1)
            self._bus.write_byte_data(MPU_ADDR, MPU_PWR_MGMT_1, 0x00)   # wake the sensor up
            self._bus.write_byte_data(MPU_ADDR, MPU_CONFIG, 0x03)       # filter at about 44 Hz
            self._bus.write_byte_data(MPU_ADDR, MPU_GYRO_CONFIG, 0x00)  # range +-250 degrees per second
            time.sleep(0.05)
            import pigpio
            self._pi = pigpio.pi()
            for p in (ENC_LEFT_A, ENC_LEFT_B, ENC_RIGHT_A, ENC_RIGHT_B):
                self._pi.set_mode(p, pigpio.INPUT)
                self._pi.set_pull_up_down(p, pigpio.PUD_UP)
            # Read initial A/B states before subscribing to all four edges.
            self._enc_state_left = (
                (self._pi.read(ENC_LEFT_A) << 1) | self._pi.read(ENC_LEFT_B)
            )
            self._enc_state_right = (
                (self._pi.read(ENC_RIGHT_A) << 1) | self._pi.read(ENC_RIGHT_B)
            )

            # Retain callback handles and track both phases. Counting still
            # happens only on A edges, preserving the existing ENC_CPR scale.
            self._enc_callbacks = [
                self._pi.callback(ENC_LEFT_A, pigpio.EITHER_EDGE, self._cb_left_quad),
                self._pi.callback(ENC_LEFT_B, pigpio.EITHER_EDGE, self._cb_left_quad),
                self._pi.callback(ENC_RIGHT_A, pigpio.EITHER_EDGE, self._cb_right_quad),
                self._pi.callback(ENC_RIGHT_B, pigpio.EITHER_EDGE, self._cb_right_quad),
            ]

    def close(self) -> None:
        try:
            if self._pi is not None:
                for callback in self._enc_callbacks:
                    callback.cancel()
                self._enc_callbacks.clear()
                self._pi.stop()
                self._pi = None
        finally:
            if self._bus is not None:
                self._bus.close()
                self._bus = None

    # -- wheel sensor callbacks: count every edge of channel A; channel B gives the direction -- #
    def _quadrature_edge(self, side, gpio, level):
        if level not in (0, 1):
            return

        if side == "left":
            a_pin, b_pin = ENC_LEFT_A, ENC_LEFT_B
            state_name, count_name, sign = (
                "_enc_state_left", "_lcnt", ENC_LEFT_SIGN
            )
        else:
            a_pin, b_pin = ENC_RIGHT_A, ENC_RIGHT_B
            state_name, count_name, sign = (
                "_enc_state_right", "_rcnt", ENC_RIGHT_SIGN
            )

        with self._enc_lock:
            previous = getattr(self, state_name)

            if gpio == a_pin:
                current = (int(level) << 1) | (previous & 1)
            elif gpio == b_pin:
                current = (previous & 2) | int(level)
            else:
                return

            if current == previous:
                return

            delta = _QUAD_DELTA[(previous << 2) | current]

            # Preserve the old scale: count both A edges, not B edges.
            previous_a = (previous >> 1) & 1
            current_a = (current >> 1) & 1
            if previous_a != current_a and delta:
                setattr(
                    self,
                    count_name,
                    getattr(self, count_name) + sign * delta,
                )

            setattr(self, state_name, current)

    def _cb_left_quad(self, gpio, level, tick):
        self._quadrature_edge("left", gpio, level)

    def _cb_right_quad(self, gpio, level, tick):
        self._quadrature_edge("right", gpio, level)

    # -- the turn rate from the gyro's Z axis (rad/s), with the constant offset removed -- #
    def _gyro_z(self) -> float:
        # The chip sends the reading as two bytes. Join them into one 16-bit number; numbers
        # from 0x8000 up stand for negatives (turning the other way).
        hi = self._bus.read_byte_data(MPU_ADDR, MPU_GYRO_ZOUT_H)
        lo = self._bus.read_byte_data(MPU_ADDR, MPU_GYRO_ZOUT_H + 1)
        raw = (hi << 8) | lo
        if raw >= 0x8000:
            raw -= 0x10000
        # 131 units = 1 degree per second. Convert to radians per second, fix the sign for
        # how the chip is mounted, and take off the offset measured by calibrate().
        return GYRO_SIGN * (raw / _GYRO_LSB_250DPS) * _DEG2RAD - self._bias_z

    def calibrate(self, seconds: float = GYRO_BIAS_CAL_S) -> None:
        """Call this while the robot is perfectly still (during the start-up turn on the
        spot). It averages the gyro's Z reading to find its constant offset. Without this,
        the offset would add up into a steadily growing heading error."""
        if self.simulate:
            return
        self._bias_z = 0.0
        n, acc, t0 = 0, 0.0, time.perf_counter()
        while time.perf_counter() - t0 < seconds:
            acc += self._gyro_z()
            n += 1
            time.sleep(0.002)
        self._bias_z = acc / max(n, 1)

    # -- one step of the control loop ------------------------------------- #
    def update(self, dt: float, v_cmd: float, w_cmd: float):
        # "w_est" is a smoothed copy of the turn command. It matches world2d.ow (a display value).
        self._w_est += (dt / MOTOR_TAU) * (w_cmd - self._w_est)
        if self.simulate:
            self._v_lag += (dt / MOTOR_TAU) * (v_cmd - self._v_lag)
            return self._w_est, self._v_lag, self._w_est
        yaw_rate = self._gyro_z()
        self._yaw_rate_radps = yaw_rate

        # Keep individual wheel speeds as well as the original average.
        with self._enc_lock:
            current_l, current_r = self._lcnt, self._rcnt
        dl, self._lprev = current_l - self._lprev, current_l
        dr, self._rprev = current_r - self._rprev, current_r
        dt_safe = max(dt, 1e-4)
        self._left_speed_mps = dl * _WHEEL_M_PER_COUNT / dt_safe
        self._right_speed_mps = dr * _WHEEL_M_PER_COUNT / dt_safe
        fwd_speed = 0.5 * (self._left_speed_mps + self._right_speed_mps)
        return yaw_rate, fwd_speed, self._w_est

    def wheel_speeds(self) -> tuple[float, float]:
        """Return the latest measured (left, right) wheel speeds in m/s."""
        return self._left_speed_mps, self._right_speed_mps

    def motion_feedback(self) -> tuple[float, float, float]:
        """Return (left speed, right speed, measured gyro yaw rate)."""
        return (
            self._left_speed_mps,
            self._right_speed_mps,
            self._yaw_rate_radps,
        )
