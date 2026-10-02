"""
odometry.py  --  onboard pose estimate from an IMU gyro + wheel encoders.

The controller navigates by its dead-reckoned pose between scan-match
corrections. Integrating the *commanded* (v, omega) through a motor-lag model
drifts ~20-30 deg of heading and ~0.7 m of position over an 18 s traverse;
integrating the MEASURED yaw rate (gyro) and MEASURED wheel speed (encoders)
cuts that to ~1-3 deg / ~0.1 m.

sim/rl/world2d.World.step integrates the same quantities, including the
encoders' whole counts and the gyro's 16-bit, 44 Hz-filtered output:
    oyaw += gyro_yaw_rate * dt
    ox   += enc_speed * cos(oyaw) * dt ;  oy += enc_speed * sin(oyaw) * dt
    ow    = low_pass(w_cmd, MOTOR_TAU)          # telemetry only

HARDWARE  (see hardware/params.py, hardware/README.md)
  IMU       MPU-6050 breakout on I2C1 (addr 0x68).  Gyro Z only.  Full-scale
            +-250 dps, DLPF ~44 Hz.  Screwed flat to the deck under the Pi, chip
            up (Z axis vertical), on the robot's centreline 7 mm ahead of the
            wheel axle, so lever-arm acceleration doesn't alias into yaw rate.
  ENCODERS  Two dual-channel Hall quadrature encoders, one per drive gearmotor,
            powered from 3.3 V.  Counts per wheel revolution: ENC_CPR, and the
            direction signs below -- all set by
            `python -m src.robot.calibrate odometry`.  Forward speed = mean of
            the two wheel speeds.

BENCH MODE  Odometry(simulate=True) -- no I2C, no GPIO; yaw rate and speed fall
back to the motor-lag command model so run_trial.py --controller policy still
runs with nothing wired up.
"""

from __future__ import annotations

import time

# --- IMU ---------------------------------------------------------------- #
MPU_ADDR = 0x68
MPU_PWR_MGMT_1 = 0x6B
MPU_GYRO_CONFIG = 0x1B
MPU_CONFIG = 0x1A
MPU_GYRO_ZOUT_H = 0x47
_GYRO_LSB_250DPS = 131.0          # LSB per deg/s at FS_SEL=0
_DEG2RAD = 3.141592653589793 / 180.0
GYRO_BIAS_CAL_S = 1.0            # power-on: average this long, robot dead still

# --- wheel encoders --------------------------------------------------- #
# BCM pins -- keep clear of motors.py (5,6,12,13,19,18) and sensors.py (23,24,25).
ENC_LEFT_A, ENC_LEFT_B = 16, 20
ENC_RIGHT_A, ENC_RIGHT_B = 21, 26
ENC_CPR = 1440.0                 # counts per WHEEL revolution as decoded below -- SET BY CALIBRATION
# The two drive motors are mirror images, so driving forward turns one encoder
# "backwards". These signs make forward travel count up on both sides, and make a
# counter-clockwise turn (seen from above) read as a positive yaw rate.
ENC_LEFT_SIGN = +1               # SET BY CALIBRATION: python -m src.robot.calibrate odometry
ENC_RIGHT_SIGN = +1              # SET BY CALIBRATION
GYRO_SIGN = +1                   # SET BY CALIBRATION
WHEEL_RADIUS_M = 0.033          # TT wheel -- MEASURE (66 mm dia / 2)
_WHEEL_M_PER_COUNT = (2.0 * 3.141592653589793 * WHEEL_RADIUS_M) / ENC_CPR

# obs "w_est" slot is the command low-pass, same as world2d.ow -- MUST match
# world2d.MOTOR_TAU_ODO / policy_runner.MOTOR_TAU.
MOTOR_TAU = 0.12


class Odometry:
    """update(dt, v_cmd, w_cmd) -> (yaw_rate_radps, fwd_speed_mps, w_est_telemetry).
    policy_runner integrates yaw_rate + fwd_speed into (x, y, yaw); w_est only
    fills an obs slot."""

    def __init__(self, simulate: bool = False) -> None:
        self.simulate = simulate
        self._w_est = 0.0
        self._v_lag = 0.0            # sim fallback only
        self._bias_z = 0.0
        self._bus = None
        self._pi = None
        self._lcnt = self._rcnt = 0
        self._lprev = self._rprev = 0
        if not simulate:
            import smbus2
            self._bus = smbus2.SMBus(1)
            self._bus.write_byte_data(MPU_ADDR, MPU_PWR_MGMT_1, 0x00)   # wake
            self._bus.write_byte_data(MPU_ADDR, MPU_CONFIG, 0x03)       # DLPF ~44 Hz
            self._bus.write_byte_data(MPU_ADDR, MPU_GYRO_CONFIG, 0x00)  # +-250 dps
            time.sleep(0.05)
            import pigpio
            self._pi = pigpio.pi()
            for p in (ENC_LEFT_A, ENC_LEFT_B, ENC_RIGHT_A, ENC_RIGHT_B):
                self._pi.set_mode(p, pigpio.INPUT)
                self._pi.set_pull_up_down(p, pigpio.PUD_UP)
            self._pi.callback(ENC_LEFT_A, pigpio.EITHER_EDGE, self._cb_l)
            self._pi.callback(ENC_RIGHT_A, pigpio.EITHER_EDGE, self._cb_r)

    # -- quadrature edge callbacks (x2 decode on channel A, direction from B) -- #
    def _cb_l(self, gpio, level, tick):
        self._lcnt += ENC_LEFT_SIGN if self._pi.read(ENC_LEFT_B) == level else -ENC_LEFT_SIGN

    def _cb_r(self, gpio, level, tick):
        self._rcnt += ENC_RIGHT_SIGN if self._pi.read(ENC_RIGHT_B) == level else -ENC_RIGHT_SIGN

    # -- raw gyro Z (rad/s, bias-removed) --------------------------------- #
    def _gyro_z(self) -> float:
        hi = self._bus.read_byte_data(MPU_ADDR, MPU_GYRO_ZOUT_H)
        lo = self._bus.read_byte_data(MPU_ADDR, MPU_GYRO_ZOUT_H + 1)
        raw = (hi << 8) | lo
        if raw >= 0x8000:
            raw -= 0x10000
        return GYRO_SIGN * (raw / _GYRO_LSB_250DPS) * _DEG2RAD - self._bias_z

    def calibrate(self, seconds: float = GYRO_BIAS_CAL_S) -> None:
        """Call while the robot is dead still (the startup spin phase). Averages
        the gyro Z to remove the constant bias -- the term that would otherwise
        integrate straight into heading drift."""
        if self.simulate:
            return
        self._bias_z = 0.0
        n, acc, t0 = 0, 0.0, time.perf_counter()
        while time.perf_counter() - t0 < seconds:
            acc += self._gyro_z()
            n += 1
            time.sleep(0.002)
        self._bias_z = acc / max(n, 1)

    # -- one control step ------------------------------------------------ #
    def update(self, dt: float, v_cmd: float, w_cmd: float):
        # obs "w_est" -- command low-pass, matches world2d.ow (telemetry slot)
        self._w_est += (dt / MOTOR_TAU) * (w_cmd - self._w_est)
        if self.simulate:
            self._v_lag += (dt / MOTOR_TAU) * (v_cmd - self._v_lag)
            return self._w_est, self._v_lag, self._w_est
        yaw_rate = self._gyro_z()
        dl, self._lprev = self._lcnt - self._lprev, self._lcnt
        dr, self._rprev = self._rcnt - self._rprev, self._rcnt
        fwd_speed = 0.5 * (dl + dr) * _WHEEL_M_PER_COUNT / max(dt, 1e-4)
        return yaw_rate, fwd_speed, self._w_est
