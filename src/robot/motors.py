"""
motors.py  --  the functions that drive the wheels. The same for both sensors.

Wiring (using the Pi's GPIO numbers; see docs/build-guide.md):
    L298N ENA=GPIO12  IN1=GPIO5   IN2=GPIO6     -> the left motor (OUT1/OUT2)
    L298N ENB=GPIO18  IN3=GPIO13  IN4=GPIO19    -> the right motor (OUT3/OUT4)

Set DRIVE_SPEED and the two trims by running  python -m src.robot.calibrate  so that
the robot covers 1.00 m in about 4.0 s (0.25 m/s) in a straight line. Then do not
change them again.
"""

from __future__ import annotations

import time

try:                           # the robot imports this as a package; the simulation imports it plainly
    from . import calibration as _cal
except ImportError:
    import calibration as _cal

LEFT = (5, 6, 12)     # (IN1 forward, IN2 backward, ENA speed pin)
RIGHT = (13, 19, 18)   # (IN3 forward, IN4 backward, ENB speed pin)

# Saved by `python -m src.robot.calibrate motors` in calibration.json; then they stay fixed.
DRIVE_SPEED = _cal.get("DRIVE_SPEED", 0.55)   # motor power from 0 to 1
LEFT_TRIM = _cal.get("LEFT_TRIM", 1.00)       # multiplies the left speed (below 1.0 if the robot pulls to the right)
RIGHT_TRIM = _cal.get("RIGHT_TRIM", 1.00)     # multiplies the right speed (below 1.0 if the robot pulls to the left)
PIVOT_SPEED = 0.60
PIVOT_MS = 350        # duration of one turn step in milliseconds; record any change with the evaluated revision

# Metres per second the robot really travels at FULL power. Measured 2026-12-02 from the wheel
# encoders on a real run (calibrated ENC_CPR): power 0.49-0.79 gave 0.25-0.41 m/s in a straight
# line, about 0.5 m/s per unit of power. It was 0.25, so the robot drove ~1.6x faster than asked.
V_REF = 0.50
# Below about 25-30% power the TT motors do not turn at all (gearbox friction; measured on the real
# robot 2026-12-02: power 0.23-0.29 gave 0.00-0.02 m/s while asked for 0.03-0.08, and it stalled 47 cm
# short of the goal). So any wheel that is told to move gets at least this much power. The
# simulation applies the same floor (sim/rl/world2d.py), with its dead zone set to the measured 20-30%.
MIN_MOVING_POWER = 0.30
MOVING_POWER_EPS = 0.02      # a power below this means "stop", and is not raised


def floor_power(p: float) -> float:
    """The power a wheel really gets: at least MIN_MOVING_POWER (same sign) if it is meant to move."""
    if abs(p) < MOVING_POWER_EPS:
        return 0.0
    return p if abs(p) >= MIN_MOVING_POWER else (MIN_MOVING_POWER if p > 0 else -MIN_MOVING_POWER)


WHEEL_BASE = 0.132    # metres between the centres of the two wheels (measured: 132 mm; hardware/params.py TRACK_WIDTH)


class Drive:
    def __init__(self, simulate: bool = False):
        self.simulate = simulate
        self._robot = None
        if not simulate:
            from gpiozero import Robot, Motor

            left_motor = Motor(
                forward=LEFT[0],
                backward=LEFT[1],
                enable=LEFT[2],
                pwm=True
            )

            right_motor = Motor(
                forward=RIGHT[0],
                backward=RIGHT[1],
                enable=RIGHT[2],
                pwm=True
            )

            self._robot = Robot(
                left=left_motor,
                right=right_motor
            )

    def forward(self, speed: float = DRIVE_SPEED) -> None:
        ls = max(0.0, min(1.0, speed * LEFT_TRIM))
        rs = max(0.0, min(1.0, speed * RIGHT_TRIM))
        if self.simulate:
            print(f"  forward L={ls:.2f} R={rs:.2f}"); return
        self._robot.value = (ls, rs)          # (left, right), each from -1 to 1

    def velocity(self, v_mps: float, w_radps: float) -> None:
        """Smooth driving, used by the 50-times-a-second controller. It mixes the
        forward speed and the turning speed into a left and a right wheel setting. A
        speed of V_REF metres per second means full power."""
        vn = v_mps / V_REF
        wn = w_radps * (WHEEL_BASE / 2.0) / V_REF
        l = floor_power(max(-1.0, min(1.0, (vn - wn) * LEFT_TRIM)))
        r = floor_power(max(-1.0, min(1.0, (vn + wn) * RIGHT_TRIM)))
        if self.simulate:
            print(f"  vel v={v_mps:.2f} w={w_radps:+.2f} -> L={l:+.2f} R={r:+.2f}"); return
        self._robot.value = (l, r)

    def set_wheel_power(self, left: float, right: float) -> None:
        """Set normalized left/right motor power directly, without applying trims.

        The feedback controller computes the original feed-forward trims itself,
        then adds a bounded correction to each side.
        """
        l = floor_power(max(-1.0, min(1.0, float(left))))
        r = floor_power(max(-1.0, min(1.0, float(right))))
        if self.simulate:
            print(f"  wheel power L={l:+.2f} R={r:+.2f}")
            return
        self._robot.value = (l, r)

    def pivot_left(self, ms: int = PIVOT_MS) -> None:
        self._turn(-1, ms)

    def pivot_right(self, ms: int = PIVOT_MS) -> None:
        self._turn(+1, ms)

    def _turn(self, direction: int, ms: int) -> None:
        if self.simulate:
            print(f"  pivot {'right' if direction > 0 else 'left'} {ms} ms"); return
        # Turn on the spot: one side goes forward and the other goes backward.
        self._robot.value = (PIVOT_SPEED, -PIVOT_SPEED) if direction > 0 \
            else (-PIVOT_SPEED, PIVOT_SPEED)
        time.sleep(ms / 1000.0)
        self._robot.stop()

    def stop(self) -> None:
        if self.simulate:
            print("  stop"); return
        self._robot.stop()

    def close(self) -> None:
        self.stop()
        if self._robot is not None:
            self._robot.close()
