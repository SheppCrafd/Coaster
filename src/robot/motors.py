"""
motors.py  --  drive helpers. Identical for both sensor conditions.

Wiring (BCM), see docs/build-guide.md:
    L298N ENA=GPIO12  IN1=GPIO5   IN2=GPIO6     -> left  motor pair (OUT1/OUT2)
    L298N ENB=GPIO18  IN3=GPIO13  IN4=GPIO19    -> right motor pair (OUT3/OUT4)

Calibrate DRIVE_SPEED + the trims with  python -m src.robot.calibrate  so the
robot covers 1.00 m in ~4.0 s (0.25 m/s) in a straight line, then FREEZE them.
"""

from __future__ import annotations

import time

LEFT = (5, 6, 12)     # (IN1 forward, IN2 backward, ENA pwm)
RIGHT = (13, 19, 18)   # (IN3 forward, IN4 backward, ENB pwm)

DRIVE_SPEED = 0.55    # PWM duty 0..1  -- SET BY CALIBRATION, then frozen
LEFT_TRIM = 1.00     # multiply left speed  (drop below 1.0 if it veers right)
RIGHT_TRIM = 1.00    # multiply right speed (drop below 1.0 if it veers left)
PIVOT_SPEED = 0.60
PIVOT_MS = 350        # one avoidance turn increment -- frozen after pilot

V_REF = 0.25          # m/s the robot actually goes at DRIVE_SPEED (from calibrate.py)
WHEEL_BASE = 0.15     # m, left<->right wheel centres  (MEASURE)


class Drive:
    def __init__(self, simulate: bool = False):
        self.simulate = simulate
        self._robot = None
        if not simulate:
            from gpiozero import Robot
            self._robot = Robot(left=LEFT, right=RIGHT, pwm=True)

    def forward(self, speed: float = DRIVE_SPEED) -> None:
        ls = max(0.0, min(1.0, speed * LEFT_TRIM))
        rs = max(0.0, min(1.0, speed * RIGHT_TRIM))
        if self.simulate:
            print(f"  forward L={ls:.2f} R={rs:.2f}"); return
        self._robot.value = (ls, rs)          # (left, right) in [-1, 1]

    def velocity(self, v_mps: float, w_radps: float) -> None:
        """Smooth continuous drive (used by the RL policy at 50 Hz).
        Differential mix, normalised so V_REF m/s -> full duty."""
        vn = v_mps / V_REF
        wn = w_radps * (WHEEL_BASE / 2.0) / V_REF
        l = max(-1.0, min(1.0, (vn - wn) * LEFT_TRIM))
        r = max(-1.0, min(1.0, (vn + wn) * RIGHT_TRIM))
        if self.simulate:
            print(f"  vel v={v_mps:.2f} w={w_radps:+.2f} -> L={l:+.2f} R={r:+.2f}"); return
        self._robot.value = (l, r)

    def pivot_left(self, ms: int = PIVOT_MS) -> None:
        self._turn(-1, ms)

    def pivot_right(self, ms: int = PIVOT_MS) -> None:
        self._turn(+1, ms)

    def _turn(self, direction: int, ms: int) -> None:
        if self.simulate:
            print(f"  pivot {'right' if direction > 0 else 'left'} {ms} ms"); return
        # spin in place: one side forward, the other back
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
