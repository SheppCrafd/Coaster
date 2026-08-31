"""
motors.py  —  drive helpers. Identical for both sensor conditions.

Calibrate DRIVE_SPEED in Week 2 so the robot covers 1.00 m in ~4.0 s (0.25 m/s),
then never touch it again. Record the value and the measured time in LOG.md.
"""

from __future__ import annotations

import time

# BCM pin numbers — see docs/build-guide.md wiring table
LEFT = (5, 6, 12)    # IN1, IN2, ENA
RIGHT = (13, 19, 18)  # IN3, IN4, ENB

DRIVE_SPEED = 0.55   # PWM duty 0..1  -- SET BY CALIBRATION, then frozen
PIVOT_SPEED = 0.6
PIVOT_MS = 350       # one avoidance turn increment -- frozen after pilot


class Drive:
    def __init__(self, simulate: bool = False):
        self.simulate = simulate
        if simulate:
            self._robot = None
            return
        from gpiozero import Robot
        self._robot = Robot(left=LEFT, right=RIGHT)

    def forward(self, speed: float = DRIVE_SPEED) -> None:
        if self.simulate:
            print(f"  forward({speed})"); return
        self._robot.forward(speed)

    def pivot_left(self, ms: int = PIVOT_MS) -> None:
        self._turn(-1, ms)

    def pivot_right(self, ms: int = PIVOT_MS) -> None:
        self._turn(+1, ms)

    def _turn(self, direction: int, ms: int) -> None:
        if self.simulate:
            print(f"  pivot {'right' if direction > 0 else 'left'} {ms}ms"); return
        (self._robot.right if direction > 0 else self._robot.left)(PIVOT_SPEED)
        time.sleep(ms / 1000.0)
        self._robot.stop()

    def stop(self) -> None:
        if self.simulate:
            print("  stop"); return
        self._robot.stop()

    def close(self) -> None:
        self.stop()
        if not self.simulate:
            self._robot.close()
