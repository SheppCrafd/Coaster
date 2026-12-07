"""Closed-loop left/right wheel-speed feedback.

Uses the existing wheel encoders to compensate for differences between the
two motors. Faults latch a stop rather than allowing unbounded power increases.
"""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path

try:                       # a plain import (the simulation puts src/robot on its search path)
    import motors as motor_cfg
except ImportError:        # an import as a package, on the robot
    from . import motors as motor_cfg

_LOG = logging.getLogger("robot.motor_feedback")


def _clip(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


# How long a wheel may turn against its command before the run is stopped. 1.5 s, not 0.75 s: pulling
# out of a spin, the real left wheel took longer than 0.75 s to reverse (session 23 run 01,
# 2026-12-06: target +0.112 m/s, still -0.031 m/s) and the run was ended with nothing wrong.
REVERSE_FAULT_S = 1.5


class MotorFeedbackDrive:
    """Drive-compatible wrapper with independent wheel-speed feedback."""

    def __init__(
        self,
        drive,
        odometry,
        *,
        kp: float = 1.15,
        ki: float = 0.45,
        max_correction: float = 0.18,
        stall_timeout_s: float = 1.0,
        clock=time.perf_counter,
    ):
        self._clock = clock        # the simulation passes its own clock (sim/rl/world2d.py)
        self.real = drive
        self.odo = odometry
        self.simulate = bool(getattr(drive, "simulate", False))

        self.kp = float(kp)
        self.ki = float(ki)
        self.max_correction = float(max_correction)
        self.stall_timeout_s = float(stall_timeout_s)

        self.fault: str | None = None
        self.motion_warning: str | None = None

        self._integral = [0.0, 0.0]
        self._filtered = [0.0, 0.0]
        self._correction = [0.0, 0.0]
        self._target_previous = [0.0, 0.0]

        self._stall_since = [None, None]
        self._reverse_since = [None, None]

        now = self._clock()
        self._last_time = now
        self._last_report = now
        self._yaw_mismatch_since = None
        self._last_yaw_warning = 0.0

        # Persistent, bounded feed-forward adjustments. These supplement
        # the original hand calibration; they never overwrite it.
        self._state_path = (
            Path(__file__).resolve().parents[2]
            / "logs"
            / "motor_feedback.json"
        )
        self._learned_bias = self._load_learned_bias()
        self._learning_sum = [0.0, 0.0]
        self._learning_samples = 0

        _LOG.info(
            "persistent motor trim loaded | left=%+.3f right=%+.3f",
            *self._learned_bias,
        )

    def _load_learned_bias(self) -> list[float]:
        try:
            data = json.loads(self._state_path.read_text(encoding="utf-8"))
            if data.get("version") != 1:
                raise ValueError("unsupported motor-learning file version")

            values = data.get("learned_bias")
            if not isinstance(values, list) or len(values) != 2:
                raise ValueError("expected two learned wheel adjustments")

            return [
                _clip(float(values[0]), -0.08, 0.08),
                _clip(float(values[1]), -0.08, 0.08),
            ]
        except FileNotFoundError:
            return [0.0, 0.0]
        except Exception as exc:
            _LOG.warning("Could not load learned motor trim: %s", exc)
            return [0.0, 0.0]

    def _save_learned_bias(self) -> None:
        """Learn slowly from stable straight-line samples, then save atomically."""
        if self.fault is not None or self._learning_samples < 60:
            return

        old = list(self._learned_bias)
        new = []

        for i in range(2):
            mean_residual = self._learning_sum[i] / self._learning_samples

            # Only a small fraction of the remaining PI correction becomes
            # persistent feed-forward compensation on the next run.
            step = _clip(0.12 * mean_residual, -0.008, 0.008)
            new.append(_clip(old[i] + step, -0.08, 0.08))

        self._learning_sum = [0.0, 0.0]
        self._learning_samples = 0

        if max(abs(new[i] - old[i]) for i in range(2)) < 0.0005:
            return

        try:
            self._state_path.parent.mkdir(parents=True, exist_ok=True)
            payload = {
                "version": 1,
                "learned_bias": [round(x, 6) for x in new],
            }
            temp_path = self._state_path.with_suffix(".json.tmp")
            temp_path.write_text(
                json.dumps(payload, indent=2) + "\\n",
                encoding="utf-8",
            )
            temp_path.replace(self._state_path)
            self._learned_bias = new

            _LOG.info(
                "learned motor trim saved | left=%+.3f right=%+.3f",
                *new,
            )
        except Exception as exc:
            _LOG.error("Could not save learned motor trim: %s", exc)

    def _latch_fault(self, message: str) -> None:
        if self.fault is not None:
            return

        self.fault = message
        _LOG.error("MOTOR FEEDBACK FAULT: %s -- stopping both motors", message)
        self.real.stop()

    def _monitor_wheel(
        self,
        index: int,
        side: str,
        target: float,
        measured: float,
        base_power: float,
        now: float,
    ) -> str | None:
        # Only diagnose a stall when a meaningful wheel command is being sent.
        if abs(target) >= 0.035 and abs(base_power) >= 0.20:
            if abs(measured) < 0.006:
                if self._stall_since[index] is None:
                    self._stall_since[index] = now
                elif now - self._stall_since[index] >= self.stall_timeout_s:
                    return (
                        f"{side} wheel has no encoder movement: "
                        f"target={target:+.3f} m/s, power={base_power:+.2f}"
                    )
            else:
                self._stall_since[index] = None

            wrong_way = (
                (target > 0.035 and measured < -0.008)
                or (target < -0.035 and measured > 0.008)
            )
            if wrong_way:
                if self._reverse_since[index] is None:
                    self._reverse_since[index] = now
                elif now - self._reverse_since[index] >= REVERSE_FAULT_S:
                    return (
                        f"{side} wheel is moving opposite to its command: "
                        f"target={target:+.3f} m/s, measured={measured:+.3f} m/s"
                    )
            else:
                self._reverse_since[index] = None
        else:
            self._stall_since[index] = None
            self._reverse_since[index] = None

        return None

    def _check_yaw_consistency(self, now: float) -> None:
        """Warn when wheel-derived turning and gyro turning strongly disagree."""
        try:
            left, right, gyro_yaw_rate = self.odo.motion_feedback()
        except (AttributeError, TypeError, ValueError):
            return

        encoder_yaw_rate = (right - left) / motor_cfg.WHEEL_BASE
        mismatch = abs(encoder_yaw_rate - gyro_yaw_rate)

        active = max(abs(left), abs(right)) > 0.06
        if active and mismatch > 0.85:
            if self._yaw_mismatch_since is None:
                self._yaw_mismatch_since = now
            elif now - self._yaw_mismatch_since > 0.75:
                self.motion_warning = (
                    "wheel/gyro turning disagreement; possible slip or sensor issue"
                )
                if now - self._last_yaw_warning > 2.0:
                    _LOG.warning(
                        "MOTION MISMATCH: encoder yaw=%.2f rad/s, "
                        "gyro yaw=%.2f rad/s; possible slip or sensor fault",
                        encoder_yaw_rate,
                        gyro_yaw_rate,
                    )
                    self._last_yaw_warning = now
        else:
            self._yaw_mismatch_since = None
            self.motion_warning = None

    def velocity(self, v_mps: float, w_radps: float) -> None:
        """Command forward/turn speed, correcting each wheel independently."""
        if self.fault is not None:
            self.real.stop()
            return

        now = self._clock()
        dt = _clip(now - self._last_time, 0.005, 0.10)
        self._last_time = now

        try:
            measured_raw = self.odo.wheel_speeds()
            measured_raw = (float(measured_raw[0]), float(measured_raw[1]))
        except Exception as exc:
            self._latch_fault(f"could not read wheel encoder feedback: {exc}")
            return

        # Smooth encoder quantization without hiding sustained speed differences.
        alpha = dt / (0.075 + dt)
        for i in range(2):
            self._filtered[i] += alpha * (
                measured_raw[i] - self._filtered[i]
            )

        # Match the original Drive.velocity() feed-forward calculation exactly.
        vn = float(v_mps) / motor_cfg.V_REF
        wn = (
            float(w_radps)
            * (motor_cfg.WHEEL_BASE / 2.0)
            / motor_cfg.V_REF
        )

        base = [
            _clip(
                (vn - wn) * motor_cfg.LEFT_TRIM + self._learned_bias[0],
                -1.0, 1.0,
            ),
            _clip(
                (vn + wn) * motor_cfg.RIGHT_TRIM + self._learned_bias[1],
                -1.0, 1.0,
            ),
        ]

        # Convert the requested chassis movement into individual wheel speeds.
        targets = [
            float(v_mps) - float(w_radps) * motor_cfg.WHEEL_BASE / 2.0,
            float(v_mps) + float(w_radps) * motor_cfg.WHEEL_BASE / 2.0,
        ]

        powers = []

        for i, side in enumerate(("left", "right")):
            target = targets[i]
            measured = self._filtered[i]

            # Clear accumulated correction when a wheel changes direction.
            if target * self._target_previous[i] < 0:
                self._integral[i] = 0.0
                self._stall_since[i] = None
                self._reverse_since[i] = None

            self._target_previous[i] = target

            # Near zero speed, don't let encoder noise create motor creep.
            if abs(target) < 0.025:
                self._integral[i] *= max(0.0, 1.0 - dt / 0.25)
                correction = 0.0
            else:
                error = (target - measured) / motor_cfg.V_REF
                candidate_i = _clip(
                    self._integral[i] + error * dt, -0.40, 0.40
                )
                raw_correction = self.kp * error + self.ki * candidate_i
                correction = _clip(
                    raw_correction,
                    -self.max_correction,
                    self.max_correction,
                )

                proposed = base[i] + correction
                at_power_limit = (
                    (proposed > 1.0 and error > 0)
                    or (proposed < -1.0 and error < 0)
                )
                at_correction_limit = (
                    abs(raw_correction) > self.max_correction
                    and raw_correction * error > 0
                )

                # Anti-windup: don't accumulate an error when the output
                # is already saturated in the direction that would worsen it.
                if at_power_limit or at_correction_limit:
                    correction = _clip(
                        self.kp * error + self.ki * self._integral[i],
                        -self.max_correction,
                        self.max_correction,
                    )
                else:
                    self._integral[i] = candidate_i

            # Limit how quickly motor compensation can change.
            # At 50 Hz, 2.0 power-units/s permits at most 0.04
            # normalized power change per control step.
            max_correction_step = 2.0 * dt
            correction_delta = _clip(
                correction - self._correction[i],
                -max_correction_step,
                max_correction_step,
            )
            self._correction[i] += correction_delta
            correction = self._correction[i]

            fault = self._monitor_wheel(
                i, side, target, measured, base[i], now
            )
            if fault is not None:
                self._latch_fault(fault)
                return

            powers.append(_clip(base[i] + correction, -1.0, 1.0))

        self.real.set_wheel_power(powers[0], powers[1])

        # Learn ONLY during steady, straight, forward travel, with both
        # wheels tracking their targets and neither correction saturated.
        steady_forward = (
            not self.simulate
            and float(v_mps) >= 0.05
            and abs(float(w_radps)) <= 0.05
            and all(abs(t) >= 0.04 for t in targets)
            and all(
                abs(targets[i] - self._filtered[i]) <= 0.018
                for i in range(2)
            )
            and all(
                abs(self._correction[i]) < self.max_correction * 0.95
                for i in range(2)
            )
        )

        if steady_forward and self.fault is None:
            for i in range(2):
                self._learning_sum[i] += self._correction[i]
            self._learning_samples += 1

        self._check_yaw_consistency(now)

        if now - self._last_report >= 1.0:
            _LOG.info(
                "wheel feedback | target=(%.3f, %.3f) m/s "
                "measured=(%.3f, %.3f) m/s power=(%.2f, %.2f)",
                targets[0], targets[1],
                self._filtered[0], self._filtered[1],
                powers[0], powers[1],
            )
            self._last_report = now

    def stop(self) -> None:
        # Stop the hardware before doing any file I/O.
        self.real.stop()
        self._save_learned_bias()
        self._integral = [0.0, 0.0]
        self._correction = [0.0, 0.0]

    def close(self) -> None:
        self.stop()
        close = getattr(self.real, "close", None)
        if callable(close):
            close()
