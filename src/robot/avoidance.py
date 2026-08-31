"""
avoidance.py  —  THE ONE ALGORITHM. Both sensors feed it the same (angle, dist)
list; this file must be byte-for-byte identical between the LiDAR and Ultrasonic
runs.

>>> FREEZE THIS FILE after the Week-4 pilot (git tag pilot-frozen). <<<
Any change here invalidates every run collected before it.

The design (see docs/experiment-design.md §7): "same brain, different eyes."
"""

from __future__ import annotations

# --- frozen constants (shared by both conditions) -------------------------- #
STOP_CM = 30.0        # start avoiding when the forward min drops below this
FRONT_ARC = 20        # +/- degrees counted as "in front"
SIDE_MIN, SIDE_MAX = 30, 90   # degrees averaged for "how open is that side"
CLEAR_CM = 45.0       # forward distance that counts as "path is clear again"


def _mean(vals: list[float]) -> float:
    vals = [v for v in vals if v != float("inf")]
    return sum(vals) / len(vals) if vals else float("inf")


def decide(scan: list[tuple[float, float]]) -> str:
    """Return one of: 'forward', 'left', 'right'."""
    front = min((d for a, d in scan if abs(a) <= FRONT_ARC), default=float("inf"))
    if front > STOP_CM:
        return "forward"
    left_free = _mean([d for a, d in scan if SIDE_MIN <= a <= SIDE_MAX])
    right_free = _mean([d for a, d in scan if -SIDE_MAX <= a <= -SIDE_MIN])
    return "left" if left_free >= right_free else "right"


def run(sensor, drive, *, timeout_s: float = 30.0, on_step=None) -> dict:
    """
    Drive until timeout or the caller stops us (KeyboardInterrupt).
    Returns telemetry used by run_trial.py (scan latency etc.); collisions and
    clearance are scored from video, NOT here.
    """
    import time
    t0 = time.perf_counter()
    latencies: list[float] = []
    turns = 0
    try:
        while time.perf_counter() - t0 < timeout_s:
            scan = sensor.scan()
            latencies.append(getattr(sensor, "last_scan_latency_ms", 0.0))
            action = decide(scan)
            if on_step:
                on_step(scan, action)
            if action == "forward":
                drive.forward()
            elif action == "left":
                drive.pivot_left(); turns += 1
            else:
                drive.pivot_right(); turns += 1
    except KeyboardInterrupt:
        pass
    finally:
        drive.stop()
    return {
        "elapsed_s": round(time.perf_counter() - t0, 2),
        "scan_latency_ms": round(sum(latencies) / len(latencies), 1) if latencies else 0.0,
        "turns": turns,
    }


if __name__ == "__main__":
    # laptop dry-run, no hardware
    from src.robot.sensors import FakeSensor
    from src.robot.motors import Drive
    print(run(FakeSensor(wall_cm=40), Drive(simulate=True), timeout_s=2.0,
              on_step=lambda s, a: print("decide ->", a)))
