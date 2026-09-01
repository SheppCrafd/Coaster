"""
avoidance.py  --  THE ONE ALGORITHM.  As small as it can be.

Both sensors hand it three numbers -- the nearest obstacle straight ahead, to
the left, and to the right, in cm -- and it returns one of "forward" / "left" /
"right". Three comparisons. No arrays, no floats beyond the compare, runs on an
ATtiny.

>>> FREEZE THIS FILE after the Week-4 pilot (git tag pilot-frozen). <<<
Any change here invalidates every run collected before it.

The three sectors (used by sensors.py and sectors() below):
    FRONT : |angle| <= 20 deg
    LEFT  :  30 <= angle <= 90 deg
    RIGHT : -90 <= angle <= -30 deg
"""

from __future__ import annotations

STOP_CM = 30.0     # turn if the nearest thing ahead is closer than this
FRONT_ARC = 20     # deg
SIDE_MIN, SIDE_MAX = 30, 90   # deg


def decide(front_cm: float, left_cm: float, right_cm: float) -> str:
    """front/left/right = nearest obstacle in that sector, cm. Bigger = more open."""
    if front_cm > STOP_CM:
        return "forward"
    return "left" if left_cm >= right_cm else "right"


def sectors(pairs) -> tuple[float, float, float]:
    """Reduce a list of (angle_deg, distance_cm) to (front, left, right) minima.
    Used by the simulation, which works with angle/distance pairs; the real
    robot's sensors.read() computes these three directly, no list."""
    BIG = 400.0
    f = l = r = BIG
    for a, d in pairs:
        if -FRONT_ARC <= a <= FRONT_ARC:
            f = min(f, d)
        elif SIDE_MIN <= a <= SIDE_MAX:
            l = min(l, d)
        elif -SIDE_MAX <= a <= -SIDE_MIN:
            r = min(r, d)
    return f, l, r


def run(sensor, drive, *, timeout_s: float = 30.0, on_step=None) -> dict:
    """Loop: read three clearances -> decide -> act. Until timeout or Ctrl-C.
    Collisions/clearance are scored from video, not here."""
    import time
    t0 = time.perf_counter()
    latencies = []
    turns = 0
    try:
        while time.perf_counter() - t0 < timeout_s:
            f, l, r = sensor.read()
            latencies.append(getattr(sensor, "last_scan_latency_ms", 0.0))
            action = decide(f, l, r)
            if on_step:
                on_step((f, l, r), action)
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
    from src.robot.sensors import FakeSensor
    from src.robot.motors import Drive
    print(run(FakeSensor(wall_cm=40), Drive(simulate=True), timeout_s=2.0,
              on_step=lambda flr, a: print(f"  {flr} -> {a}")))
