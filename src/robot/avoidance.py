"""
avoidance.py  --  the simple reference program: as small as it can be.

Both sensors give it three numbers, in cm: the nearest thing straight ahead, to the
left, and to the right. It answers with one of "forward", "left" or "right". It does
three comparisons, uses no lists, and could run on a tiny chip.

>>> FREEZE THIS FILE after the pilot runs (tag it with: git tag pilot-frozen). <<<
Any change here makes every run collected before it unusable.

The three zones (used by sensors.py and by sectors() below):
    FRONT : |angle| <= 20 degrees
    LEFT  :  30 <= angle <= 90 degrees
    RIGHT : -90 <= angle <= -30 degrees
"""

from __future__ import annotations

STOP_CM = 30.0     # turn if the nearest thing ahead is closer than this
FRONT_ARC = 20     # degrees
SIDE_MIN, SIDE_MAX = 30, 90   # degrees


def decide(front_cm: float, left_cm: float, right_cm: float) -> str:
    """front, left and right are the distances (cm) to the nearest thing in each zone.
    A bigger number means more open space."""
    if front_cm > STOP_CM:
        return "forward"
    return "left" if left_cm >= right_cm else "right"


def sectors(pairs) -> tuple[float, float, float]:
    """Turn a list of (angle_deg, distance_cm) pairs into the nearest distance in each
    zone: (front, left, right). The simulation uses this because it works with angle and
    distance pairs. The real robot's sensors.read() works out the three numbers directly,
    with no list."""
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
    """Repeat until the time runs out or you press Ctrl-C: read the three distances,
    decide, then act. Collisions and clearances are scored from the video, not here."""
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
