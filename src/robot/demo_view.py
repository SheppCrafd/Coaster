"""The judges' demo: the live 3D view of one sensor, with no course and no driving.

    ./view --lidar          (or ./view --ultrasonic), from the repo folder on the Pi

Then open http://<the Pi's address>:8080 on any device on the same network.

The robot stands in the middle of an empty floor grid. Every reading is drawn as a beam,
and the recent readings stay on screen as a point cloud, so the room's shape builds up
around it. The drive motors are never touched: this file does not import the motor code.
(The ultrasonic's head servo still turns, because that is how that sensor sweeps.)
"""
from __future__ import annotations

import argparse
import math
import socket
import threading
import time
from collections import deque

from . import sensors
from .range_view import DEMO_ROOM_M, RangeView, SPIN_AXIS_X_M

STREAM_DT_S = 0.02                                  # 50 readings a second, like the robot's own loop
CLOUD_KEEP_S = {"lidar": 3.0, "ultrasonic": 8.0}    # how long a point stays in the cloud
CLOUD_MAX = 600                                     # the page draws at most 600 cloud points


def lan_address() -> str:
    """This Pi's address on the local network (no packets are sent)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "<this Pi's address>"


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="Live 3D view of one sensor, for demonstrating (no course, no motors).")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--lidar", action="store_const", const="lidar", dest="sensor")
    g.add_argument("--ultrasonic", action="store_const", const="ultrasonic", dest="sensor")
    p.add_argument("--port", type=int, default=8080)
    args = p.parse_args(argv)

    sensor = sensors.LidarSensor() if args.sensor == "lidar" else sensors.UltrasonicSensor()
    view = RangeView(args.sensor, demo=True)
    mid = DEMO_ROOM_M / 2
    view.pose(mid, mid, 0.0)                         # the robot stands still in the middle, facing +x
    view.status(f"{args.sensor} · live · standing still")
    view.serve(args.port)
    print(f"{args.sensor.upper()} VIEW: open http://{lan_address()}:{args.port}  (Ctrl+C to stop)")

    stop = threading.Event()
    cloud: deque = deque()
    keep = CLOUD_KEEP_S[args.sensor]
    last = time.monotonic() - STREAM_DT_S
    try:
        while not stop.is_set():
            now = time.monotonic()
            bearing, distance_cm = sensor.read_stream(min(max(now - last, 0.01), 0.05))
            last = now
            view.beam(bearing, distance_cm)
            if distance_cm < sensors.BIG_CM:
                # the reading's point on the floor plan, measured from the sensor's spin axis
                r = distance_cm / 100.0
                a = math.radians(bearing)
                cloud.append((mid + SPIN_AXIS_X_M + r * math.cos(a), mid + r * math.sin(a), now))
            while cloud and now - cloud[0][2] > keep:
                cloud.popleft()
            while len(cloud) > CLOUD_MAX:
                cloud.popleft()
            view.world_map([(x, y, 3) for x, y, _t in cloud])
            stop.wait(max(0.0, last + STREAM_DT_S - time.monotonic()))
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        view.close()
        close = getattr(sensor, "close", None)
        if close is not None:
            close()


if __name__ == "__main__":
    main()
