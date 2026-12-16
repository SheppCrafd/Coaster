"""The judges' demo: the live 3D view of one sensor, with no course.

    ./view --lidar          (or ./view --ultrasonic), from the repo folder on the Pi
    ./view --lidar --drive  remote control: hold W/A/S/D (or the arrow keys) in the browser

Then open http://<the Pi's address>:8080 on any device on the same network.

The robot stands in the middle of an empty floor grid. Every reading is drawn as a beam, and the
recent readings stay on screen as a point cloud, so the room's shape builds up around it.

Without --drive the drive motors are never touched: the motor code is not even imported. (The
ultrasonic's head servo still turns, because that is how that sensor sweeps.)

With --drive, the robot's position is worked out the same way as on a real run: the heading from
the gyro (the IMU), the distance from the wheel encoders. The point cloud is placed in the room using
that position, so the walls stay still while the robot drives through them. If the browser stops
sending keys for 0.3 s (keys let go, the tab closed, the Wi-Fi dropped), the motors stop.
"""
from __future__ import annotations

import argparse
import math
import secrets
import socket
import threading
import time
from collections import deque

from . import sensors
from .range_view import DEMO_ROOM_M, RangeView, SPIN_AXIS_X_M

STREAM_DT_S = 0.02                                  # 50 readings a second, like the robot's own loop
CLOUD_KEEP_S = {"lidar": 3.0, "ultrasonic": 8.0}    # how long a point stays in the cloud
CLOUD_KEEP_DRIVE_S = {"lidar": 6.0, "ultrasonic": 15.0}   # longer while driving, so a map builds up
CLOUD_MAX = 600                                     # the page draws at most 600 cloud points
DRIVE_V_MPS = 0.25                                  # W / S: the robot's normal driving speed
DRIVE_W_RADPS = 1.6                                 # A / D: turning on the spot, about 90 degrees a second
KEYS_TIMEOUT_S = 0.3                                # no keys from the page for this long: stop


def lan_address() -> str:
    """This Pi's address on the local network (no packets are sent)."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "<this Pi's address>"


def keys_to_cmd(keys: str) -> tuple[float, float]:
    """Held keys -> (forward m/s, turn rad/s, positive = left). W/S drive, A/D turn; both at once arc."""
    v = DRIVE_V_MPS * (("w" in keys) - ("s" in keys))
    w = DRIVE_W_RADPS * (("a" in keys) - ("d" in keys))
    if v and w:
        w *= 0.6                                    # a gentler turn while also driving
    if v < 0:
        w = -w                                      # reversing: A still swings the nose left, like a car
    return v, w


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="Live 3D view of one sensor, for demonstrating (no course).")
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--lidar", action="store_const", const="lidar", dest="sensor")
    g.add_argument("--ultrasonic", action="store_const", const="ultrasonic", dest="sensor")
    p.add_argument("--drive", action="store_true", help="remote control with W/A/S/D in the browser")
    p.add_argument("--port", type=int, default=8080)
    args = p.parse_args(argv)

    sensor = sensors.LidarSensor() if args.sensor == "lidar" else sensors.UltrasonicSensor()
    drive = odo = None
    if args.drive:
        from .motors import Drive               # only imported when asked to drive
        from .odometry import Odometry
        drive, odo = Drive(), Odometry()
        drive.stop()
        print("Measuring the gyro's offset: keep the robot still for a moment...")
        odo.calibrate()

    view = RangeView(args.sensor, demo=True)
    view.drivable = args.drive
    view.drive_token = secrets.token_urlsafe(12) if args.drive else ""
    mid = DEMO_ROOM_M / 2
    x, y, yaw = mid, mid, 0.0                        # starts in the middle, facing +x
    view.pose(x, y, yaw)
    view.status(f"{args.sensor} · live · " + ("drive with W A S D" if args.drive else "standing still"))
    view.serve(args.port)
    link = f"http://{lan_address()}:{args.port}/3d" + (f"?t={view.drive_token}" if args.drive else "")
    print(f"{args.sensor.upper()} VIEW: open {link}  (Ctrl+C to stop)")
    if args.drive:
        print("Click the page, then hold W/A/S/D (or the arrow keys) to drive. Kill switch in hand.")

    stop = threading.Event()
    cloud: deque = deque()
    keep = (CLOUD_KEEP_DRIVE_S if args.drive else CLOUD_KEEP_S)[args.sensor]
    last = time.monotonic() - STREAM_DT_S
    try:
        while not stop.is_set():
            now = time.monotonic()
            dt = min(max(now - last, 0.01), 0.05)
            last = now

            if args.drive:
                keys = view.keys if now - view.keys_at < KEYS_TIMEOUT_S else ""
                v_cmd, w_cmd = keys_to_cmd(keys)
                if v_cmd or w_cmd:
                    drive.velocity(v_cmd, w_cmd)
                else:
                    drive.stop()
                gyro_w, enc_v, _ = odo.update(dt, v_cmd, w_cmd)
                yaw = (yaw + gyro_w * dt + math.pi) % (2 * math.pi) - math.pi   # heading from the IMU
                x += enc_v * math.cos(yaw) * dt                                  # distance from the wheels
                y += enc_v * math.sin(yaw) * dt
                view.pose(x, y, yaw)
                view.drive(v_cmd, w_cmd)

            bearing, distance_cm = sensor.read_stream(dt)
            view.beam(bearing, distance_cm)
            if distance_cm < sensors.BIG_CM:
                # the reading's point on the floor plan: from the sensor's spin axis, turned by the heading
                r = distance_cm / 100.0
                a = yaw + math.radians(bearing)
                sx, sy = x + SPIN_AXIS_X_M * math.cos(yaw), y + SPIN_AXIS_X_M * math.sin(yaw)
                cloud.append((sx + r * math.cos(a), sy + r * math.sin(a), now))
            while cloud and now - cloud[0][2] > keep:
                cloud.popleft()
            while len(cloud) > CLOUD_MAX:
                cloud.popleft()
            view.world_map([(px, py, 3) for px, py, _t in cloud])
            stop.wait(max(0.0, last + STREAM_DT_S - time.monotonic()))
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        if drive is not None:
            drive.stop()
        view.close()
        for part in (sensor, odo, drive):
            close = getattr(part, "close", None)
            if close is not None:
                close()


if __name__ == "__main__":
    main()
