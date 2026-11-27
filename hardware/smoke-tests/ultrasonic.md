# Ultrasonic smoke test

The shared radar app displays live HC-SR04 readings using the same zoomable, rotatable view as the
LiDAR test. It also checks that the FS90R is turning the head and the AS5600 is reporting its
bearing. Calibrate the head's direction, spin speed, and forward offset first (see
`python -m src.robot.calibrate`).

1. Put the robot on a stable surface with the drive wheels clear of the floor.
2. Keep fingers, loose wires, and objects clear of the spinning head.
3. Place a flat target about 50 cm straight ahead; keep other directions clear.
4. On the Pi, run from `~/robot`:

   ```bash
   cd ~/robot
   source .venv/bin/activate
   PYTHONPATH=src python hardware/smoke-tests/radar.py ultrasonic
   ```

Open the printed address on a device on the same network. Scroll over the radar to zoom; drag to
rotate. The initial range is 400 cm, the HC-SR04's usable range. The target should appear near the
front; move it left and right to verify the angle readings follow. Press `Ctrl+C` to stop.

The room map under the radar works as in [lidar.md](lidar.md): the same position finder, fed by
the ultrasonic stream. Expect a rougher, slower answer than the LiDAR (about 20 readings a turn
of the head, so it may add up to 4 windows before it is sure).

For a terminal-only check instead, run
`python -m src.robot.sensors --selftest ultrasonic` from the active `~/robot` environment.
