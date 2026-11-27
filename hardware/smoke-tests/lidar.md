# LiDAR smoke test

The shared radar app displays live LD19 returns in a browser. It supports wheel zoom and
click/touch-drag rotation. Run it on the Pi from `~/robot`, then open
<http://10.0.0.177:8080> on a device on the same network. This is the Pi's current address;
if it changes, check it with `hostname -I` after connecting over SSH. The radar uses the forward
offset in `src/robot/sensors.py` (`LIDAR_FORWARD_OFFSET_DEG`, set by `calibrate lidar`), the
same one the robot drives with, so there is nothing to change here after recalibrating.

Below the radar, **ROOM / WHERE IT THINKS IT IS** runs the robot's own start-up position finder
on the same readings and draws the arena, the 14 cones, the target circle and the robot where it
thinks it is (a triangle pointing the way it faces). What it sees right now is drawn on the map
from that spot: if the guess is right, the dots land on the walls and cones. Green means
confident; amber means unsure (below the start-up threshold). Keep the robot **still** in the
arena; it re-works its position after each answer, so if you move it, the map catches up on the
next answer. One answer takes several seconds of computing (about 8 s on the laptop, longer on
the Pi), so "s ago" counts up between answers.

```bash
cd ~/robot
source .venv/bin/activate
PYTHONPATH=src python hardware/smoke-tests/radar.py lidar
```

The initial range is 1200 cm. Scroll over the radar to zoom; drag to rotate. Use **Reset view**
to return to the default range and orientation. Press `Ctrl+C` to stop.

If the Pi packages have not been installed yet, run this once from `~/robot`:

```bash
source .venv/bin/activate
python -m pip install -r src/robot/requirements-pi.txt
```
