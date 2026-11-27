# Motor smoke test

These tests briefly exercise each motor direction. Make sure the robot is safely supported and
the wheels are clear before running each command. Run the blocks on the Pi from `~/robot` with
the virtual environment active. Press `Ctrl+C` to stop a test early.

## Move forward

```bash
PYTHONPATH=src python - <<'PY'
import time
from robot.motors import Drive

drive = Drive()

try:
    drive._robot.value = (0.5, 0)
    time.sleep(2)
finally:
    drive.stop()
    drive.close()
PY
```

## Move backward

```bash
PYTHONPATH=src python - <<'PY'
import time
from robot.motors import Drive

drive = Drive()

try:
    drive._robot.value = (-0.5, 0)
    time.sleep(2)
finally:
    drive.stop()
    drive.close()
PY
```

## Turn left

```bash
PYTHONPATH=src python - <<'PY'
import time
from robot.motors import Drive

drive = Drive()

try:
    drive._robot.value = (0, 0.5)
    time.sleep(2)
finally:
    drive.stop()
    drive.close()
PY
```

## Turn right

```bash
PYTHONPATH=src python - <<'PY'
import time
from robot.motors import Drive

drive = Drive()

try:
    drive._robot.value = (0, -0.5)
    time.sleep(2)
finally:
    drive.stop()
    drive.close()
PY
```