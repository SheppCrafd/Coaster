# Wheel encoder and gyro smoke test

This checks both Hall encoders and the MPU-6050 gyro through `Odometry`. Keep the motor-battery
switch **off** so the wheels cannot drive; keep the Pi powered from its USB-C bank. Raise the
drive wheels so they can be turned safely by hand. Encoder signals must be powered from 3.3 V,
never 5 V.

Run on the Pi from `~/robot`:

```bash
cd ~/robot
source .venv/bin/activate
python - <<'PY'
import math
import time
from src.robot.odometry import Odometry

odo = Odometry()

try:
    odo.calibrate()
    left_start, right_start = odo._lcnt, odo._rcnt
    print("Rotate each wheel by hand. Then slowly rotate the robot to check the gyro.")
    print("Press Ctrl+C to stop.")

    while True:
        left = odo._lcnt - left_start
        right = odo._rcnt - right_start
        gyro_dps = math.degrees(odo._gyro_z())
        print(f"LEFT {left:+7d} | RIGHT {right:+7d} | GYRO {gyro_dps:+7.2f} deg/s")
        time.sleep(0.2)
except KeyboardInterrupt:
    print("\nStopped.")
finally:
    odo.close()
PY
```

Turning a wheel should change its count; the other wheel should remain still. The gyro should
stay near zero while stationary and show a non-zero rate when the robot is turned. Count signs
depend on calibration; run `python -m src.robot.calibrate odometry` to set the direction signs
and counts per metre. If either count stays at zero, check the 3.3 V supply, A/B wiring, and
that `pigpiod` is active. If gyro readings fail, check the I2C bus and MPU-6050 address `0x68`.
