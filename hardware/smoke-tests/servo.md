# Servo smoke test

This checks the FS90R continuous-rotation servo by itself. Keep the ultrasonic head clear of
hands and wires, lift the drive wheels, and leave the motor-battery switch off. Run on the Pi
from `~/robot` with its virtual environment active:

```bash
cd ~/robot
source .venv/bin/activate
python - <<'PY'
import time
from gpiozero import Servo

servo = Servo(25, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3)

try:
    for label, value in (("forward", 0.35), ("stop", 0.0), ("reverse", -0.35), ("stop", 0.0)):
        print(f"Servo: {label}")
        servo.value = value
        time.sleep(2)
finally:
    servo.value = 0.0
    servo.detach()
PY
```

The head should turn in opposite directions for the two powered settings and stop at `0.0`.
If it spins at `0.0`, disconnect power and correct the servo's neutral setting before running
the ultrasonic radar. `python -m src.robot.calibrate spin` measures the final spin rate and
selects the direction used by the robot.
