# Hardware and code test map

Use the Pi smoke tests for real wiring and motion; use the unit tests for repeatable
hardware-free behavior. Run all live tests with the Pi's virtual environment active. Lift the
drive wheels and keep hands clear whenever a motor, servo, or sensor head can move.

## Pi smoke tests

| Component | Test |
|---|---|
| LD19 LiDAR | [lidar.md](lidar.md) — live radar view |
| HC-SR04, AS5600, and ultrasonic signal path through the slip ring | [ultrasonic.md](ultrasonic.md) — live radar view |
| FS90R rotating servo | [servo.md](servo.md) — run both directions and check neutral stop |
| MPU-6050 gyro and left/right wheel encoders | [encoders.md](encoders.md) — watch gyro rate and counts while moving by hand |
| L298N and both drive motors | [motors.md](motors.md) — brief direction checks |
| USB-C bank, 18650 motor pack, and kill switch | [power.md](power.md) — Pi undervoltage status and multimeter checks |
| MPU-6050 raw accelerometer/gyro registers | [imu.md](imu.md) — I2C register diagnostic |
| Raspberry Pi UART/I2C, `pigpiod`, installed packages, services, and system power flags | `bash verify.sh` from `~/robot` |

The slip ring and HC-SR04 echo voltage divider have no independent software interface. Their
working signal path is checked by the ultrasonic radar; inspect wiring and continuity if it
fails. The 18650 charger is external to the robot and has no code interface. Printed fit and
assembly are checked separately by `python hardware/verify_fit.py` and
`python hardware/verify_assembly.py`.

## Automated tests

From the repository root, install the development test requirements if needed, then run:

```bash
python -m unittest discover -s tests
```

The component-facing coverage is:

| Code component | Automated tests |
|---|---|
| LD19 packet parsing and angle handling | `tests/test_ld19.py`, `tests/test_smoke_radar.py` |
| HC-SR04 echo timing, AS5600 reading, servo lifecycle, and sensor lifecycle | `tests/test_sensors_hardware.py`, `tests/test_sensors_cal.py`, `tests/test_timing_parity.py`, `tests/test_smoke_radar.py` |
| Drive output, mixing, clipping, and pivots | `tests/test_motors.py` |
| MPU-6050 gyro and wheel-encoder odometry | `tests/test_odometry_hardware.py`, `tests/test_timing_parity.py` |
| Battery voltage accepted at run start | `tests/test_power.py` |
| Reference avoidance decisions and action loop | `tests/test_avoidance.py` |
| Perception, localization, navigation, course geometry, and timing | `tests/test_props.py`, `tests/test_timing_parity.py` |
| Sensor/odometry calibration | `tests/test_sensors_cal.py`, `tests/test_odometry_hardware.py` |
| Trial logging, analysis, and command-line validation | `tests/test_analysis.py`, `tests/test_cli.py`, `tests/test_power.py` |
