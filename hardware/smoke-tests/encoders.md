# Gyro and wheel-encoder smoke test

This check confirms that the MPU-6050 gyro and both wheel encoders report sensible direction
and motion. Keep the robot on a stand so the drive wheels can turn freely. Run it on the Pi from
`~/robot` with the virtual environment active.

```bash
cd ~/robot
source .venv/bin/activate
python -m src.robot.calibrate odometry
```

Follow the prompts. Turn each wheel by hand in the requested direction, then rotate the robot
gently by hand for the gyro check. The calibration reports the encoder count direction, counts
per wheel revolution, and gyro direction. Save the accepted values in the files named by the
tool before allowing the robot to drive.

If either wheel count remains unchanged, inspect its encoder connector and the GPIO wiring. If
the gyro stays at zero while the robot is turned, run the I2C diagnostic in [imu.md](imu.md).
