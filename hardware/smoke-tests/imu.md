# IMU smoke test

This test reads accelerometer, gyroscope, and temperature data from an MPU-6050 connected to
the Raspberry Pi's I2C bus. Run it on the Pi from `~/robot` with the virtual environment
active, and press `Ctrl+C` to stop.

```bash
cd ~/robot
source .venv/bin/activate
python -u - <<'PY'
import time
from smbus2 import SMBus

ADDR = 0x68
bus = SMBus(1)

try:
    bus.write_byte_data(ADDR, 0x6B, 0x00)
    time.sleep(0.1)

    print("Starting MPU-6050 diagnostic...")

    while True:
        try:
            data = bus.read_i2c_block_data(ADDR, 0x3B, 14)

            def signed16(high, low):
                value = (high << 8) | low
                return value - 65536 if value >= 32768 else value

            ax, ay, az = [
                signed16(data[i], data[i+1])
                for i in (0, 2, 4)
            ]

            temp = signed16(data[6], data[7])
            gx, gy, gz = [
                signed16(data[i], data[i+1])
                for i in (8, 10, 12)
            ]

            print(
                f"ACCEL {ax/16384:6.2f} {ay/16384:6.2f} {az/16384:6.2f} g | "
                f"GYRO {gx/131:7.2f} {gy/131:7.2f} {gz/131:7.2f} deg/s | "
                f"TEMP {temp/340+36.53:.2f} C"
            )

        except OSError as e:
            print(f"I2C ERROR: {e}")

        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nStopped.")

finally:
    bus.close()
PY
```