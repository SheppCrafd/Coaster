"""
calibrate.py  --  one interactive pass to find every tunable constant, then it
prints the exact lines to paste into motors.py / sensors.py.

    python -m src.robot.calibrate            # all four steps
    python -m src.robot.calibrate motors     # just one:  motors | lidar | spin | sonar-offset

Run it on the Pi, on the floor, with a 1 m tape line and a thin vertical target
(a dowel) you can stand exactly 50 cm dead ahead of the robot's centre.
"""

from __future__ import annotations

import sys
import time

from . import sensors as S
from .motors import Drive, DRIVE_SPEED


# --------------------------------------------------------------------------- #
def cal_motors() -> None:
    print("\n== MOTOR SPEED + TRIM ==")
    print("Put the robot on the 1 m line, nose on the start mark.")
    speed = DRIVE_SPEED
    lt = rt = 1.00
    d = Drive()
    try:
        while True:
            input(f"  speed={speed:.2f} L_trim={lt:.2f} R_trim={rt:.2f} -- ENTER to drive 3 s")
            S_L, S_R = speed * lt, speed * rt
            d._robot.value = (min(S_L, 1), min(S_R, 1))
            time.sleep(3.0)
            d.stop()
            dist = float(input("  distance travelled in cm: ").strip())
            veer = input("  veer? [l]eft / [r]ight / [n]one: ").strip().lower()[:1]
            mps = dist / 100.0 / 3.0
            print(f"  -> {mps:.3f} m/s  (target 0.25)")
            speed *= 0.25 / max(mps, 0.05)
            speed = max(0.15, min(1.0, speed))
            if veer == "l":
                lt = max(0.7, lt - 0.04)         # veers left -> ease the left motor
            elif veer == "r":
                rt = max(0.7, rt - 0.04)
            if abs(mps - 0.25) < 0.02 and veer == "n":
                break
    finally:
        d.close()
    print("\n  # --> motors.py")
    print(f"  DRIVE_SPEED = {speed:.2f}")
    print(f"  LEFT_TRIM   = {lt:.2f}")
    print(f"  RIGHT_TRIM  = {rt:.2f}")


# --------------------------------------------------------------------------- #
def cal_lidar_offset() -> None:
    print("\n== LiDAR FORWARD OFFSET ==")
    print("Stand the dowel 50 cm DEAD AHEAD of the robot centre. Nothing else within 1 m.")
    input("  ENTER to read the LiDAR")
    from . import lidar_ld19
    dev = lidar_ld19.LD19(S.LIDAR_PORT, forward_offset_deg=0.0)
    dev.start()
    time.sleep(2.0)
    cloud = dev.latest_cloud()
    dev.stop()
    near = [(a, v[0]) for a, v in cloud.items() if 30 < v[0] < 70]
    if not near:
        print("  !! no return in the 30-70 cm band -- reposition the dowel and retry")
        return
    a, dcm = min(near, key=lambda p: p[1])
    print(f"  nearest return: {dcm:.0f} cm at raw bearing {a} deg")
    print("\n  # --> sensors.py  (and lidar_ld19.FORWARD_OFFSET_DEG)")
    print(f"  LIDAR_FORWARD_OFFSET_DEG = {float(a):.1f}")


# --------------------------------------------------------------------------- #
def cal_spin() -> None:
    print("\n== SONAR SPIN RATE ==")
    from gpiozero import Servo
    import smbus2
    servo = Servo(S.CRSERVO_PIN, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3)
    bus = smbus2.SMBus(S.AS5600_I2C_BUS)

    def raw():
        hi = bus.read_byte_data(S.AS5600_ADDR, 0x0C)
        lo = bus.read_byte_data(S.AS5600_ADDR, 0x0D)
        return (((hi & 0x0F) << 8) | lo) * 360.0 / 4096.0

    val = S.SONAR_SPIN_VALUE
    try:
        while True:
            servo.value = val
            time.sleep(1.0)
            a0, t0, unwrapped, prev = raw(), time.perf_counter(), 0.0, raw()
            while abs(unwrapped) < 360 * 3 and time.perf_counter() - t0 < 6.0:
                a = raw()
                unwrapped += ((a - prev + 180) % 360) - 180
                prev = a
            dt_s = time.perf_counter() - t0
            hz = abs(unwrapped) / 360.0 / dt_s
            sign = 1 if unwrapped > 0 else -1
            print(f"  value={val:+.2f} -> {hz:.2f} rev/s  (sign {sign:+d})  target 1.25")
            if abs(hz - 1.25) < 0.1:
                break
            val = max(-1.0, min(1.0, val * 1.25 / max(hz, 0.2)))
    finally:
        servo.value = 0.0
        servo.detach()
        bus.close()
    print("\n  # --> sensors.py")
    print(f"  SONAR_SPIN_VALUE = {val:.2f}")
    print(f"  SONAR_SPIN_SIGN  = {sign:+d}")


# --------------------------------------------------------------------------- #
def cal_sonar_offset() -> None:
    print("\n== SONAR FORWARD OFFSET ==")
    import smbus2
    bus = smbus2.SMBus(S.AS5600_I2C_BUS)
    input("  Hand-rotate the rotor so the HC-SR04 faces DEAD AHEAD, then ENTER")
    hi = bus.read_byte_data(S.AS5600_ADDR, 0x0C)
    lo = bus.read_byte_data(S.AS5600_ADDR, 0x0D)
    bus.close()
    a = (((hi & 0x0F) << 8) | lo) * 360.0 / 4096.0
    print("\n  # --> sensors.py")
    print(f"  SONAR_FORWARD_OFFSET_DEG = {a:.1f}")


STEPS = {"motors": cal_motors, "lidar": cal_lidar_offset,
         "spin": cal_spin, "sonar-offset": cal_sonar_offset}


def main() -> None:
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    for name, fn in STEPS.items():
        if which in ("all", name):
            try:
                fn()
            except KeyboardInterrupt:
                print("  (skipped)")
    print("\nPaste the printed constants into the files shown, then re-run the selftests.")


if __name__ == "__main__":
    main()
