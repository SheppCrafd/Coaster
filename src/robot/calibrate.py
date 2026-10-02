"""
calibrate.py  --  one interactive pass to find every tunable constant, then it
prints the exact lines to paste into motors.py / sensors.py.

    python -m src.robot.calibrate            # every step
    python -m src.robot.calibrate motors     # just one:  odometry | motors | lidar | spin | sonar-offset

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
    print("Stand a dowel ~50 cm DEAD AHEAD of the robot centre. Nothing else within 1 m.")
    input("  ENTER to read the LiDAR")
    from . import lidar_ld19
    dev = lidar_ld19.LD19(S.LIDAR_PORT, forward_offset_deg=0.0)
    hit = dev.nearest_bearing(timeout_s=3.0)
    dev.close()
    if hit is None:
        print("  !! no return in the 20-80 cm band -- reposition the dowel and retry")
        return
    a, dcm = hit
    print(f"  nearest return: {dcm:.0f} cm at bearing {a:.1f} deg")

    # Direction check: a forward offset alone can't tell a mirrored scan from a
    # correct one, so confirm that a target on the LEFT reads about +90 deg.
    print("\nNow move the dowel ~50 cm to the robot's LEFT (90 deg counter-clockwise from ahead).")
    input("  ENTER to read the LiDAR")
    dev = lidar_ld19.LD19(S.LIDAR_PORT, forward_offset_deg=0.0)
    left = dev.nearest_bearing(timeout_s=3.0)
    dev.close()
    if left is None:
        print("  !! no return in the 20-80 cm band -- reposition the dowel and retry")
        return
    lb = ((left[0] - a + 180.0) % 360.0) - 180.0    # its bearing once the offset is applied
    print(f"  left dowel reads {lb:+.1f} deg (expect +90)")
    if abs(lb - 90.0) > 15.0:
        print("  !! the LiDAR's angle direction doesn't match the robot frame (left should be +90).")
        print("     Check lidar_ld19.robot_bearing before running any trial.")
        return
    print("\n  # --> sensors.py")
    print(f"  LIDAR_FORWARD_OFFSET_DEG = {a:.1f}")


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


# --------------------------------------------------------------------------- #
def cal_odometry() -> None:
    """Encoder direction signs + counts per wheel revolution, then the gyro's sign.
    The simulator reads ENC_CPR from odometry.py, so its encoder resolution follows."""
    import math
    from . import odometry as O
    print("\n== ODOMETRY: ENCODERS + GYRO ==")
    odo = O.Odometry()
    print("Motors OFF (battery switch off). Put the robot's axle on the start of the 1 m line.")
    input("  ENTER, then PUSH it straight forward by hand exactly 1.00 m ... ")
    l0, r0 = odo._lcnt, odo._rcnt
    input("  ENTER when the axle is on the 1.00 m mark ")
    dl, dr = odo._lcnt - l0, odo._rcnt - r0
    if dl == 0 or dr == 0:
        print(f"  !! left {dl} / right {dr} counts -- an encoder isn't wired (GPIO16/20, 21/26) or pigpiod is off")
        return
    sl = O.ENC_LEFT_SIGN * (1 if dl > 0 else -1)
    sr = O.ENC_RIGHT_SIGN * (1 if dr > 0 else -1)
    per_m = (abs(dl) + abs(dr)) / 2.0
    cpr = per_m * 2.0 * math.pi * O.WHEEL_RADIUS_M
    print(f"  left {dl:+d} counts, right {dr:+d} counts over 1.00 m  ({abs(dl - dr) / per_m:.1%} apart)")
    input("\n  Hold the robot dead still for the gyro bias, ENTER ")
    odo.calibrate()
    print("  You now have 8 s: turn the robot ONE full turn COUNTER-CLOCKWISE (seen from above), in place.")
    input("  ENTER to start ")
    ang, t_prev, t_end = 0.0, time.perf_counter(), time.perf_counter() + 8.0
    while time.perf_counter() < t_end:
        time.sleep(0.005)
        now = time.perf_counter()
        ang += odo._gyro_z() * (now - t_prev)
        t_prev = now
    deg = math.degrees(ang)
    gs = O.GYRO_SIGN * (1 if deg > 0 else -1)
    print(f"  gyro integrated {deg:+.0f} deg (expect +360; {abs(deg) / 360.0:.1%} of a turn)")
    print("\n  # --> odometry.py")
    print(f"  ENC_CPR = {cpr:.1f}")
    print(f"  ENC_LEFT_SIGN = {sl:+d}")
    print(f"  ENC_RIGHT_SIGN = {sr:+d}")
    print(f"  GYRO_SIGN = {gs:+d}")
    print("  # --> hardware/params.py")
    print(f"  ENC_COUNTS_PER_WHEEL_REV = {cpr:.1f}")


STEPS = {"odometry": cal_odometry, "motors": cal_motors, "lidar": cal_lidar_offset,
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
