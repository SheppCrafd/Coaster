"""
calibrate.py  --  one guided pass that finds every setting that needs tuning. At the end
it prints the exact lines to paste into motors.py, sensors.py and the other files.

    python -m src.robot.calibrate            # every step
    python -m src.robot.calibrate motors     # just one step: odometry, motors, lidar, sonar-dir, spin or sonar-offset

Run it on the Pi, on the floor. You need a 1 m line of tape and a thin upright target
(a dowel) that you can stand exactly 50 cm straight ahead of the robot's centre.
"""

from __future__ import annotations

import argparse
import time

from . import calibration
from . import sensors as S
from .logging_config import add_logging_arguments, configure_logging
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
                lt = max(0.7, lt - 0.04)         # it pulls to the left, so ease off the left motor
            elif veer == "r":
                rt = max(0.7, rt - 0.04)
            if abs(mps - 0.25) < 0.02 and veer == "n":
                break
    finally:
        d.close()
    path = calibration.save({"DRIVE_SPEED": round(speed, 2), "LEFT_TRIM": round(lt, 2), "RIGHT_TRIM": round(rt, 2)})
    print(f"\n  DRIVE_SPEED = {speed:.2f}   LEFT_TRIM = {lt:.2f}   RIGHT_TRIM = {rt:.2f}")
    print(f"  saved in {path} -- copy it to the laptop and commit it (see calibration.py)")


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

    # Direction check. A forward offset alone cannot tell a mirrored scan from a correct
    # one, so check that a target on the LEFT reads about +90 degrees.
    print("\nNow move the dowel ~50 cm to the robot's LEFT (90 deg counter-clockwise from ahead).")
    input("  ENTER to read the LiDAR")
    dev = lidar_ld19.LD19(S.LIDAR_PORT, forward_offset_deg=0.0)
    left = dev.nearest_bearing(timeout_s=3.0)
    dev.close()
    if left is None:
        print("  !! no return in the 20-80 cm band -- reposition the dowel and retry")
        return
    lb = ((left[0] - a + 180.0) % 360.0) - 180.0    # its direction once the offset is applied
    print(f"  left dowel reads {lb:+.1f} deg (expect +90)")
    if abs(lb - 90.0) > 15.0:
        print("  !! the LiDAR's angle direction doesn't match the robot frame (left should be +90).")
        print("     Check lidar_ld19.robot_bearing before running any trial.")
        return
    path = calibration.save({"LIDAR_FORWARD_OFFSET_DEG": round(a, 1)})
    print(f"\n  LIDAR_FORWARD_OFFSET_DEG = {a:.1f}")
    print(f"  saved in {path} -- copy it to the laptop and commit it (see calibration.py)")


# --------------------------------------------------------------------------- #
def _as5600_raw(bus) -> int:
    hi = bus.read_byte_data(S.AS5600_ADDR, 0x0C)
    lo = bus.read_byte_data(S.AS5600_ADDR, 0x0D)
    return ((hi & 0x0F) << 8) | lo


def direction_sign(raw_before: int, raw_after: int) -> int:
    """Returns the sign that makes an anticlockwise turn by hand, from raw_before to
    raw_after, read as positive. It takes the shorter way round the 4096-count circle."""
    d = ((raw_after - raw_before + 2048) % 4096) - 2048
    return 1 if d > 0 else -1


def cal_sonar_dir() -> None:
    """Finds which way the AS5600 counts. The simulation's directions are anticlockwise
    (+90 is left), so the ultrasonic head's must be too, however the magnet is mounted."""
    print("\n== SONAR ANGLE DIRECTION ==")
    import smbus2
    bus = smbus2.SMBus(S.AS5600_I2C_BUS)
    input("  Servo unpowered. Hold the rotor still, then ENTER")
    r0 = _as5600_raw(bus)
    input("  Turn the rotor about a QUARTER TURN COUNTER-CLOCKWISE (seen from above), then ENTER")
    r1 = _as5600_raw(bus)
    bus.close()
    moved = abs(((r1 - r0 + 2048) % 4096) - 2048) * 360.0 / 4096.0
    if moved < 30.0:
        print(f"  !! the encoder only moved {moved:.0f} deg -- turn it further and retry")
        return
    S.SONAR_SPIN_SIGN = direction_sign(r0, r1)      # later steps in this run use it ...
    path = calibration.save({"SONAR_SPIN_SIGN": S.SONAR_SPIN_SIGN})   # ... and so do later runs
    print(f"\n  SONAR_SPIN_SIGN = {S.SONAR_SPIN_SIGN:+d}")
    print(f"  saved in {path} -- copy it to the laptop and commit it (see calibration.py)")


def cal_spin() -> None:
    """Finds the spin speed AND direction. The head must turn anticlockwise, as the
    simulated one does (sweep_dps above 0). Run `sonar-dir` first, so the angle sign is right."""
    print("\n== SONAR SPIN RATE ==")
    from gpiozero import Servo
    import smbus2
    servo = Servo(S.CRSERVO_PIN, min_pulse_width=0.5e-3, max_pulse_width=2.5e-3)
    bus = smbus2.SMBus(S.AS5600_I2C_BUS)

    def raw():
        hi = bus.read_byte_data(S.AS5600_ADDR, 0x0C)
        lo = bus.read_byte_data(S.AS5600_ADDR, 0x0D)
        return (((hi & 0x0F) << 8) | lo) * 360.0 / 4096.0

    target = S.SONAR_SPIN_HZ
    val = S.SONAR_SPIN_VALUE
    flipped = False
    tries = 0
    try:
        while True:
            tries += 1
            servo.value = val
            time.sleep(1.0)
            a0, t0, unwrapped, prev = raw(), time.perf_counter(), 0.0, raw()
            while abs(unwrapped) < 360 * 3 and time.perf_counter() - t0 < 6.0:
                a = raw()
                unwrapped += ((a - prev + 180) % 360) - 180
                prev = a
            dt_s = time.perf_counter() - t0
            hz = abs(unwrapped) / 360.0 / dt_s
            ccw = S.SONAR_SPIN_SIGN * unwrapped > 0       # True if it turns anticlockwise, seen from above
            print(f"  value={val:+.2f} -> {hz:.2f} rev/s {'counter-clockwise' if ccw else 'CLOCKWISE'}"
                  f"  target {target:.2f} counter-clockwise")
            if not ccw:
                if flipped:
                    print("  !! the rotor reads clockwise both ways -- run `sonar-dir` again, "
                          "and check the AS5600 magnet")
                    return
                val, flipped = -val, True                   # same speed, the other direction
                continue
            if abs(hz - target) < 0.1:
                break
            # Already at full power and still too slow: the servo can't go faster, so stop
            # here instead of measuring the same top speed forever. Fix the target instead.
            if abs(val) >= 1.0 and hz < target:
                print(f"  !! full power only reaches {hz:.2f} rev/s. Set SONAR_SPIN_HZ in sensors.py "
                      f"(and sonar_spin_hz in sim/domain_randomization.py) to about {hz:.2f}, then run this again.")
                return
            if tries >= 12:
                print("  !! the speed didn't settle after 12 tries -- check the servo and the battery")
                return
            val = max(-1.0, min(1.0, val * target / max(hz, 0.2)))
    finally:
        servo.value = 0.0
        servo.detach()
        bus.close()
    path = calibration.save({"SONAR_SPIN_VALUE": round(val, 2)})
    print(f"\n  SONAR_SPIN_VALUE = {val:.2f}")
    print(f"  saved in {path} -- copy it to the laptop and commit it (see calibration.py)")


# --------------------------------------------------------------------------- #
def cal_sonar_offset() -> None:
    print("\n== SONAR FORWARD OFFSET ==")
    import smbus2
    bus = smbus2.SMBus(S.AS5600_I2C_BUS)
    input("  Hand-rotate the rotor so the HC-SR04 faces DEAD AHEAD, then ENTER")
    raw = _as5600_raw(bus)
    bus.close()
    # This is the offset that makes sensors.sonar_bearing() read 0 here, for either sign
    a = S.sonar_bearing(raw, offset_deg=0.0)
    path = calibration.save({"SONAR_FORWARD_OFFSET_DEG": round(a, 1)})
    print(f"\n  SONAR_FORWARD_OFFSET_DEG = {a:.1f}")
    print(f"  saved in {path} -- copy it to the laptop and commit it (see calibration.py)")


# --------------------------------------------------------------------------- #
def cal_odometry() -> None:
    """Finds the wheel sensors' direction signs and counts per wheel turn, then the gyro's sign.
    The simulation reads ENC_CPR from odometry.py, so its wheel-sensor resolution follows."""
    import math
    from . import odometry as O
    print("\n== ODOMETRY: ENCODERS + GYRO ==")
    odo = O.Odometry()
    try:
        print("Motors OFF (battery switch off). Put the robot's axle on the start of the 1 m line.")
        input("  ENTER, then PUSH it straight forward by hand exactly 1.00 m ... ")
        l0, r0 = odo._lcnt, odo._rcnt
        input("  ENTER when the axle is on (or near) the 1.00 m mark (39 3/8 in) ")
        dl, dr = odo._lcnt - l0, odo._rcnt - r0
        # Nobody stops exactly on the mark: measure where the axle really is and type it in.
        got = input("  how far did the axle really move, in INCHES? (measure it, e.g. 39.5; ENTER for 39.37 = 1 m) ").strip()
        dist_m = float(got) * 0.0254 if got else 1.0
        if not 0.3 <= dist_m <= 3.0:                     # 12 to 118 inches
            print(f"  !! {dist_m:.2f} m looks wrong -- push again")
            return
        if dl == 0 or dr == 0:
            print(f"  !! left {dl} / right {dr} counts -- an encoder isn't wired (GPIO16/20, 21/26) or pigpiod is off")
            return
        sl = O.ENC_LEFT_SIGN * (1 if dl > 0 else -1)
        sr = O.ENC_RIGHT_SIGN * (1 if dr > 0 else -1)
        per_m = (abs(dl) + abs(dr)) / 2.0 / dist_m
        cpr = per_m * 2.0 * math.pi * O.WHEEL_RADIUS_M
        print(f"  left {dl:+d} counts, right {dr:+d} counts over {dist_m:.3f} m  ({abs(dl - dr) / (per_m * dist_m):.1%} apart)")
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
        path = calibration.save({"ENC_CPR": round(cpr, 1), "ENC_LEFT_SIGN": sl,
                                 "ENC_RIGHT_SIGN": sr, "GYRO_SIGN": gs})
        print(f"\n  ENC_CPR = {cpr:.1f}   ENC_LEFT_SIGN = {sl:+d}   ENC_RIGHT_SIGN = {sr:+d}   GYRO_SIGN = {gs:+d}")
        print(f"  saved in {path} -- copy it to the laptop and commit it (see calibration.py)")
    finally:
        odo.close()


STEPS = {"odometry": cal_odometry, "motors": cal_motors, "lidar": cal_lidar_offset,
         "sonar-dir": cal_sonar_dir, "spin": cal_spin, "sonar-offset": cal_sonar_offset}


def main() -> None:
    parser = argparse.ArgumentParser(description="Calibrate Coaster hardware subsystems.")
    parser.add_argument("step", nargs="?", default="all", choices=("all", *STEPS),
                        help="calibration step to run")
    add_logging_arguments(parser)
    args = parser.parse_args()
    which = args.step
    logger = configure_logging(level=args.log_level, log_file=args.log_file)
    logger.info("calibration started | step=%s", which)
    for name, fn in STEPS.items():
        if which in ("all", name):
            try:
                logger.info("calibration step started | step=%s", name)
                fn()
                logger.info("calibration step completed | step=%s", name)
            except KeyboardInterrupt:
                logger.warning("calibration step skipped | step=%s", name)
                print("  (skipped)")
    print("\nSaved in src/robot/calibration.json. Copy it to the laptop and commit it, then re-run the selftests.")
    logger.info("calibration finished | step=%s", which)


if __name__ == "__main__":
    main()
