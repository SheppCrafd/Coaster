# Build Guide (Raspberry Pi version)

Work through this top to bottom. Test each subsystem **before** adding the next —
it is far easier to find a wiring mistake in isolation.

---

## 1. Raspberry Pi OS setup (do while parts ship)

1. On the laptop, install **Raspberry Pi Imager**.
2. Flash **Raspberry Pi OS Lite (64-bit)** to the 32 GB microSD.
   - In Imager's settings (gear icon): set hostname `robot`, enable **SSH** with a
     password, set your Wi-Fi SSID/password, set locale.
3. Boot the Pi, then from the laptop: `ssh pi@robot.local`
4. Update and install packages:
   ```bash
   sudo apt update && sudo apt full-upgrade -y
   sudo apt install -y python3-pip python3-venv git
   sudo raspi-config nointeractive do_serial_hw 0     # enable UART hardware
   sudo raspi-config nointeractive do_serial_cons 1   # disable serial console
   sudo reboot
   ```
5. Project code:
   ```bash
   git clone <your repo>  ~/robot        # or copy this folder over with scp
   cd ~/robot
   python3 -m venv .venv && source .venv/bin/activate
   pip install pyserial gpiozero lgpio
   ```
   `gpiozero` with the `lgpio` backend is the simplest way to drive motors,
   read the HC-SR04, and command the servo from Python on Pi OS Bookworm.

---

## 2. Power architecture

```
 18650 x2 pack (~7.4V) ──► L298N  +12V / VMS terminal
                          L298N  GND ─────┬──────────────┐
                                          │              │
 USB power bank (5V/2.4A) ──► Pi USB-C    │              │
                          Pi GND ─────────┘              │
                                                         │
                          (every ground tied together) ──┘
```

- **Do not** power the Pi from the L298N 5 V regulator — under four-motor load it
  browns out and resets the Pi mid-run.
- Remove the L298N's `5V-EN` jumper only if you are feeding it a separate 5 V;
  with a 7.4 V pack and the jumper **on**, its onboard regulator is fine for the
  logic side. You are not using its 5 V output for the Pi either way.
- Add a physical **kill switch** (cheap rocker switch) in series with the 18650
  pack's positive lead so you can stop the robot instantly.

---

## 3. Motors + L298N

Chassis has 4 TT motors. Wire left pair in parallel to `OUT1/OUT2`, right pair in
parallel to `OUT3/OUT4`.

| L298N pin | Pi (BCM) | Notes |
|---|---|---|
| ENA | GPIO 12 | PWM — left speed |
| IN1 | GPIO 5 | left direction A |
| IN2 | GPIO 6 | left direction B |
| IN3 | GPIO 13 | right direction A |
| IN4 | GPIO 19 | right direction B |
| ENB | GPIO 18 | PWM — right speed |
| GND | GND (pin 6/9/14/…) | **shared ground — required** |

Test:
```bash
python -c "from gpiozero import Robot; from time import sleep; \
r=Robot(left=(5,6,12), right=(13,19,18)); r.forward(0.4); sleep(1); r.stop()"
```
The robot should roll straight for ~1 s. If it curves, swap that side's IN pins or
trim one side's speed in `motors.py`.

**Speed calibration.** Tape a 1.00 m line on the floor. Adjust the PWM value until
the robot covers it in ~4.0 s (≈ 0.25 m/s). Record the PWM value and the measured
time in `LOG.md`; re-check every run session.

---

## 4. HC-SR04 ultrasonic + SG90 servo

**ECHO is 5 V — the Pi is 3.3 V. Use a divider** (1 kΩ from ECHO to the GPIO,
2 kΩ from that GPIO node to GND). TRIG can be driven directly from 3.3 V.

| Sensor pin | To |
|---|---|
| VCC | 5 V (Pi pin 2 or 4) |
| TRIG | GPIO 23 |
| ECHO | divider → GPIO 24 |
| GND | GND |

| SG90 wire | To |
|---|---|
| Orange (signal) | GPIO 25 |
| Red (+) | 5 V |
| Brown (−) | GND |

Mount the HC-SR04 in the printed `ultrasonic_head` on the servo horn, pointing
straight ahead at the servo's center position. The `servo_cradle` bolts to the
shared front mount so the servo axis is on the robot centerline and the sensor's
acoustic axis lands at **95 mm** above the floor (set by the printed parts — see
`hardware/verify_fit.py`).

Test:
```bash
python -m src.robot.sensors --selftest ultrasonic
```
Wave a book at 10 / 30 / 60 cm and confirm sane readings; sweep should step
smoothly from −90° to +90°.

---

## 5. LiDAR (LD19 / D300)

1. Plug the LiDAR's ribbon into its USB-UART adapter, adapter into a Pi USB port.
2. Find the device: `ls /dev/ttyUSB*` → usually `/dev/ttyUSB0`.
   Give yourself permission: `sudo usermod -aG dialout pi` then re-login.
3. The LD19 streams fixed 47-byte packets at **230400 baud, 8N1**, ~10 scans/s,
   each packet carrying 12 points with a start/stop angle, distances (mm) and
   intensities. `src/robot/sensors.py` has a minimal parser; for reference
   implementations search "LD19 / LDROBOT LD06 python parser" (the packet format
   is identical across LD06/LD19/D300).
4. Bolt the LiDAR to the printed `lidar_mast` (3× M2.5 into the LD19's base
   holes), mast onto the shared front mount. That puts the scan plane at
   **95 mm** (same as the HC-SR04 axis), centered. Point the module's triangle /
   "This forward" mark straight ahead; the small residual error is removed in
   software via `LIDAR_FORWARD_OFFSET_DEG` in `src/robot/sensors.py`.

Test:
```bash
python -m src.robot.sensors --selftest lidar
```
Should print a table of angle → distance and a rough ASCII radar. Put a box 50 cm
ahead and confirm a clear minimum near 0°.

---

## 6. Mounting checklist

- [ ] `python hardware/verify_fit.py` prints **PASS** (heights, clearances, bed size)
- [ ] LiDAR scan plane and HC-SR04 acoustic axis both at **95 ± 3 mm** (tape-measure check)
- [ ] Both sensors on the robot centerline, aimed straight ahead at rest
- [ ] Nothing on the robot reaches the 95 mm scan plane except the sensor itself
      (Pi, battery, L298N all sit below ~80 mm — route wires low)
- [ ] Pi, battery, breadboard on the printed `deck` — no shifting between runs
- [ ] Kill switch reachable without chasing the robot
- [ ] **Weigh the robot** in each configuration; add coins to the `battery_clip`
      ballast well so LiDAR-build mass = ultrasonic-build mass. Record in `LOG.md`.

---

## 7. Software layout

```
src/robot/
  sensors.py     LidarSensor / UltrasonicSensor — both expose  scan() -> [(angle_deg, dist_cm), ...]
  motors.py      forward(v), pivot_left(ms), pivot_right(ms), stop()
  avoidance.py   one loop: scan -> decide -> act    (NEVER edit after pilot freeze)
  run_trial.py   python -m src.robot.run_trial --sensor lidar --obstacle 3 --layout B --run 07
```

`run_trial.py` should: read battery voltage prompt, start a timer, run
`avoidance.py` until a key press or timeout, then append one row to
`data/runs.csv` on the Pi. Copy `runs.csv` to the laptop after each session.
