# Build Guide (Raspberry Pi version)

Work through this top to bottom. Test each subsystem **before** adding the next —
it is far easier to find a wiring mistake in isolation.

> **Change 35 additions** (see `BUILD.md` §3.1 for the authoritative pin list):
> **MPU-6050 IMU** on the I²C bus (SDA=GPIO2, SCL=GPIO3, 3V3, GND; `i2cdetect`
> shows **0x68**), mounted rigid on the printed `imu_bracket` near the axle; and
> **Hall wheel encoders** (left C1/C2 → GPIO16/20, right C1/C2 → GPIO21/26,
> **3V3**/GND — not 5 V), needing `pigpiod` running. These feed the onboard motion estimate
> (`src/robot/odometry.py`) the blind-deploy pipeline relies on
> (`docs/how-it-works.md`; approaches tried: `docs/iteration-history.md`).

> **Wiring diagram:** `docs/wiring_diagram.png` (two panels — power split + signal
> wiring with every BCM pin). Regenerate with `python hardware/wiring_diagram.py`.
> `docs/wiring.html` is the same diagram with the full connection tables.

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
   pip install -r src/robot/requirements-pi.txt
   ```
   That's `pyserial` (LD19 UART), `gpiozero` + `lgpio` (motors, HC-SR04, FS90R),
   and `smbus2` (AS5600 over I2C). Also: `sudo raspi-config nointeractive do_i2c 0`.

---

## 2. Power architecture

```
 18650 x2 pack (~7.4V) ──► L298N  +12V / VMS terminal
                          L298N  GND ─────┬──────────────┐
                                          │              │
 USB power bank (5V/3A) ───► Pi 4 USB-C   │              │
                          Pi GND ─────────┘              │
                                                         │
                          (every ground tied together) ──┘
```

- **Do not** power the Pi from the L298N 5 V regulator — under motor load it
  browns out and resets the Pi mid-run.
- Remove the L298N's `5V-EN` jumper only if you are feeding it a separate 5 V;
  with a 7.4 V pack and the jumper **on**, its onboard regulator is fine for the
  logic side. You are not using its 5 V output for the Pi either way.
- Add a physical **kill switch** (cheap rocker switch) in series with the 18650
  pack's positive lead so you can stop the robot instantly.

---

## 3. Motors + L298N

Chassis has 2 TT drive motors. Wire the left motor to `OUT1/OUT2`, the right
motor to `OUT3/OUT4`. The front caster is free-rolling -- nothing to wire.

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
time in your lab notebook; re-check every run session.

---

## 4. HC-SR04 spinning turret (continuous servo + AS5600 encoder + slip ring)

The HC-SR04 rides on the `sonar_turret_rotor`, which the **continuous-rotation
servo** spins forever. Its 4 wires run **through the slip ring** so nothing winds
up. The **AS5600** on the `sonar_encoder_post` reads a magnet in the rotor crown
and reports the angle over I2C.

### HC-SR04 → through the slip ring → the Pi
The HC-SR04's VCC/TRIG/ECHO/GND go to 4 of the slip ring's **rotor** wires; the
matching 4 **stator** wires go to the Pi. **ECHO is 5 V — use the divider**
(1 kΩ ECHO→GPIO, 2 kΩ GPIO→GND) on the *stator* side.

| HC-SR04 pin | slip-ring pair → Pi |
|---|---|
| VCC | 5 V (Pi pin 2/4) |
| TRIG | GPIO 23 |
| ECHO | divider → GPIO 24 |
| GND | GND |

### Continuous servo (does NOT go through the slip ring — it's on the stator)
| CR-servo wire | To |
|---|---|
| Signal | GPIO 25 |
| + | 5 V |
| − | GND |

### AS5600 encoder (on the fixed encoder post — no slip ring)
| AS5600 pin | To |
|---|---|
| VCC | 3.3 V (Pi pin 1) |
| GND | GND |
| SDA | GPIO 2 (SDA1) |
| SCL | GPIO 3 (SCL1) |

Enable I2C: `sudo raspi-config nointeractive do_i2c 0 && sudo reboot`, then
`i2cdetect -y 1` should show **0x36**. `pip install smbus2`.

### Assembly
1. CR servo into `sonar_turret_base`, shaft up, flange screwed to the ledges.
2. Slip-ring stator into the base lid bore; rotor coupled to the printed
   `sonar_turret_rotor`; rotor pressed onto the servo horn. The rotor's
   underside (a printed thrust-bearing ring) should rest lightly on the
   turret base's lid, not hang free above it — the horn drives rotation,
   the ring carries the weight. Spin it by hand; it should turn smoothly
   with no wobble or binding.
3. Diametric magnet into the rotor-crown pocket. `sonar_encoder_post` bolts to
   the base's two rear bosses; AS5600 in its face-down recess, **~1.5 mm** above
   the magnet (`i2cdetect` must still see 0x36 when you spin it by hand).
4. HC-SR04 in the rotor arm, acoustic axis **95 mm** above the floor
   (`hardware/verify_fit.py` sets this). **The sensor head prints as two
   pieces** — `sonar_turret_rotor`'s arm is an open-topped cradle, not a
   sealed pocket. Route the 4 wires down toward the hub, drop the module in
   from above, seat the board and header, then glue (or 2 small screws)
   `sonar_rotor_cap` on top, lining its 2 pilot holes up over the cradle's
   alignment pegs. The rotor's opposite side carries a solid printed
   counterweight — no assembly needed, it's part of the print — but if it
   still spins unevenly once the real HC-SR04 + wiring are mounted, add a
   small weight (tape/washer) to whichever side is light.
5. Turret base slides onto the deck's dovetail front mount (sideways) and
   gets one M3 retention screw — see `hardware/README.md` "Swapping
   sensors". Not bolted on; it's the same tool-free mount `lidar_mast` uses.

### Calibrate the spin
`SONAR_SPIN_VALUE` in `src/robot/sensors.py` sets the CR-servo speed. Tune it so a
full revolution takes ~0.8 s (**~1.25 rev/s**); confirm with the encoder
(`_angle_deg()` should sweep 360° in ~0.8 s). Set `SONAR_FORWARD_OFFSET_DEG` to
the AS5600 reading when the HC-SR04 faces robot-forward, and flip
`SONAR_SPIN_SIGN` if the angle runs backwards.

Test:
```bash
python -m src.robot.sensors --selftest ultrasonic
```
Wave a book at 10 / 30 / 60 cm; the printed table should show a clear minimum near
0° and "--" (no echo) elsewhere, refreshing about once per second.

---

## 5. LiDAR (LD19 / D300)

The LD19 wires **direct to the GPIO UART** — skip the bundled USB-UART adapter,
so `LIDAR_PORT` stays `/dev/serial0` and the driver is unchanged.

1. Wire the LD19's 4-wire pigtail straight to the Pi header: **VCC → 5 V**,
   **GND → GND**, **TX → Pi RX** (GPIO15 / pin 10), **RX → Pi TX** (GPIO14 /
   pin 8, unused by the driver but wire it anyway). Confirm your module's TX
   is 3.3 V logic (LD19/D300 datasheet) before wiring it straight into a 3.3 V
   Pi input.
2. The device is `/dev/serial0` (`LIDAR_PORT` in `src/robot/sensors.py`) — the
   primary UART, already enabled in §1 (`do_serial_hw 0` / `do_serial_cons 1`).
   Give yourself permission: `sudo usermod -aG dialout pi` then re-login.
3. `src/robot/lidar_ld19.py` is the **complete** driver — a threaded reader that
   parses the 47-byte packets (230400 8N1), **CRC-8-checks each one** with
   LDROBOT's table, interpolates the per-point angle, and keeps a rolling
   revolution. No external SDK.
4. Bolt the LiDAR to the printed `lidar_mast` (3× M2.5 into the LD19's base
   holes), mast slid onto the deck's dovetail front mount + 1 retention
   screw (same tool-free mount the sonar turret uses) → scan plane at
   **95 mm**, centered.
   Point the module's triangle / "This forward" mark straight ahead; the residual
   error is removed by `LIDAR_FORWARD_OFFSET_DEG` (from `calibrate.py`).

Test:
```bash
python -m src.robot.sensors --selftest lidar
```
Prints angle → distance every scan. Put a box 50 cm ahead → clear minimum near 0°.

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
      ballast well so LiDAR-build mass = ultrasonic-build mass. Record in your lab notebook.

---

## 7. Software layout  (all complete — no skeletons)

```
src/robot/
  lidar_ld19.py       LD19 driver: threaded reader, CRC-8, angle interpolation, rolling cloud + read_stream sampler
  sensors.py          LidarSensor / UltrasonicSensor -- both:  read_stream(dt) -> (bearing_deg, range_cm) at 50 Hz
                      (plus read() -> (front,left,right) for the reflex baseline)
  motors.py           Drive.forward() / pivot_*(ms) / velocity(v, w) / stop()  (gpiozero Robot)
  avoidance.py        decide() + run(sensor, drive)  -- the reflex BASELINE, FROZEN after the pilot
  odometry.py         MPU-6050 gyro + wheel encoders -> measured (yaw_rate, speed)  (Change 35)
  perception.py        classify_scan (wall vs. cone) + ConeMap (known + detected obstacles)  -- SHARED with the sim
  localize.py         SpinLocalizer (startup, incl. the 180deg sign) + TrackingLocalizer (continuous drift correction)  -- SHARED with the sim
  navigator.py        A* replanned every step against the live cone list + pure-pursuit + beam guard  -- SHARED with the sim
  policy_runner.py    run_policy(sensor)  -- the classical loop: perception -> localize -> navigator -> (v, w), 50 Hz target, no network
  run_trial.py        ... --controller {reflex,policy}
  calibrate.py        python -m src.robot.calibrate  -> prints the constants to paste back
  requirements-pi.txt  pyserial / gpiozero / lgpio / smbus2 / numpy
```

There is no model file to build or copy — `perception.py` / `localize.py` /
`navigator.py` do the whole job and are the same files the sim runs
(`docs/algorithm.md`).

### Order of operations on the Pi
1. `pip install -r src/robot/requirements-pi.txt`
2. `python -m src.robot.calibrate` -> paste `DRIVE_SPEED` + trims into `motors.py`,
   `LIDAR_FORWARD_OFFSET_DEG` / `SONAR_*` into `sensors.py`
3. `python -m src.robot.sensors --selftest lidar` and `--selftest ultrasonic`
4. `python -m src.robot.avoidance` (laptop dry-run, `FakeSensor`) to sanity-check the reflex
5. No model file to copy — the pipeline is plain code (`perception.py` /
   `localize.py` / `navigator.py`), already on the Pi with the rest of the repo
6. `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy \`
   `    --session N --run NN`
   -- prints a pre-check (angles returning, scan latency), then waits for ENTER,
   runs the 50 Hz-target loop, and appends one row to `data/runs.csv`.
   (Drop `--controller policy` for a reference reflex run.)

Copy `data/runs.csv` off the Pi after every session.
