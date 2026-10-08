# Build guide and command reference

Wiring, Raspberry Pi setup, a test for each subsystem, and the laptop commands for
the simulator, the CAD checks, and the tests (section 9). Bring up one
subsystem at a time and test it before adding the next; a wiring mistake is much
easier to find in isolation. `BUILD.md` is the overall checklist; this document
has the detail.

Wiring diagram: `docs/wiring_diagram.png`, one numbered wire per row (W1 to W48)
with its start pin, its colour and its end pin, regenerated with
`python hardware/wiring_diagram.py`. `docs/wiring.html` has the same wiring as
connection tables.

---

## 1. Raspberry Pi setup

1. Install **Raspberry Pi Imager** on the laptop.
2. Flash **Raspberry Pi OS Lite (64-bit)** to the microSD card. In Imager's
   settings, set the hostname to `robot`, enable SSH, and set Wi-Fi and locale.
3. Boot the Pi and connect from the laptop: `ssh <your user>@robot.local`.
4. Run the setup script. It updates the Pi, installs the packages, enables the UART and
   I2C, and builds pigpio v79 from source as a service (Raspberry Pi OS Trixie has no
   `pigpio` package; the wheel encoders and the HC-SR04 both use it). On the laptop, in
   PowerShell, from the repository root:
   ```powershell
   scp pi/setup.sh <your user>@robot.local:setup.sh
   ssh -t <your user>@robot.local "bash setup.sh && sudo reboot"
   ```
   The script is plain bash because it runs on the Pi. `ssh` and `scp` ship with Windows 10
   and 11.
   `dtoverlay=disable-bt` moves Bluetooth off the main UART. Without it,
   `/dev/serial0` on a Pi 4 is the mini UART, whose baud rate follows the CPU
   clock and corrupts the LiDAR's 230400-baud stream.
5. Install the project:
   ```bash
   git clone <repository URL> ~/robot
   cd ~/robot
   python3 -m venv .venv && source .venv/bin/activate
   pip install -r src/robot/requirements-pi.txt
   ```

---

## 2. Power

```
 18650 × 2 pack (~7.4 V) ──► kill switch ──► L298N +12V / GND
 USB-C power bank (5 V / 3 A) ─────────────► Pi 4 USB-C
 every ground joined: battery −, L298N GND, Pi GND
```

- The Pi has its own supply. **Do not** power it from the L298N's 5 V regulator:
  motor current makes that rail sag and resets the Pi mid-run.
- Leave the L298N's `5V-EN` jumper on; its regulator powers only the driver's own
  logic.
- The kill switch goes in the battery pack's positive lead, so the motors can be
  cut instantly.

---

## 3. Motors and L298N

Each encoder motor has a 6-pin cable carrying both the motor and the encoder:
M+ and M− go to the L298N (left motor to `OUT1/OUT2`, right to `OUT3/OUT4`); the
encoder pins are wired in §6. The caster is passive.

| L298N | Pi (BCM) | Purpose |
|---|---|---|
| ENA | GPIO 12 | left speed (PWM) |
| IN1 | GPIO 5 | left direction |
| IN2 | GPIO 6 | left direction |
| IN3 | GPIO 13 | right direction |
| IN4 | GPIO 19 | right direction |
| ENB | GPIO 18 | right speed (PWM) |
| GND | GND | shared ground (required) |

Test:
```bash
python -c "from gpiozero import Robot; from time import sleep; \
r=Robot(left=(5,6,12), right=(13,19,18)); r.forward(0.4); sleep(1); r.stop()"
```
The robot should roll forward for about a second. If a wheel turns backward,
swap that motor's M+ and M−. Speed and straight-line trim are set later by
`python -m src.robot.calibrate motors` (target 0.25 m/s: a 1 m line in about
4 s).

---

## 4. Ultrasonic turret

The HC-SR04 rides on `us_rotor`, in `us_head_carrier`. The FS90R servo turns the
rotor through a 28:34 gear pair (`us_pinion` on the servo horn). Its four wires pass
through the slip ring so they never wind up. The AS5600 on `us_gantry` reads a
magnet in the top of the rotor's hub and reports the rotor angle over I²C.

### HC-SR04, through the slip ring

The HC-SR04's four pins connect to four of the slip ring's rotor wires; the
matching stator wires go to the Pi. ECHO is a 5 V signal, so it passes through a
divider (1 kΩ from ECHO to the GPIO, 2 kΩ from the GPIO to GND) on the stator
side.

| HC-SR04 | Pi |
|---|---|
| VCC | 5 V |
| TRIG | GPIO 23 |
| ECHO | GPIO 24, through the divider |
| GND | GND |

### Servo (stationary side, no slip ring)

| Servo wire | Pi |
|---|---|
| Signal | GPIO 25 |
| + | 5 V |
| − | GND |

### AS5600 (stationary gantry, no slip ring)

| AS5600 | Pi |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO 2 |
| SCL | GPIO 3 |

`i2cdetect -y 1` should show **0x36**.

### Assembly

The module is built on the bench, then slid onto the robot. Every screw is in
`hardware/README.md` ("Screws", "Assembly order", steps 7-12).

1. Screw the servo into its pocket in `us_base`, shaft up (2 × M2 × 8).
2. Fit the horn with the servo's own screw, and drop `us_pinion` over it.
3. Screw the slip ring's flange onto the collar's journal (2 × M2 × 6).
4. On `us_rotor`: screw on `us_head_carrier` (2 × M3 × 8), drop the HC-SR04 in
   from the top and pin it with two pieces of 1.75 mm filament, then fit the
   carrier top (2 × M3 × 16). Fit `us_counterweight` through its slot
   (2 × M3 × 16), load the trim wells with M3 nuts and drive the four M3 × 20 trim
   bolts up from below. Glue the diametric magnet into the top of the hub.
5. Press the rotor onto the journal so its boss seats in the slip ring's socket.
   A dab of dry PTFE lube on the graphite thrust face helps. Turned by hand, the
   rotor should spin freely and the gears mesh without binding. If it spins
   unevenly with the wiring fitted, move nuts between the trim wells.
6. Screw the AS5600 onto `us_gantry` (2 × M3 × 8), then the gantry onto the base
   from below (2 × M3 × 12). The chip sits about 2 mm above the magnet;
   `i2cdetect` should still show 0x36 as the rotor turns.
7. Slide the module onto the rail from the robot's right side until the latch
   clicks, then push the harness plug onto the dock (`hardware/README.md`,
   "Swapping sensors").

### Calibration and test

Run these three in order:

1. `python -m src.robot.calibrate sonar-dir`: turn the unpowered rotor a quarter
   turn counter-clockwise by hand. This sets `SONAR_SPIN_SIGN` so bearings count
   counter-clockwise (+90° = left), the same as the simulator, however the magnet
   is mounted.
2. `python -m src.robot.calibrate spin`: sets the servo command for about
   1.25 rev/s, counter-clockwise (`SONAR_SPIN_VALUE`). If the rotor turns the
   other way, the step reverses the command itself.
3. `python -m src.robot.calibrate sonar-offset`: with the HC-SR04 facing straight
   ahead, sets `SONAR_FORWARD_OFFSET_DEG` so that direction reads 0°.

```bash
python -m src.robot.sensors --selftest ultrasonic
```
Hold a book at 10, 30, and 60 cm. The output should show a clear minimum near 0°
and "--" (no echo) elsewhere, refreshing about once a second.

---

## 5. LiDAR (LD19)

The LD19 connects directly to the Pi's UART; its bundled USB adapter is not
used.

1. Wire the LD19's four-wire cable: **VCC → 5 V**, **GND → GND**, **LiDAR TX →
   GPIO 15** (Pi RX), **LiDAR RX → GPIO 14** (Pi TX; unused by the driver). The
   LD19's TX is 3.3 V logic, so it connects directly.
2. The device is `/dev/serial0` (`LIDAR_PORT` in `src/robot/sensors.py`), enabled
   in §1.
3. `src/robot/lidar_ld19.py` is the driver: each control step it reads the bytes
   waiting on the serial port, parses the 47-byte packets (230400 8N1), checks
   each packet's CRC-8, converts every point's angle to the robot's
   counter-clockwise frame, and keeps the newest return at each bearing.
4. Screw the LD19 to `lidar_base`'s pedestal (3 × M2.5 × 8), with its forward mark
   facing ahead, fill the ballast box and press on its lid. Slide the module onto
   the rail from the robot's right side until the latch clicks, and push the
   harness plug onto the dock.
   `python -m src.robot.calibrate lidar` measures the remaining angle offset
   (`LIDAR_FORWARD_OFFSET_DEG`) with a dowel dead ahead, then asks for the dowel
   on the robot's left and checks it reads +90°. The LD19 measures angles
   clockwise and the robot counter-clockwise; this check confirms the driver's
   conversion on your hardware.

```bash
python -m src.robot.sensors --selftest lidar
```
Place a box 50 cm ahead: the output should show a clear minimum near 0°.

---

## 6. IMU and wheel encoders

These give the robot its own motion estimate (`src/robot/odometry.py`): heading
from the gyro, forward speed from the wheel encoders.

### MPU-6050

Screw the board flat onto its pads on the deck, under the Pi, chip up
(2 × M3 × 8): its Z axis must point straight up, because the robot reads yaw from
the gyro's Z axis.

| MPU-6050 | Pi |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO 2 |
| SCL | GPIO 3 |

It shares the I²C bus with the AS5600; `i2cdetect -y 1` should show **0x68** as
well as 0x36.

### Wheel encoders

| Encoder pin | Pi |
|---|---|
| Left A / B | GPIO 16 / GPIO 20 |
| Right A / B | GPIO 21 / GPIO 26 |
| VCC | **3.3 V** |
| GND | GND |

Power the encoders from **3.3 V**, not 5 V: their outputs swing to their supply
voltage, and the Pi's pins tolerate only 3.3 V. The `pigpiod` service must be
running (§1).

### Calibration

```bash
python -m src.robot.calibrate odometry
```
With the motors switched off, push the robot along a 1.00 m line, then turn it
one full turn counter-clockwise by hand. The script prints the encoder counts
per wheel revolution and the direction signs for both encoders and the gyro;
paste them into `odometry.py` and `hardware/params.py`.

---

## 7. Mounting checklist

- [ ] `python hardware/verify_fit.py` passes.
- [ ] The LiDAR scan plane and the HC-SR04 axis are both 95 ± 3 mm above the
      floor.
- [ ] Both sensors face straight ahead at rest, on the robot's centreline.
- [ ] Nothing but the sensor reaches the 95 mm plane; wires are routed low.
- [ ] Everything on the deck is fastened and does not shift between runs.
- [ ] The kill switch can be reached without chasing the robot.
- [ ] Both configurations weigh the same within ±10 g, using spare nuts in the
      LiDAR module's ballast box. Record both masses.

---

## 8. Running

```bash
python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN
```

`run_trial` checks that the sensor is returning data, waits for Enter, runs the
50 Hz control loop, prompts for the values it cannot measure, and appends one
row to `data/runs.csv`. Omit `--controller policy` for a run of the reference
reflex. Copy `data/runs.csv` off the Pi after every session.

### Before the first trial

```bash
# on the Pi, in the project folder with the virtual environment active
python -m src.robot.calibrate
python -m src.robot.policy_runner fake     # the full pipeline with no hardware; the loop should hold about 50 Hz
python -m src.robot.run_trial --sensor lidar --controller policy --session 0 --run 00   # practice run; session 0 is discarded
```

`calibrate` walks through each step and prints the constants to paste into
`odometry.py`, `motors.py`, `sensors.py`, and `hardware/params.py`. Steps can be
run on their own: `python -m src.robot.calibrate odometry` (also `motors`,
`lidar`, `sonar-dir`, `spin`, `sonar-offset`; run the three sonar steps in that
order).

---

## 9. Laptop commands: simulator, CAD checks, tests

These run in PowerShell on Windows. Background: [`simulation.md`](simulation.md).

### Laptop setup (once)

```powershell
python -m venv .venv-rl
.venv-rl\Scripts\Activate.ps1        # Linux/macOS: source .venv-rl/bin/activate
pip install -r sim/rl/requirements-rl.txt
pip install -r analysis/requirements.txt     # for analyze.py
```

### Simulate

Results are appended to `sim/results/rl_eval.csv` unless `--out` is given.

```bash
# the real protocol: placed anywhere, any heading -- the pre-registered prediction
python sim/rl/eval.py --sensor lidar      --course random --episodes 200
python sim/rl/eval.py --sensor ultrasonic --course random --episodes 200

# one fixed start pose, as a reference
python sim/rl/eval.py --sensor lidar      --course hero --episodes 60
python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

python analysis/analyze.py sim/results/rl_eval.csv
```

`eval.py` uses one CPU core. To use several, run copies with non-overlapping
seeds and separate output files, then combine them:

```powershell
0..4 | ForEach-Object {
  Start-Process python -NoNewWindow -ArgumentList "sim/rl/eval.py --sensor lidar --course random --episodes 40 --seed0 $(10000 + $_*40) --out shard_$_.csv"
}
```

On Linux or macOS:

```bash
for i in 0 1 2 3 4; do
  python sim/rl/eval.py --sensor lidar --course random \
    --episodes 40 --seed0 $((10000 + i*40)) --out shard_$i.csv &
done; wait
```

Each run prints the share of episodes that cleared, collided, left the arena,
timed out, or failed to localise. Record the numbers in the lab notebook before
any real runs.

`--course heldout` uses unseen cone layouts. The robot is given this course's
map, so it is expected to fail there; it is a stress test only.

### Check the build geometry

```powershell
python hardware/build_stl.py --plate-top 45.0   # render the parts from hardware/cad/sensorbot.scad
python hardware/verify_fit.py                   # fit, clearance, and sim-vs-CAD checks -> hardware/FIT_REPORT.md
```

`--plate-top` is the measured height of the chassis kit's acrylic plate (floor to
top face, 40-52 mm); it changes the turret shim. `build_stl.py` needs OpenSCAD
2025 or later on the PATH (or set `OPENSCAD`); `verify_fit.py` needs
`pip install trimesh manifold3d shapely`. Every check must pass before printing,
and after any change to `sensorbot.scad` or `params.py`.

### Watch simulated runs

```powershell
python sim/rl/view_web.py --sensor lidar --episodes 20
```

Writes `sim/rl/viewer.html`, a self-contained playback page showing the sensor
sweep, wall/cone classification, the cone map, and localisation confidence.
`--course` and `--seed` work as in `eval.py`.

### Run the tests

```powershell
python -m unittest discover -s tests
```

The suite needs only what the simulator needs (plus pandas and scipy for the
analysis tests, which skip without them). `pip install -r requirements-dev.txt`
adds hypothesis for the property tests; `HYP_N=2000` runs them harder.
It covers the LD19 driver against a fake serial port, the sim/robot timing and
sensor-delivery match, sensor angle conventions and calibration maths, the
analysis and run-log format, and the command-line argument checks.
