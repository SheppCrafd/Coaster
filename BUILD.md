# Build checklist

From parts order to finished experiment. Each box is one action; work the phases
in order, since each one gates the next. Where a step needs detail, it points to
the document that has it.

Three machines are involved:

- **Laptop** (Windows): CAD and simulation, analysis, the Pi imager, the slicer.
- **Ubuntu** (native, dual-boot): only for the optional Gazebo cross-check.
- **Pi**: the Raspberry Pi 4 on the robot.

---

## Read this first

You need no prior experience with robots, Linux or 3D printing. Everything on your
computer runs in **Windows PowerShell** (Windows 10 or 11). To open it, press the
Windows key, type `PowerShell`, and press Enter. A grey box of text in this repository
is a command: type or paste it, press Enter, and wait for the prompt to come back. If
a command prints a red error, stop and look in the Troubleshooting table at the end
of this file before going on. Words you may not know are explained in the Glossary at
the end.

What it takes:

| Part | Time | Needs |
|------|------|-------|
| Software and checks (Phase 0) | an evening | the laptop only |
| Simulator (Phase 4) | 4 to 5 hours on one core; under an hour when split across cores (see `docs/build-guide.md` section 9) | the laptop only |
| Orders and printing (Phase 1) | shipping takes days | about $300 and a 3D printer, or a print service |
| Raspberry Pi first boot (Phase 1.5) | mostly waiting while it updates and builds | a microSD card and a Wi-Fi network you can join |
| Assembly, wiring, calibration (Phases 2 and 3) | several sessions | hand tools and a multimeter |
| The 60 scored runs (Phase 6) | 6 sessions of 10 runs | a flat 20 ft by 12 ft space, a phone and a tripod |

Where this file says "the repository root", it means the folder that contains this
file. Open PowerShell there with `cd lidar-vs-ultrasonic` after cloning (step 0.2).

---

## Phase 0: preparation

### 0.1 Read
- [ ] `README.md`
- [ ] `docs/experiment-design.md`: what is being tested and why one variable is enough
- [ ] `docs/bill-of-materials.md`: what to buy
- [ ] `docs/procedure.md#safety`: laser class, lithium-ion cells, moving robot

### 0.2 Software (laptop)
- [ ] Python 3 and Git. Check with `python --version` and `git --version`. If either says the command is not found, install it: `winget install Python.Python.3.13` and `winget install Git.Git`, then close PowerShell and open a new one.
- [ ] Clone the repository and work from its top folder: `git clone https://github.com/SheppCrafd/lidar-vs-ultrasonic`, then `cd lidar-vs-ultrasonic`
- [ ] Create and activate the Python environment (PowerShell): `python -m venv .venv-rl`, then `.venv-rl\Scripts\Activate.ps1`. Activate it again in every new terminal window, and run every `pip install` below inside it. If PowerShell says running scripts is disabled, run `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` once, answer `Y`, and activate again. A `(.venv-rl)` at the start of the prompt means it is active.
- [ ] `pip install -r sim/rl/requirements-rl.txt -r analysis/requirements.txt -r requirements-dev.txt` (the simulator, the analysis, and the full test suite; without the last two, some tests skip)
- [ ] `pip install trimesh manifold3d shapely numpy-stl usd-core` (the CAD checks)
- [ ] OpenSCAD **2025 or later**, for `build_stl.py`. The release on winget and on the main download page is 2021 and too old. Take a Development Snapshot from <https://openscad.org/downloads.html#snapshots>, unzip it, and point the script at it: `$env:OPENSCAD = "C:\path\to\openscad.exe"`
- [ ] A slicer for the 3D printer
- [ ] Raspberry Pi Imager
- [ ] A phone light-meter app (record which one in the lab notebook)

### 0.3 Tools
- [ ] Small Phillips and hex drivers, wire strippers, side cutters
- [ ] Soldering iron and solder (for the IMU and encoder-board headers and the ultrasonic-to-slip-ring joints)
- [ ] Multimeter
- [ ] Kitchen scale reading in grams (to match the two builds' mass)
- [ ] Phone and tripod for overhead video
- [ ] Painter's tape, a 30 cm ruler, a long tape measure, a permanent marker

### 0.4 If time runs short
Cut in this order: (1) skip the Gazebo cross-check; (2) run 20 per sensor (40
total) and note the lower statistical power; (3) run 15 per sensor, the minimum
for a credible result. **Never cut:** the single fixed course, the pilot gate,
blind scoring, the battery and mass controls, or the code freeze.

**Done when:** `python -c "import trimesh"` runs without error (with the environment active) and `python hardware/build_stl.py --plate-top 45.0` renders the parts.

---

## Phase 1: orders, printing, computer setup

### 1.1 Record the design
- [ ] In the lab notebook: the question, hypotheses H1 and H2, and the null H0 (`docs/experiment-design.md` §3).

### 1.2 Order parts (LiDAR first: longest shipping)
Links, prices, and backups: `docs/bill-of-materials.md`.
- [ ] LDROBOT LD19 LiDAR
- [ ] Raspberry Pi 4 Model B (1 GB) and a 16 GB microSD card
- [ ] 2WD chassis kit (plate, wheels, front caster); two 1:48 TT motors with Hall AB encoders (these replace the kit's own motors)
- [ ] L298N motor driver, HC-SR04, FS90R continuous-rotation servo, AS5600 encoder with magnet, 6-wire slip ring, MPU-6050 (GY-521) IMU
- [ ] USB-C power bank (5 V / 3 A), two protected button-top 18650 cells, a 2 × 18650 series holder, an 18650 charger
- [ ] Breadboard with resistor kit (1 kΩ and 2 kΩ needed), Dupont jumpers (M-F and F-F), zip ties, M2/M2.5/M3 screws and nuts
- [ ] Log each order in the spend table in `docs/bill-of-materials.md`; keep receipts in `docs/receipts/`

### 1.3 Render and check the parts (laptop)
- [ ] Install OpenSCAD 2025 or later, and `pip install trimesh manifold3d shapely`
- [ ] Measure the chassis kit's acrylic plate height (floor to top face), then `python hardware/build_stl.py --plate-top <mm>` renders all 18 parts without error
- [ ] `python hardware/verify_fit.py`: **every check passes**. If not, stop and fix `hardware/cad/sensorbot.scad` (and `hardware/params.py` to match).
- [ ] `python sim/gen_urdf.py` prints "XML OK"; `python sim/gen_usd.py` prints "USD opens clean"

### 1.4 Print
Parts and what they do: `hardware/README.md`. PLA, 0.2 mm layers, at least 3 walls, at least 25% infill. Every part prints without supports in the orientation of its STL.
- [ ] **First, two `tol_coupon`s.** Slide one's dovetail into the other's groove, drop an M3 nut into the pocket, drive screws into the pilot holes and press in the peg. If anything is too tight or loose, adjust the `T_*` tolerance values in `hardware/cad/sensorbot.scad`, re-render and print the coupons again.
- [ ] Chassis: `deck`, `turret_shim`, `turret_rail`, `belly_frame`, `battery_tray`, `bank_cradle`, `harness_plug`.
- [ ] Ultrasonic module: `us_base`, `us_rotor`, `us_head_carrier`, `us_counterweight`, `us_pinion`, `us_gantry`.
- [ ] LiDAR module: `lidar_base`, `lidar_ballast_lid`.
- [ ] `cone` × 14 and `wall_corner` × 4. Before printing the wall corners, set `paper_gap` in `sensorbot.scad` to your paper's thickness plus clearance.

### 1.5 Raspberry Pi first boot (while parts ship)
Detail and every command: `docs/build-guide.md` §1. Laptop commands are PowerShell; the Pi runs the scripts in `pi/`.
- [ ] Imager: Raspberry Pi OS Lite (64-bit), hostname `robot`, user, Wi-Fi, locale (capital city), SSH on with a password. If the Imager has no SSH or user step, use the `bootfs` method in build-guide §1.1. Boot the Pi from its 5 V supply and `ping robot.local`
- [ ] `setup.sh` (`scp`, then `ssh -t`): packages, UART on and Bluetooth off (`dtoverlay=disable-bt`; without it `/dev/serial0` is the mini UART and corrupts the LD19's 230400-baud stream), I2C, hardware groups, pigpio v79 as a service, watchdog, journald limits, SSH after network, Wi-Fi recovery and the `Robot-Fallback` hotspot. It asks for the Wi-Fi name and the hotspot password. Reboot
- [ ] Dedicated ed25519 key: generate, install, and test that key login works (build-guide §1.3)
- [ ] `project.sh`: `gh auth login` (private repository), clone to `~/robot`, virtual environment, `pip install -r src/robot/requirements-pi.txt`, import check
- [ ] `verify.sh` passes (identity, network, UART, I2C, pigpio, watchdog, SSH, timers, throttling, failed services, imports, git)
- [ ] Last, only after key login works: `lockdown.sh` turns off SSH passwords and root login (build-guide §1.6)

### 1.6 Arena supplies
Spec: `docs/procedure.md#the-course`.
- [ ] A flat, matte, hard floor with 20 × 12 ft clear (not carpet)
- [ ] A paper roll for the walls (the plan in `docs/bill-of-materials.md`, "Arena")

### 1.7 Test the wall material first
The ultrasonic sensor needs an echo from the walls. A wall that absorbs sound
would change the ultrasonic results, not just the wall.
- [ ] Tape up one taut paper panel a few feet long, ideally in a printed bracket.
- [ ] Run `python -m src.robot.sensors --selftest ultrasonic` facing it from 0.5 m, 1 m, and 2 m, square-on and at 30°. Readings must be steady.
- [ ] **Pass:** build the full perimeter in paper. **Fail:** use coroplast (`docs/bill-of-materials.md`, "Arena"); this exceeds the $300 cap, so record the overrun.

**Done when:** everything is ordered and printed, `verify_fit.py` passes, and the Pi answers over SSH.

---

## Phase 2: mechanical build

Follow the assembly order in `hardware/README.md`; it lists every screw by size.
- [ ] Assemble the chassis with the Hall-encoder motors (not the kit's plain motors), the rear wheels, and the front caster.
- [ ] Mark the 15 acrylic-plate holes (`hardware/README.md`, "Screws") through the printed parts and drill any the plate doesn't have (3.4 mm).
- [ ] Deck, belly frame and cradle onto the acrylic (steps 1-2), then the IMU, Pi 4 and L298N (steps 3-5), then the shim and rail (step 6).
- [ ] Slide the battery tray into the belly frame with the 18650 holder in it, and clip the holder's inline switch into the clip on the deck's rear-left corner.
- [ ] Slide the power bank into the cradle.
- [ ] Build the arena: tape the outline, stand the walls on the tape, tape a ruler flat in one corner.
- [ ] Place the 14 cones from `docs/procedure.md#the-course`, draw around each base, and tape the goal disc.
- [ ] Set up the camera with the whole course in frame; mark the tripod feet.

**Done when:** the robot rolls freely when pushed, nothing is loose, and the arena is taped and photographed (`docs/photos/`).

---

## Phase 3: wiring, calibration, measurement

### 3.1 Wire (detail: `docs/build-guide.md` §2–5, `docs/wiring.html`)
- [ ] Power: battery pack to the L298N `+12V`/`GND`; power bank to the Pi's USB-C; **all grounds joined**.
- [ ] Motors: each encoder motor's M+/M− to the L298N (`OUT1/2` left, `OUT3/4` right).
- [ ] Pi to L298N: ENA = GPIO12, IN1 = 5, IN2 = 6, IN3 = 13, IN4 = 19, ENB = GPIO18.
- [ ] Wheel encoders: left A/B to GPIO16/20, right A/B to GPIO21/26, VCC to **3V3** (at 5 V their outputs would put 5 V on the Pi's pins), GND.
- [ ] MPU-6050: SDA = GPIO2, SCL = GPIO3, 3V3, GND. Screwed flat to the deck under the Pi, chip up.
- [ ] HC-SR04 (through the slip ring): VCC = 5 V, TRIG = GPIO23, ECHO through the 1 kΩ / 2 kΩ divider to GPIO24, GND.
- [ ] Servo: signal = GPIO25, 5 V, GND. AS5600: SDA = GPIO2, SCL = GPIO3, 3V3, GND.
- [ ] LD19 to the Pi's UART: LiDAR TX to GPIO15, RX to GPIO14, 5 V, GND.

### 3.2 Bring up each subsystem
- [ ] `i2cdetect -y 1` shows **0x36** (AS5600) and **0x68** (MPU-6050).
- [ ] `python -m src.robot.sensors --selftest lidar`: a clear minimum toward a box 50 cm ahead.
- [ ] `python -m src.robot.sensors --selftest ultrasonic`: a clear minimum near 0°, refreshing about once a second.
- [ ] `python -m src.robot.calibrate`: work through every step and paste the printed constants into `odometry.py`, `motors.py`, `sensors.py`, and `hardware/params.py`.

### 3.3 Mount the sensors
- [ ] Build the ultrasonic module on the bench (`hardware/README.md`, assembly steps 7-12) and the LiDAR module (LD19 on its pedestal, 3 × M2.5 × 8).
- [ ] Fit a module: slide it onto the rail from the robot's right side until the latch clicks, then push the harness plug onto the dock. To remove it, unplug the harness, press the latch tip and slide it off.
- [ ] Measure: LiDAR scan plane and HC-SR04 axis both **95 ± 3 mm** above the floor.
- [ ] Weigh the robot with each module; adjust the nuts in the LiDAR module's ballast box until the two match within ±10 g. Record both masses.

### 3.4 Measure the build, and update the simulator to match
The simulator uses datasheet values or estimates wherever a part has not been
measured. Measure each item below and enter the result where shown, then re-run
`python hardware/verify_fit.py` and the simulator.

| Measure | How | Enter into |
|---|---|---|
| Acrylic plate height, thickness and outline; wheel diameter and track width; caster position and swivel radius; motor body extent | Ruler and calipers | the MEASURE values at the top of `hardware/cad/sensorbot.scad` (`plate_*`, `wheel_d`, `track`, `caster_x`, `caster_r`, `motor_*`) and the same values in `hardware/params.py` and `src/robot/footprint.py`; then `build_stl.py --plate-top <mm>` |
| LD19 optical-window height above its base | Calipers | `sensorbot.scad` `ld_optic_h` |
| Every other MEASURE value in `sensorbot.scad` (slip ring, servo horn, HC-SR04, AS5600 board, power bank, inline switch, Dupont housings) | Calipers | `sensorbot.scad`; re-render and re-run `verify_fit.py` before printing |
| Encoder counts per wheel turn, encoder and gyro directions | `python -m src.robot.calibrate odometry` | `odometry.py`, `params.py` `ENC_COUNTS_PER_WHEEL_REV` |
| Odometry distance error | Push the robot along a taped 2.00 m line five times; compare with the encoder distance | the `enc_scale` range in `sim/rl/env.py` |
| Gyro bias drift and noise | Log the gyro for 60 s with the robot still, after the startup calibration | `gyro_bias` and `gyro_noise` in `sim/rl/env.py` |
| Drive speed and trim | `python -m src.robot.calibrate motors` | `motors.py` |
| Turret speed | `python -m src.robot.calibrate spin` | `sensors.py`; `sonar_spin_hz` range in `sim/domain_randomization.py` |
| Ultrasonic beam width on a cone | Move a cone sideways across the beam at 0.5, 1, and 2 m; note the angle where it stops being detected | `sonar_half_angle_deg` range in `sim/domain_randomization.py` |
| Stray floor echoes | With the turret pointing along 4 m of empty floor, log 100 readings | If any return below 4 m appears, add a floor-echo term to the simulator |
| Wall echo reliability | The Phase 1.7 test, repeated on the finished walls | If readings drop out, add the measured dropout rate to the simulator |
| Control rate and scan latency | `python -m src.robot.policy_runner fake`, then a practice run | `ctrl_hz` and `control_latency_ms` ranges |
| Straight-line veer after trim | Drive the 1 m line five times; measure the sideways offset | `heading_bias_deg_per_s` range |

**Done when:** both sensors read correctly, heights are 95 ± 3 mm, masses match,
speed is repeatable to ±0.3 s over 1 m, and every measurement above is entered.

---

## Phase 4: simulate and record the prediction (laptop)

Detail: `docs/simulation.md`.
- [ ] `python sim/rl/eval.py --sensor lidar --course random --episodes 200` and the same with `--sensor ultrasonic`
- [ ] `python sim/rl/eval.py --sensor lidar --course hero --episodes 60` and the same with `--sensor ultrasonic` (reference)
- [ ] `python hardware/verify_fit.py`: every check passes
- [ ] `python analysis/analyze.py sim/results/rl_eval.csv`: record the results in the lab notebook as the pre-registered prediction, **before any real runs**
- [ ] On the Pi: `python -m src.robot.policy_runner fake` reports about 50 Hz
- [ ] (Optional) Gazebo cross-check: `docs/simulation.md`, "Gazebo cross-check". Its controller node must be updated first.

**Done when:** the prediction is in the lab notebook and the Pi holds about 50 Hz.

---

## Phase 5: pilot and freeze

- [ ] 5 pilot runs per sensor on the real course, with no code changes needed
- [ ] Re-check speed and mass after a sensor swap
- [ ] Two people score 3 pilot videos independently; clearances agree within 2 cm
- [ ] Every box in the pilot gate at the end of `docs/procedure.md` is checked
- [ ] `git commit -am "Freeze for data collection" && git tag pilot-frozen`
- [ ] From here on, do not change `perception.py`, `localize.py`, `navigator.py`, or `avoidance.py`. Any change means restarting data collection.
- [ ] Print the run-order table from `docs/procedure.md`

---

## Phase 6: data collection (60 runs)

Follow the per-run checklist in `docs/procedure.md` every time.
- [ ] Sessions 1–6, 10 runs each, alternating sensors as in the run-order table
- [ ] After each session: copy `data/runs.csv` and the videos off the Pi and back them up in two places
- [ ] Rename videos to `run_<id>.mp4` with no sensor in the name; keep the sensor key in a separate file, unopened until scoring is finished

**Done when:** `data/runs.csv` has 60 rows (30 per sensor), all videos are backed up, and every battery reading was in band.

---

## Phase 7: analysis and write-up

### 7.1 Score, blind
- [ ] For every video, fill `collision`, `min_clearance_cm`, and `reaction_dist_cm` in `data/runs.csv` without knowing the sensor
- [ ] Only then join the sensor key and fill the `sensor` column

### 7.2 Analyse
- [ ] `pip install -r analysis/requirements.txt`, then `python analysis/analyze.py data/runs.csv`; this writes `analysis/summary.md` and `analysis/figures/`
- [ ] Compare the real results with the Phase 4 prediction; identify the modelled factor that best explains any difference

### 7.3 Write up
- [ ] Results and discussion, stating every limitation: 30 runs per group, one course, one unit of each sensor, the turret's slower scan
- [ ] Include `analysis/figures/collision_rate.png` and `clearance.png`
- [ ] Keep `data/runs.csv` and `analysis/summary.md` with the write-up

---

## Final acceptance

- [ ] `hardware/verify_fit.py` passes and the printed parts fit
- [ ] The robot completes the course on both sensors; the code is tagged `pilot-frozen`
- [ ] Sensor heights measured at 95 ± 3 mm; build masses within ±10 g
- [ ] `data/runs.csv` has 60 real rows; every battery reading 7.2–8.0 V
- [ ] Videos scored blind, then labelled
- [ ] `analysis/analyze.py` produces both charts and `summary.md`
- [ ] Write-up complete, with every limitation stated
- [ ] Total spend logged in `docs/bill-of-materials.md` and at most $300

---

## Troubleshooting

| Symptom | Check |
|---|---|
| `verify_fit.py` fails after editing `params.py` | The failing check's detail line; usually a footprint or height value |
| The Pi resets when the motors run | Grounds not joined, or the Pi not on its own power bank (`docs/build-guide.md` §2) |
| HC-SR04 reads 0 or erratic values | ECHO divider wiring and GPIO24; the TRIG pin; 5 V supply to the sensor |
| LiDAR self-test shows nothing | UART not enabled or `dtoverlay=disable-bt` missing; LiDAR TX to GPIO15 |
| Odometry reads near-zero forward speed | Encoder direction signs: re-run `python -m src.robot.calibrate odometry` |
| The robot curves when driving straight | Trim in `motors.py`, via `python -m src.robot.calibrate motors` |
| `analyze.py` reports no real data | The template rows are session 0; add real rows |

---

## Glossary

| Term | Meaning |
|------|---------|
| Pi | The Raspberry Pi 4, the small computer on the robot that runs the code. |
| SSH | A way to type commands on the Pi from your laptop over Wi-Fi. `ssh` and `scp` (copy a file) are built into Windows. |
| Terminal / PowerShell | The text window where you type commands. |
| Virtual environment (venv) | A private folder of Python packages for this project, so it does not disturb the rest of your computer. |
| LiDAR | A sensor that measures distance with a spinning laser. Here, the LDROBOT LD19. |
| Ultrasonic (HC-SR04) | A sensor that measures distance with sound. Here it is turned by a small motor to look all around. |
| GPIO / BCM | The numbered pins on the Pi. "GPIO12" and "BCM 12" mean the same pin. |
| UART | A serial connection. The LiDAR sends its data to the Pi over one. |
| I2C | A two-wire connection shared by two small sensors, the AS5600 and the MPU-6050. |
| AS5600 | A sensor that reads the angle of the turning ultrasonic head. |
| MPU-6050 (IMU) | A sensor that measures how fast the robot is turning. |
| Wheel encoder | A sensor on each motor that counts wheel turns. |
| L298N | The board that drives the two motors. |
| Slip ring | A connector that lets wires pass into a part that spins. |
| Dovetail | A sliding joint. The sensor modules slide onto the front mount on one. |
| Captive nut | A nut held in a slot in the printed part so you can tighten the screw without holding it. |
| MEASURE value | A dimension in the CAD file that depends on your exact parts. You measure it and enter it before printing. |
| Pre-registration | Writing down the prediction and the analysis plan before the real runs, so you cannot adjust them afterwards. |
| Trixie | The name of Debian 13, the version of Linux the Pi runs. |
| Hotspot / `Robot-Fallback` | A Wi-Fi network the Pi creates itself when it cannot join yours, so you can still reach it. |

---

## Troubleshooting (setup)

| Symptom | Fix |
|---------|-----|
| `running scripts is disabled on this system` | `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, answer `Y`, try again. |
| `python` or `git` is not recognised | Install it with `winget` (step 0.2), then open a new PowerShell window. |
| `ssh` is not recognised | Settings, Apps, Optional features, add **OpenSSH Client**. |
| `ping robot.local` finds nothing | Wait two more minutes. Make sure the laptop is on the same Wi-Fi as the Pi. If it still fails, look for the Pi in your router's device list and use its address instead of `robot.local`. |
| `Host key verification failed` after re-flashing the card | `ssh-keygen -R robot.local`, then connect again. |
| `No module named 'trimesh'` (or similar) | The virtual environment is not active. Activate it and install again. |
| `OpenSCAD not found` | Install OpenSCAD 2025 or later and set `$env:OPENSCAD` (step 0.2). |
