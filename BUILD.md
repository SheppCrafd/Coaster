# Build checklist

From parts order to finished experiment. Each box is one action; work the phases
in order, since each one gates the next. Where a step needs detail, it points to
the document that has it.

Three machines are involved:

- **Laptop** (Windows): CAD and simulation, analysis, the Pi imager, the slicer.
- **Ubuntu** (native, dual-boot): only for the optional Gazebo cross-check.
- **Pi**: the Raspberry Pi 4 on the robot.

---

## Phase 0: preparation

### 0.1 Read
- [ ] `README.md`
- [ ] `docs/experiment-design.md`: what is being tested and why one variable is enough
- [ ] `docs/bill-of-materials.md`: what to buy
- [ ] `docs/safety.md`: laser class, lithium-ion cells, moving robot

### 0.2 Software (laptop)
- [ ] Python 3 and Git (`python --version`, `git --version`)
- [ ] `pip install trimesh manifold3d numpy-stl usd-core`
- [ ] Simulator environment: `python -m venv .venv-rl`, activate it, then `pip install -r sim/rl/requirements-rl.txt`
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

**Done when:** `python -c "import trimesh"` runs without error.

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

### 1.3 Generate and check the parts (laptop)
- [ ] `python hardware/generate.py` builds all 10 parts without error
- [ ] `python hardware/verify_fit.py`: **every check passes**. If not, stop and fix `hardware/params.py`.
- [ ] `python sim/gen_urdf.py` prints "XML OK"; `python sim/gen_usd.py` prints "USD opens clean"

### 1.4 Print
Settings and orientations per part: `hardware/README.md`. PLA or PETG, 0.2 mm layers, at least 3 walls, at least 25% infill.
- [ ] Robot parts: `deck`, `lidar_mast`, `sonar_turret_base`, `sonar_turret_rotor`, `sonar_rotor_cap`, `sonar_encoder_post`, `battery_clip`, `imu_bracket`. All print without supports **except `sonar_encoder_post`**, which needs tree supports under its arm.
- [ ] `cone` × 14 and `wall_corner_bracket` × 4. Before printing the brackets, set `WALL_BRACKET_SLOT_GAP` in `hardware/params.py` to your paper's thickness plus clearance.
- [ ] Test-fit an M3 screw in a `deck` hole and M2.5 screws in the `lidar_mast` holes; ream lightly if tight.

### 1.5 Raspberry Pi first boot (while parts ship)
Detail: `docs/build-guide.md` §1.
- [ ] Imager: Raspberry Pi OS Lite (64-bit), hostname `robot`, SSH on, Wi-Fi and locale set
- [ ] `ssh pi@robot.local`, then `sudo apt update && sudo apt full-upgrade -y && sudo apt install -y python3-pip python3-venv git pigpio`
- [ ] Enable the UART for the LiDAR: `sudo raspi-config nointeractive do_serial_hw 0 && sudo raspi-config nointeractive do_serial_cons 1`, add `dtoverlay=disable-bt` to `/boot/firmware/config.txt`, reboot. Without the overlay, `/dev/serial0` on a Pi 4 is the mini UART, whose baud rate follows the CPU clock and corrupts the LD19's 230400-baud stream.
- [ ] Enable I²C: `sudo raspi-config nointeractive do_i2c 0`; add the user to the serial group: `sudo usermod -aG dialout $USER`
- [ ] Copy the repo to the Pi, create a virtual environment, `pip install -r src/robot/requirements-pi.txt`
- [ ] `sudo systemctl enable --now pigpiod` (the wheel encoders use it)

### 1.6 Arena supplies
Spec: `docs/course.md`.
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

- [ ] Assemble the chassis with the Hall-encoder motors (not the kit's plain motors), the rear wheels, and the front caster.
- [ ] Mount the `deck` with M3 screws through its slots into the chassis plate.
- [ ] Mount the `battery_clip` under the chassis, drop in the 18650 holder, and zip-tie it.
- [ ] Mount the L298N under the chassis beside the battery (M3).
- [ ] Mount the Pi on the `deck`'s printed bosses (4 × M2.5).
- [ ] Put the kill switch in the battery pack's positive lead.
- [ ] Build the arena: tape the outline, stand the walls on the tape, tape a ruler flat in one corner.
- [ ] Place the 14 cones from `docs/course.md`, draw around each base, and tape the goal disc.
- [ ] Set up the camera with the whole course in frame; mark the tripod feet.

**Done when:** the robot rolls freely when pushed, nothing is loose, and the arena is taped and photographed (`docs/photos/`).

---

## Phase 3: wiring, calibration, measurement

### 3.1 Wire (detail: `docs/build-guide.md` §2–5, `docs/wiring.html`)
- [ ] Power: battery pack to the L298N `+12V`/`GND`; power bank to the Pi's USB-C; **all grounds joined**.
- [ ] Motors: each encoder motor's M+/M− to the L298N (`OUT1/2` left, `OUT3/4` right).
- [ ] Pi to L298N: ENA = GPIO12, IN1 = 5, IN2 = 6, IN3 = 13, IN4 = 19, ENB = GPIO18.
- [ ] Wheel encoders: left A/B to GPIO16/20, right A/B to GPIO21/26, VCC to **3V3** (at 5 V their outputs would put 5 V on the Pi's pins), GND.
- [ ] MPU-6050: SDA = GPIO2, SCL = GPIO3, 3V3, GND. Mounted on `imu_bracket`.
- [ ] HC-SR04 (through the slip ring): VCC = 5 V, TRIG = GPIO23, ECHO through the 1 kΩ / 2 kΩ divider to GPIO24, GND.
- [ ] Servo: signal = GPIO25, 5 V, GND. AS5600: SDA = GPIO2, SCL = GPIO3, 3V3, GND.
- [ ] LD19 to the Pi's UART: LiDAR TX to GPIO15, RX to GPIO14, 5 V, GND.

### 3.2 Bring up each subsystem
- [ ] `i2cdetect -y 1` shows **0x36** (AS5600) and **0x68** (MPU-6050).
- [ ] `python -m src.robot.sensors --selftest lidar`: a clear minimum toward a box 50 cm ahead.
- [ ] `python -m src.robot.sensors --selftest ultrasonic`: a clear minimum near 0°, refreshing about once a second.
- [ ] `python -m src.robot.calibrate`: work through every step and paste the printed constants into `odometry.py`, `motors.py`, `sensors.py`, and `hardware/params.py`.

### 3.3 Mount the sensors
- [ ] LD19 on `lidar_mast` (3 × M2.5); slide the mast onto the deck's dovetail from the side; one M3 retention screw.
- [ ] Turret: servo into `sonar_turret_base`; `sonar_turret_rotor` onto the horn and slip ring; magnet glued into the crown. Lay the HC-SR04 and its four wires into the rotor's cradle, then fit `sonar_rotor_cap` over the alignment pegs (glue or two small screws). `sonar_encoder_post` holds the AS5600 about 1.5 mm above the magnet. Slide the turret onto the same dovetail; one M3 retention screw.
- [ ] Measure: LiDAR scan plane and HC-SR04 axis both **95 ± 3 mm** above the floor.
- [ ] Weigh both configurations; add coins to the ballast tray until they match within ±10 g. Record both masses.

### 3.4 Measure the build, and update the simulator to match
The simulator uses datasheet values or estimates wherever a part has not been
measured. Measure each item below and enter the result where shown, then re-run
`python hardware/verify_fit.py` and the simulator.

| Measure | How | Enter into |
|---|---|---|
| Chassis plate height, wheel diameter, track width, caster position and diameter | Ruler and calipers | `hardware/params.py` (`CHASSIS_TOP_Z`, `WHEEL_DIAMETER`, `TRACK_WIDTH`, `CASTER_X`, `CASTER_BALL_D`) and the matching values in `src/robot/footprint.py` |
| LD19 optical-window height above its base | Calipers | `params.py` `LIDAR_BASE_TO_SCANPLANE` |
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
