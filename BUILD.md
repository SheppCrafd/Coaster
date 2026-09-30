# BUILD.md — from an empty repo to a finished project

Every box is one action. Do them in order. When a box points to another file,
that file has the detail; this one is the spine. Check the boxes off as you go.

- **Windows laptop** — runs the CAD/URDF generators, the analysis, the Raspberry
  Pi flasher, and the slicer.
- **Ubuntu** — the native dual-boot (not WSL2). Runs Gazebo + ROS 2.
- **Pi** — the Raspberry Pi on the robot.

Legend: 🖥️ Windows · 🐧 Ubuntu · 🍓 Pi · 🔩 hands-on · 📄 read

---

## Phase 0 — before you touch anything  (½ day)

### 0.1 Read
- [ ] 📄 `README.md` (the map)
- [ ] 📄 `docs/experiment-design.md` (what you're proving and why one variable is enough)
- [ ] 📄 `docs/bill-of-materials.md` (what you're buying)
- [ ] 📄 `docs/safety.md` (laser class, Li-ion, moving robot)

### 0.2 Software you need
- [ ] 🖥️ Python 3 — already on the laptop. Check: `python --version`
- [ ] 🖥️ Git — already on the laptop. Check: `git --version`
- [ ] 🖥️ `pip install trimesh manifold3d numpy-stl usd-core`
- [ ] 🖥️ Sim deps (own venv): `python -m venv .venv-rl && .venv-rl\Scripts\activate && pip install -r sim/rl/requirements-rl.txt`
- [ ] 🖥️ A slicer for your 3D printer (PrusaSlicer / OrcaSlicer / Bambu Studio / Cura)
- [ ] 🖥️ **Raspberry Pi Imager** (raspberrypi.com/software)
- [ ] 🖥️ A phone **light-meter app** (pick one, write its name in your lab notebook)
- [ ] 🐧 Confirm the dual-boot Ubuntu version: boot it, `cat /etc/os-release`
      → 24.04 = ROS 2 Jazzy · 22.04 = ROS 2 Humble (both use Gazebo **Harmonic**)
- [ ] 🐧 If `conda`/Anaconda is installed: `conda config --set auto_activate_base false`,
      then open a fresh terminal (it fights `rclpy`)

### 0.3 Tools (borrow / already have)
- [ ] 🔩 Small Phillips + hex drivers, wire strippers, side cutters
- [ ] 🔩 Multimeter (or the battery's own voltage readout)
- [ ] 🔩 Kitchen scale (grams) — for matching robot mass between builds
- [ ] 🔩 Soldering iron — needed for the GY-521 / AS5600 headers and the HC-SR04-to-slip-ring joints
- [ ] 🔩 Phone + tripod (or a stack of books) for the overhead video
- [ ] 🔩 Painter's tape, a 30 cm ruler, a permanent marker

### 0.4 Sequence the work
- [ ] Work the phases in order; each one gates the next.
- [ ] **If time is short, cut in this order:** (1) skip the Gazebo cross-check
      (Phase 4A); (2) drop to 20 runs per sensor (40 total), and note the lower
      power in the write-up; (3) drop to 15 per sensor (30 total) — the floor for
      a believable result. **Never cut:** the single fixed cone course, the pilot
      gate, blind scoring, the battery-voltage and mass controls, or the code
      freeze.

**Phase 0 done when:** you can run `python --version`, `git --version`, and
`python -c "import trimesh"` with no error, and you know your Ubuntu version.

---

## Phase 1 — design lock · orders · computer setup · start printing

### 1.1 Lock the design
- [ ] Open your lab notebook, fill in the first entry: final question, hypothesis (H1/H2), H0.
- [ ] Confirm the **single fixed cone course** (`docs/course.md` — 14 cones, fixed goal disc, never moved).

### 1.2 Order parts — **LiDAR FIRST** (longest shipping)
Use the buy links in `docs/bill-of-materials.md`.
- [ ] LDROBOT **LD19 / D300** 360° LiDAR  ← order today
- [ ] Raspberry Pi 4 Model B 1 GB (PiShop) + 16 GB microSD
- [ ] 2WD chassis kit (plate + wheels + front caster) · **2× 1:48 TT motors with Hall AB encoders** (the kit's own motors go unused) · L298N · HC-SR04 · FS90R continuous servo · AS5600 encoder + magnet · 6-wire slip ring · **MPU-6050 / GY-521 IMU**
- [ ] USB-C power bank (5 V / 3 A) · 2× protected button-top 18650 (IMR Batteries) · 2× 18650 series holder · 18650 charger
- [ ] Breadboard + resistor kit (need 1 kΩ + 2 kΩ) · Dupont jumpers with M-F and F-F
- [ ] Zip ties · M2 / M2.5 / M3 screw + nut assortment
- [ ] Start the **spend log** table in `docs/bill-of-materials.md` as receipts arrive
- [ ] Keep every receipt in `docs/receipts/`

### 1.3 🖥️ laptop dev environment
- [ ] `cd` into the repo. `python hardware/generate.py` → prints 10 parts, no errors
- [ ] `python hardware/verify_fit.py` → **all checks pass** (else stop, fix params)
- [ ] `python sim/gen_urdf.py` → "XML OK"
- [ ] `python sim/gen_usd.py` → "USD opens clean"
- [ ] `python sim/domain_randomization.py --schema` → prints the domain-randomisation factor table

### 1.4 🔩 Print the parts
- [ ] Load `hardware/stl/*.stl` into the slicer. PLA or PETG, 0.2 mm, ≥3 walls, ≥25 % infill. **Every part is support-free EXCEPT `sonar_encoder_post`** — its arm has to reach out over the spinning rotor with nothing permanent below it; enable supports (tree/organic, not "on build plate only") for that one part. See `hardware/README.md` for the full per-part settings + orientations.
- [ ] Print: `deck`, `lidar_mast`, `sonar_turret_base`, `sonar_turret_rotor`, `sonar_rotor_cap`, `sonar_encoder_post`, `battery_clip`, `imu_bracket` (~126 g of filament; see `hardware/FIT_REPORT.md` for per-part mass)
- [ ] Print `wall_corner_bracket` **x4** (one per course corner, arena accessory -- see `docs/bill-of-materials.md` "Arena -- walls") -- re-check `WALL_BRACKET_SLOT_GAP` in `hardware/params.py` against your actual paper's thickness before printing all 4
- [ ] Test-fit an M3 bolt in a `deck` hole; test-fit an M2.5 in `lidar_mast`'s 3 holes. Ream lightly if tight.

### 1.5 🍓 Raspberry Pi — flash + first boot  (do while parts ship)
Follow `docs/build-guide.md` §1.
- [ ] Raspberry Pi Imager → **Raspberry Pi OS Lite (64-bit)** → set hostname `robot`, enable SSH, set Wi-Fi + locale
- [ ] Boot the Pi, `ssh pi@robot.local` from the laptop
- [ ] `sudo apt update && sudo apt full-upgrade -y`
- [ ] `sudo apt install -y python3-pip python3-venv git`
- [ ] Enable UART: `sudo raspi-config nointeractive do_serial_hw 0 && sudo raspi-config nointeractive do_serial_cons 1 && sudo reboot`
- [ ] Copy the repo to the Pi (`scp -r` or `git clone`), then `cd ~/robot && python3 -m venv .venv && source .venv/bin/activate && pip install pyserial gpiozero lgpio`

### 1.6 🐧 Ubuntu — ROS 2 + Gazebo Harmonic
Follow `docs/simulation.md` "Step 1". In short:
- [ ] Add the OSRF apt repo, `sudo apt install -y gz-harmonic`
- [ ] Add the ROS 2 apt repo (docs.ros.org), then:
      24.04 → `sudo apt install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz`
      22.04 → `sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-ros-gzharmonic`
- [ ] `gz sim --version` and `ros2 --help` both work

### 1.7 🔩 Collect the course + arena supplies
Per `docs/course.md` (`python sim/render_course_map.py --hero` prints the tape-measure spec).
- [ ] **~240 sq ft** of flat matte indoor floor, 20 × 12 ft clear (not carpet)
- [ ] **14 identical traffic cones** (9 in / ~4 in base — printed, see `hardware/cones/README.md`)
- [ ] Lots of painter's tape, a permanent marker, a 30 cm ruler, a long tape measure
- [ ] A roll of paper you already own (kraft/butcher or similar) for the arena walls —
      **$0 route, the one that keeps the whole build under $300** (`docs/bill-of-materials.md`
      "Arena — walls"). Coroplast (~$93-128) is the tested fallback if the test below fails.

### 1.7b 🔩🍓 **REQUIRED before building the full 64 ft wall run:** validate paper's
ultrasonic reflectivity
Skipping this risks discovering — after building the whole arena — that the
sonar arm of the experiment is reading a wall that absorbs sound instead of
reflecting it, which wouldn't just be a wall problem: it would bias the
actual lidar-vs-ultrasonic comparison this whole project exists to make.
- [ ] Tape up ONE paper panel (a few feet, held taut, one bracket if you have
      it printed already)
- [ ] `python -m src.robot.sensors --selftest ultrasonic` facing the panel —
      confirm a solid, consistent reading (not flaky/absorbed). LiDAR needs
      no test here (IR reflects fine off paper).
- [ ] **Pass → build all 64 ft in paper, $0.** **Fail → order coroplast**
      (`docs/bill-of-materials.md` "Fallback — coroplast"), budget goes to
      ~$341.

**Phase 1 done when:** all parts ordered, 10 parts printed (incl. 4x `wall_corner_bracket`), `verify_fit.py` passes,
Pi answers SSH, `gz sim --version` works on Ubuntu.

---

## Phase 2 — mechanical build

- [ ] 🔩 Assemble the 2WD chassis (2 motors, 2 rear wheels, front caster, plate) per its own instructions
- [ ] 🔩 If motor wires aren't attached: solder ~20 cm leads to each motor
- [ ] 🔩 Mount the `deck` on the chassis: 4 bolts through the obround slots + 2 strips of VHB tape
- [ ] 🔩 Mount the `battery_clip` under the chassis, 18650 holder in it, zip-tie it down
- [ ] 🔩 Mount the L298N under the chassis next to the battery (its 4 holes, M3 or hot glue)
- [ ] 🔩 Fit the Pi onto the `deck`'s printed standoffs (4× M2.5)
- [ ] 🔩 Add the kill switch in the 18650 pack's **+** lead
- [ ] 🔩 Build the arena: tape the 20 × 12 ft outline, tape a ruler flat in one corner for the camera
- [ ] 🔩 Set the overhead camera so the whole course is in frame; mark the tripod feet
- [ ] 🔩 Build the cone course from `docs/course.md`: place all **14 cones**, **draw around each base** on tape, tape the **goal disc** at the far end

**Phase 2 done when:** the robot rolls (push it by hand), nothing rattles loose,
the arena + course are taped down and photographed (`docs/photos/`).

---

## Phase 3 — wiring · software · sensors working

### 3.1 🔩 Wire it (follow `docs/build-guide.md` §2–5)
- [ ] Power: 18650 pack → L298N `+12V/GND`; USB power bank → Pi 4 USB-C; **all grounds tied together**
- [ ] Motors: left → `OUT1/2`, right → `OUT3/4` (front caster is free-rolling)
- [ ] Pi ↔ L298N: ENA=GPIO12, IN1=5, IN2=6, IN3=13, IN4=19, ENB=GPIO18, GND shared
- [ ] HC-SR04: VCC=5V, TRIG=GPIO23, **ECHO through the 1 kΩ/2 kΩ divider** → GPIO24, GND
- [ ] CR servo: signal=GPIO25, +=5V, −=GND.  AS5600: SDA=GPIO2, SCL=GPIO3, 3V3, GND (enable I2C; `i2cdetect -y 1` -> 0x36).  HC-SR04 4 wires via the slip ring
- [ ] **MPU-6050 IMU** (Change 35): SDA=GPIO2, SCL=GPIO3, 3V3, GND — same bus, `i2cdetect -y 1` also shows **0x68**. Mount on `imu_bracket`, rigid, near the axle.
- [ ] **Wheel encoders** (Change 35): left C1/C2 → GPIO16/20, right C1/C2 → GPIO21/26, encoder **3V3**/GND (not 5 V — at 5 V the A/B outputs would drive 5 V into the Pi's GPIO); motor M± from the same PH2.0 tail → L298N `OUT`. `pigpiod` must be running (`sudo systemctl enable --now pigpiod`).
- [ ] LiDAR: ribbon → GPIO UART direct (kept on the UART so `LIDAR_PORT` stays `/dev/serial0`): TX→GPIO15, RX→GPIO14, 5V, GND

### 3.2 🍓 Bring up each subsystem
- [ ] `pip install -r src/robot/requirements-pi.txt`; `sudo raspi-config nointeractive do_i2c 0`; `sudo usermod -aG dialout $USER`; re-login
- [ ] `i2cdetect -y 1` shows **0x36** (AS5600); `ls /dev/serial0` shows the LiDAR UART
- [ ] **`python -m src.robot.calibrate`** — walk the 4 steps; paste the printed constants into `motors.py` (`DRIVE_SPEED`, trims) and `sensors.py` (`LIDAR_FORWARD_OFFSET_DEG`, `SONAR_SPIN_VALUE`, `SONAR_SPIN_SIGN`, `SONAR_FORWARD_OFFSET_DEG`)
- [ ] `python -m src.robot.sensors --selftest lidar` — clear minimum toward a box 50 cm ahead
- [ ] `python -m src.robot.sensors --selftest ultrasonic` — clear minimum near 0°, refreshing ~1/s as the turret spins
- [ ] **IMU + encoders (Change 35 / 41):** `i2cdetect -y 1` also shows **0x68**;
      with the robot still, run the odometry self-check
      (`python -m src.robot.odometry --selftest`) — the startup calibration should
      null the gyro bias, and pushing the robot 1.00 m by hand should read
      1.00 ± 0.02 m. **Measure the real gyro in-run bias and the wheel radius**
      (roll the robot a taped 2.00 m, read the encoder distance) and update
      `sim/rl/env.py`'s `gyro_bias` / `enc_scale` to the measured values — they
      currently hold datasheet estimates (`docs/algorithm.md` Phase 2 note).

### 3.3 🔩 Mount the sensors
- [ ] Bolt the LD19 to `lidar_mast` (3× M2.5), slide the mast onto the deck's dovetail front mount (from the side), 1× M3 retention screw through the centre
- [ ] Assemble the sonar turret: CR servo in `sonar_turret_base`, `sonar_turret_rotor` on the horn + slip ring, magnet in the crown. **The rotor's sensor head prints as two pieces** — drop the HC-SR04 module (+ its 4 wires, routed down toward the hub) into the open-topped cradle in the rotor arm, seat the board and header, then glue (or 2 small screws) `sonar_rotor_cap` on top, aligning its two pilot holes over the cradle's alignment pegs. `sonar_encoder_post` holds the AS5600 ~1.5 mm above the crown. Slide the assembled turret onto the **same** dovetail mount, 1× M3 retention screw
- [ ] 🔩 **Measure with a ruler:** LiDAR scan plane and HC-SR04 axis are both **95 ± 3 mm** off the floor
- [ ] Weigh the robot in each config; add coins to the `battery_clip`/deck tray so the two masses match within ±10 g. Record both in your lab notebook.

### 3.4 🍓 Tune + dry-run
- [ ] `python -m src.robot.avoidance` on the laptop (FakeSensor) — `decide()` sanity
- [ ] Drive the full course with each sensor; tune only `STOP_CM` / `PIVOT_MS` (in `avoidance.py`) and the trims until both configs *usually* clear it
- [ ] `run_trial.py` prints the mean **scan latency** each run — record both in your lab notebook

**Phase 3 done when:** the robot drives the course autonomously on **both**
sensors, sensor heights are 95 ± 3 mm, masses match, speed is repeatable to ±0.3 s/m.

---

## Phase 4 — simulation (Gazebo Harmonic + ROS 2) + RL training

### 4A — Gazebo transfer sim  _(optional cross-check, future work)_
The headline numbers come from the 2-D trainer sim in 4B, so this step is not
required. `avoider_node.py` still targets the retired ONNX policy and needs
rework before it can drive the current classical controller. Run it on the
**native Ubuntu**; full detail in `docs/simulation.md`.
- [ ] 🖥️ `python sim/gen_urdf.py` (regenerate after any `params.py` change), copy the repo to Ubuntu (or share it)
- [ ] 🐧 `source /opt/ros/$ROS_DISTRO/setup.bash`
- [ ] 🐧 `cd sim/ros2_ws && colcon build --packages-select lekiwi_sim && source install/setup.bash`
- [ ] 🐧 `export LEKIWI_REPO=<repo path>`
- [ ] 🐧 First run **with GUI** to shake out device/plugin names (look for `# VERIFY ON UBUNTU` spots):
      `ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=3`
- [ ] 🐧 Fix any topic/service mismatch; confirm `ros2 topic echo /scan` and `/odom` have data
- [ ] 🐧 Batch, headless, both sensors:
      `ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 gz_extra:='-s --headless-rendering '`
      `ros2 launch lekiwi_sim arena.launch.py sensor:=ultrasonic episodes:=200 gz_extra:='-s --headless-rendering '`
- [ ] 🐧 Baseline: same two commands with `episodes:=50 pinned:=true`
- [ ] 🐧 `python3 analysis/analyze.py sim/results/sim_runs.csv` → this is your **pre-registered prediction**. Paste the numbers into your lab notebook **before** collecting real data.

### 4B — controller: evaluate the classical pipeline in sim  (🖥️ laptop, CPU only — `docs/algorithm.md`, `docs/how-it-works.md`, `docs/iteration-history.md`)

> The controller is **fully classical — no neural network, no training step**.
> A geometric classifier separates wall from cone; a startup scan-match against
> the known room + known 14-cone map resolves pose, including the 180°
> front/back sign (the known cone layout isn't symmetric, so it breaks that tie
> directly); a continuous scan-match removes drift; A* (replanned every step
> against the live cone list) + pure-pursuit drives. End-to-end learned driving
> was tried for weeks and abandoned (0–5%); a later attempt to resolve the 180°
> sign via a driven test-move was tried and proved mathematically impossible.
> Full story: `docs/iteration-history.md`.

- [ ] 🖥️ `.venv-rl\Scripts\activate` (deps from Phase 0.2)
- [ ] 🖥️ Smoke test: `python sim/rl/eval.py --sensor lidar --course hero --episodes 3` finishes, writes `sim/results/rl_eval.csv`
- [ ] 🖥️ Evaluate both sensors on the built course:
      `python sim/rl/eval.py --sensor lidar      --course hero --episodes 60`
      `python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60`
      Expect: **100% both sensors** — a deterministic planner against a
      correctly-classified, fully-known obstacle set should reach it; anything
      short of that is a real bug, not noise.
- [ ] 🖥️ (Optional) Evaluate the deploy distribution — placed anywhere, any
      rotation: `python sim/rl/eval.py --sensor lidar --course random --episodes 200`
      (and `ultrasonic`). `--course heldout` (a *different* cone layout) is a
      generalization stress test, **not** a deploy condition.
- [ ] 🖥️ `python hardware/verify_fit.py` (all checks pass)
- [ ] 🖥️ `python analysis/analyze.py sim/results/rl_eval.csv` → the **prediction**; paste into your lab notebook before real runs
- [ ] 🍓 Copy the repo (or just `src/`) to the Pi — no model file to copy, the pipeline is plain code
- [ ] 🍓 Dry-run on the robot: `python -m src.robot.policy_runner lidar --session 0 --run 00` — confirm it prints ~50 Hz and drives smoothly

**Phase 4 done when:** `sim/results/rl_eval.csv` gives the pre-registered
prediction (`hero` clear-rate, both sensors, expect 100%) **and** the bench
check runs on the Pi at ~50 Hz. _(The Gazebo `sim_runs.csv` in 4A is optional /
future work.)_

---

## Phase 5 — pilot + FREEZE

- [ ] 🔩 5 pilot runs per sensor on the real course — no code changes needed to finish a run
- [ ] Re-check speed and mass parity after a sensor swap
- [ ] Two people score 3 pilot videos independently; clearances agree within 2 cm
- [ ] Pass every box in the **pilot gate** (`docs/procedure.md` bottom)
- [ ] `git add -A && git commit -m "pilot frozen" && git tag pilot-frozen`
- [ ] **Do not touch `src/robot/avoidance.py` again.** Any change → restart data collection.
- [ ] Print the 6-session run-order table from `procedure.md`

**Phase 5 done when:** the tag `pilot-frozen` exists and the pilot gate is 100 % checked.

---

## Phase 6 — data collection — 60 runs

Follow the **per-run checklist** in `docs/procedure.md` exactly, every run.
- [ ] Session 1 — 10 runs (5 LiDAR + 5 ultrasonic, alternating)
- [ ] Session 2 — 10 runs
- [ ] Session 3 — 10 runs
- [ ] Session 4 — 10 runs
- [ ] Session 5 — 10 runs
- [ ] Session 6 — 10 runs
- Each run: cone check → battery 7.2–8.0 V → correct sensor for this slot → mass check → speed check (1st of session) → **plop the robot anywhere in the arena, any rotation** (deploy is blind — no marked spawn point needed) → **start video, say the run ID** → `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN` → stop at goal-hold (10 s) / cone / off-course / 65 s timeout → answer the prompts → reset
- [ ] After every session: copy `data/runs.csv` + the videos off the Pi, **back up twice**
- [ ] Rename the videos to `run_<id>.mp4` (no sensor in the name); keep the sensor↔id key in a file you don't open yet

**Phase 6 done when:** 60 rows in `data/runs.csv` (30 lidar + 30 ultrasonic), 60
videos backed up, all battery voltages in band.

---

## Phase 7 — analysis + write-up

### 7.1 Score (blind)
- [ ] For every `run_<id>.mp4`: fill `collision`, `min_clearance_cm`, `reaction_dist_cm` in `data/runs.csv` — **without** knowing which sensor it was
- [ ] Only after all 60 are scored: join the sensor↔id key, fill the `sensor` column

### 7.2 Analyse
- [ ] 🖥️ `cd analysis && python -m venv .venv && .venv\Scripts\activate && pip install -r requirements.txt`
- [ ] `python analyze.py ../data/runs.csv` → reads `summary.md` + `figures/*.png`
- [ ] Compare real vs. sim: put the real numbers next to the Phase 4 prediction and the pinned baseline. Name the one randomised factor that most closes the gap.

### 7.3 Write-up
- [ ] Results + discussion. State **every** limitation (30/group power, one course, one unit each, the turret spins slower than the LiDAR).
- [ ] Charts for the write-up: `analysis/figures/collision_rate.png`, `clearance.png`.
- [ ] Keep `data/runs.csv` and `analysis/summary.md` alongside the write-up as the underlying data.

**Phase 7 done when:** the write-up is complete and `summary.md` holds real numbers.

---

## Final acceptance checklist (the project is "done" when ALL are true)

- [ ] `hardware/verify_fit.py` → all checks pass, and the printed parts physically fit
- [ ] Robot drives the fixed course autonomously on both sensors, code frozen (`git tag pilot-frozen`)
- [ ] LiDAR scan plane and HC-SR04 axis measured at 95 ± 3 mm; build masses within ±10 g
- [ ] `data/runs.csv` has 60 real rows; every battery voltage 7.2–8.0 V
- [ ] Videos scored blind, then labelled
- [ ] `analysis/analyze.py` runs clean and produces the two charts + `summary.md`
- [ ] _(optional, future work)_ Gazebo produced a prediction recorded **before** the real runs
- [ ] Write-up complete; every limitation stated honestly
- [ ] Total spend logged in `bill-of-materials.md` and **≤ $300**

---

## If something breaks — where to look

| Symptom | Look at |
|---|---|
| `verify_fit.py` fails after editing params | the failing check's `detail` line; usually a footprint/height number |
| Pi resets when motors run | grounds not tied together; Pi not on its own power bank (`build-guide.md` §2) |
| HC-SR04 reads 0 or garbage | ECHO divider wrong / not on GPIO24; TRIG pin; 5 V vs 3.3 V |
| LiDAR selftest empty | wrong `/dev/serial0` (the GPIO UART -- not `/dev/ttyUSB*`); UART not enabled (`raspi-config` -> serial hardware on, serial console off); forward offset |
| Robot curves instead of straight | swap one side's IN pins, or trim that side's PWM in `motors.py` |
| Gazebo: no `/scan` data | `gz-sim-sensors-system` + `--headless-rendering`; check `ros2 topic list` and `config/bridge.yaml` names |
| `colcon build` can't find `ros_gz_*` | wrong metapackage (`ros-humble-ros-gzharmonic` on 22.04, `ros-jazzy-ros-gz` on 24.04) |
| `rclpy` import errors on Ubuntu | conda is active — `conda deactivate`, disable auto-activate |
| `analyze.py` says "no real data" | the example rows are `session 0` / `EXAMPLE`; add real rows |
