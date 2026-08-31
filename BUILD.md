# BUILD.md — from nothing to a finished project

Every box is one action. Do them in order. When a box points to another file,
that file has the detail; this one is the spine.

- **Windows machine** = "Miryam" (the laptop). Runs the CAD/URDF generators, the
  analysis, the Pi flasher, the slicer.
- **Ubuntu** = the native dual-boot (not WSL2). Runs Gazebo + ROS 2.
- **Pi** = the Raspberry Pi on the robot.

Legend: 🖥️ Windows · 🐧 Ubuntu · 🍓 Pi · 🔩 hands-on · 📄 read

---

## Phase 0 — before you touch anything  (½ day)

### 0.1 Read
- [ ] 📄 `README.md` (the map)
- [ ] 📄 `docs/experiment-design.md` (what you're proving and why one variable is enough)
- [ ] 📄 `docs/bill-of-materials.md` (what you're buying)
- [ ] 📄 `docs/safety.md` (laser class, Li-ion, moving robot)

### 0.2 Software you need
- [ ] 🖥️ Python 3 — already on Miryam. Check: `python --version`
- [ ] 🖥️ Git — already on Miryam. Check: `git --version`
- [ ] 🖥️ `pip install trimesh manifold3d numpy-stl usd-core`
- [ ] 🖥️ A slicer for your 3D printer (PrusaSlicer / OrcaSlicer / Bambu Studio / Cura)
- [ ] 🖥️ **Raspberry Pi Imager** (raspberrypi.com/software)
- [ ] 🖥️ A phone **light-meter app** (pick one, write its name in `LOG.md`)
- [ ] 🐧 Confirm the dual-boot Ubuntu version: boot it, `cat /etc/os-release`
      → 24.04 = ROS 2 Jazzy · 22.04 = ROS 2 Humble (both use Gazebo **Harmonic**)
- [ ] 🐧 If `conda`/Anaconda is installed: `conda config --set auto_activate_base false`,
      then open a fresh terminal (it fights `rclpy`)

### 0.3 Tools (borrow / already have)
- [ ] 🔩 Small Phillips + hex drivers, wire strippers, side cutters
- [ ] 🔩 Multimeter (or the battery's own voltage readout)
- [ ] 🔩 Kitchen scale (grams) — for matching robot mass between builds
- [ ] 🔩 Soldering iron **only if** your motor kit's wires aren't pre-attached
- [ ] 🔩 Phone + tripod (or a stack of books) for the overhead video
- [ ] 🔩 Painter's tape, a 30 cm ruler, a permanent marker

### 0.4 Set the schedule
- [ ] Put the 6 phase deadlines in a calendar. Board due date minus 6 weeks = today.
- [ ] 📄 Skim `docs/timeline.md` and adjust if you have <6 weeks.

**Phase 0 done when:** you can run `python --version`, `git --version`, and
`python -c "import trimesh"` with no error, and you know your Ubuntu version.

---

## Phase 1 — Week 1: design lock · orders · computer setup · start printing

### 1.1 Lock the design
- [ ] Open `LOG.md`, fill in the first entry: final question, hypothesis (H1/H2), H0.
- [ ] Confirm you're doing the **single fixed course** (3 obstacles, never moved).

### 1.2 Order parts — **LiDAR FIRST** (longest shipping)
Use the buy links in `docs/bill-of-materials.md`.
- [ ] LDROBOT **LD19 / D300** 360° LiDAR  ← order today
- [ ] Raspberry Pi 4 (2 GB) + 32 GB microSD
- [ ] 4WD chassis kit · L298N · HC-SR04 (3-pack) · SG90 servo
- [ ] USB power bank (5000 mAh, ≥2.4 A) · 2× 18650 + 2-bay charger
- [ ] Jumper wires + mini breadboard + resistor kit (need 1 kΩ + 2 kΩ)
- [ ] Zip ties, double-sided foam tape, M3 nylon standoff kit
- [ ] Start the **spend log** table in `docs/bill-of-materials.md` as receipts arrive
- [ ] Keep every receipt in `docs/receipts/`

### 1.3 🖥️ Miryam dev environment
- [ ] `cd` into the repo. `python hardware/generate.py` → prints 5 parts, no errors
- [ ] `python hardware/verify_fit.py` → **"25/25 passed"** (else stop, fix params)
- [ ] `python sim/gen_urdf.py` → "XML OK"
- [ ] `python sim/gen_usd.py` → "USD opens clean"
- [ ] `python sim/domain_randomization.py --schema` → prints the 14 factors

### 1.4 🔩 Print the parts
- [ ] Load `hardware/stl/*.stl` into the slicer. PLA or PETG, 0.2 mm, ≥3 walls, ≥25 % infill, **no supports** needed.
- [ ] Print: `deck`, `lidar_mast`, `servo_cradle`, `ultrasonic_head`, `battery_clip` (~130 g, ~8–10 h total)
- [ ] Test-fit an M3 bolt in a `deck` hole; test-fit an M2.5 in `lidar_mast`'s 3 holes. Ream lightly if tight.

### 1.5 🍓 Raspberry Pi — flash + first boot  (do while parts ship)
Follow `docs/build-guide.md` §1.
- [ ] Raspberry Pi Imager → **Raspberry Pi OS Lite (64-bit)** → set hostname `robot`, enable SSH, set Wi-Fi + locale
- [ ] Boot the Pi, `ssh pi@robot.local` from Miryam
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
Per `docs/procedure.md`.
- [ ] Obstacle **A**: ~20 cm cardboard box, taped shut
- [ ] Obstacle **B**: ~25 cm foam block or firm pillow (no hard backing)
- [ ] Obstacle **C**: rigid board (clipboard / cutting board) + a bookend to stand it at 35°
- [ ] Painter's tape, 30 cm ruler, find a ~2×2 m matte-floor spot (not carpet)

**Phase 1 done when:** all parts ordered, 5 parts printed, `verify_fit.py` passes,
Pi answers SSH, `gz sim --version` works on Ubuntu.

---

## Phase 2 — Week 2: mechanical build

- [ ] 🔩 Assemble the 4WD chassis (motors, wheels, plate) per its own instructions
- [ ] 🔩 If motor wires aren't attached: solder ~20 cm leads to each motor
- [ ] 🔩 Mount the `deck` on the chassis: 4 bolts through the obround slots + 2 strips of VHB tape
- [ ] 🔩 Mount the `battery_clip` under the chassis, 18650 holder in it, zip-tie it down
- [ ] 🔩 Mount the L298N under the chassis next to the battery (its 4 holes, M3 or hot glue)
- [ ] 🔩 Fit the Pi onto the `deck`'s printed standoffs (4× M2.5)
- [ ] 🔩 Add the kill switch in the 18650 pack's **+** lead
- [ ] 🔩 Build the arena: tape the 2×2 m outline, the start "T", tape a ruler flat in one corner for the camera
- [ ] 🔩 Set the overhead camera position; mark the tripod feet with tape
- [ ] 🔩 Build the fixed course: place A/B/C at the `procedure.md` positions, **draw around each base** on tape so it always goes back exactly

**Phase 2 done when:** the robot rolls (push it by hand), nothing rattles loose,
the arena + course are taped down and photographed (`docs/photos/`).

---

## Phase 3 — Week 3: wiring · software · sensors working

### 3.1 🔩 Wire it (follow `docs/build-guide.md` §2–5)
- [ ] Power: 18650 pack → L298N `+12V/GND`; USB power bank → Pi USB-C; **all grounds tied together**
- [ ] Motors: left pair → `OUT1/2`, right pair → `OUT3/4`
- [ ] Pi ↔ L298N: ENA=GPIO12, IN1=5, IN2=6, IN3=13, IN4=19, ENB=GPIO18, GND shared
- [ ] HC-SR04: VCC=5V, TRIG=GPIO23, **ECHO through the 1 kΩ/2 kΩ divider** → GPIO24, GND
- [ ] SG90: signal=GPIO25, +=5V, −=GND
- [ ] LiDAR: ribbon → USB-UART adapter → a Pi USB port

### 3.2 🍓 Bring up each subsystem
- [ ] Motors: the `gpiozero` one-liner in `build-guide.md` §3 — robot rolls straight ~1 s
- [ ] **Speed calibration:** tape a 1.00 m line; tune PWM so it covers it in ~4.0 s (0.25 m/s). Record the PWM value in `LOG.md`.
- [ ] `python -m src.robot.sensors --selftest ultrasonic` — sane distances, servo sweeps smoothly
- [ ] `ls /dev/ttyUSB*` → note the LiDAR device; `sudo usermod -aG dialout pi` then re-login
- [ ] `python -m src.robot.sensors --selftest lidar` — ASCII radar, clear minimum toward a box 50 cm ahead
- [ ] Set `LIDAR_FORWARD_OFFSET_DEG` in `src/robot/sensors.py` so "forward" reads 0°

### 3.3 🔩 Mount the sensors
- [ ] Bolt the LD19 to `lidar_mast` (3× M2.5), mast to the deck's front mount (4× M3)
- [ ] Bolt `servo_cradle` to the **same** front mount (for the ultrasonic runs); SG90 in it; `ultrasonic_head` on the horn; HC-SR04 in the head
- [ ] 🔩 **Measure with a ruler:** LiDAR scan plane and HC-SR04 axis are both **95 ± 3 mm** off the floor
- [ ] Weigh the robot in each config; add coins to the `battery_clip`/deck tray so the two masses match within ±10 g. Record both in `LOG.md`.

### 3.4 🍓 Finish + tune the avoidance code
- [ ] Fill in any `TODO` in `src/robot/sensors.py` (LiDAR packet parse, servo settle time)
- [ ] Drive the full course with each sensor; tune `STOP_CM`, PWM, `PIVOT_MS` in `src/robot/avoidance.py` / `motors.py` until both configs *usually* clear it
- [ ] Measure and record **scan latency** for both sensors (`run` prints it)

**Phase 3 done when:** the robot drives the course autonomously on **both**
sensors, sensor heights are 95 ± 3 mm, masses match, speed is repeatable to ±0.3 s/m.

---

## Phase 4 — Week 3–4: simulation (Gazebo Harmonic + ROS 2)

On the **native Ubuntu**. Full detail in `docs/simulation.md`.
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
- [ ] 🐧 `python3 analysis/analyze.py sim/results/sim_runs.csv` → this is your **pre-registered prediction**. Paste the numbers into `LOG.md` **before** collecting real data.

**Phase 4 done when:** `sim/results/sim_runs.csv` has ~500 rows and `analyze.py`
produces a predicted collision-rate gap + the pinned-vs-randomised comparison.

---

## Phase 5 — Week 4: pilot + FREEZE

- [ ] 🔩 5 pilot runs per sensor on the real course — no code changes needed to finish a run
- [ ] Re-check speed and mass parity after a sensor swap
- [ ] Two people score 3 pilot videos independently; clearances agree within 2 cm
- [ ] Pass every box in the **pilot gate** (`docs/procedure.md` bottom)
- [ ] `git add -A && git commit -m "pilot frozen" && git tag pilot-frozen`
- [ ] **Do not touch `src/robot/avoidance.py` again.** Any change → restart data collection.
- [ ] Print the 6-session run-order table from `procedure.md`

**Phase 5 done when:** the tag `pilot-frozen` exists and the pilot gate is 100 % checked.

---

## Phase 6 — Week 5: data collection — 60 runs

Follow the **per-run checklist** in `docs/procedure.md` exactly, every run.
- [ ] Session 1 (10 runs) · [ ] Session 2 · [ ] Session 3 · [ ] Session 4 · [ ] Session 5 · [ ] Session 6
- Each run: course check → battery 7.2–8.0 V → correct sensor for this slot → mass check → speed check (1st of session) → start jig → **start video, say run ID** → `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --session N --run NN` → stop at edge/collision/30 s → answer the prompts → reset
- [ ] After every session: copy `data/runs.csv` + the videos off the Pi, **back up twice**
- [ ] Rename the videos to `run_<id>.mp4` (no sensor in the name); keep the sensor↔id key in a file you don't open yet

**Phase 6 done when:** 60 rows in `data/runs.csv` (30 lidar + 30 ultrasonic), 60
videos backed up, all battery voltages in band.

---

## Phase 7 — Week 6: analysis + write-up + board

### 7.1 Score (blind)
- [ ] For every `run_<id>.mp4`: fill `collision`, `min_clearance_cm`, `reaction_dist_cm` in `data/runs.csv` — **without** knowing which sensor it was
- [ ] Only after all 60 are scored: join the sensor↔id key, fill the `sensor` column

### 7.2 Analyse
- [ ] 🖥️ `cd analysis && python -m venv .venv && .venv\Scripts\activate && pip install -r requirements.txt`
- [ ] `python analyze.py ../data/runs.csv` → reads `summary.md` + `figures/*.png`
- [ ] Compare real vs. sim: put the real numbers next to the Phase 4 prediction and the pinned baseline. Name the one randomised factor that most closes the gap.

### 7.3 Write-up + board
- [ ] Results + discussion. State **every** limitation (30/group power, one course, one unit each, servo-sweep latency).
- [ ] Build the tri-fold from `poster/board-outline.md`. Charts: `collision_rate.png`, `clearance.png`.
- [ ] Print `LOG.md`, `data/runs.csv`, `analysis/summary.md` for the table.
- [ ] Rehearse a 30-second and a 2-minute version. Prep answers: "why one variable?" and "why not a camera?"

**Phase 7 done when:** the board is built, `summary.md` has real numbers, and you
can explain the result in 2 minutes without notes.

---

## Phase 8 — fair day

- [ ] Robot + a **charged** 18650 pair + the charger
- [ ] Both sensor modules (show the swap = the one variable)
- [ ] Laptop with one clean LiDAR run and one ultrasonic failure video queued
- [ ] Printed `LOG.md`, `runs.csv`, `summary.md`
- [ ] Tape, a spare box obstacle (in case they want a live demo)
- [ ] Arrive early, set up, do one dry run of your explanation

---

## Final acceptance checklist (the project is "done" when ALL are true)

- [ ] `hardware/verify_fit.py` → 25/25, and the printed parts physically fit
- [ ] Robot drives the fixed course autonomously on both sensors, code frozen (`git tag pilot-frozen`)
- [ ] LiDAR scan plane and HC-SR04 axis measured at 95 ± 3 mm; build masses within ±10 g
- [ ] `data/runs.csv` has 60 real rows; every battery voltage 7.2–8.0 V
- [ ] Videos scored blind, then labelled
- [ ] `analysis/analyze.py` runs clean and produces the two charts + `summary.md`
- [ ] Gazebo produced a prediction that was recorded **before** the real runs
- [ ] Board built from `poster/board-outline.md`; limitations stated honestly
- [ ] Total spend logged in `bill-of-materials.md` and **≤ $300**
- [ ] You can explain "one independent variable" and the result in 2 minutes

---

## If something breaks — where to look

| Symptom | Look at |
|---|---|
| `verify_fit.py` fails after editing params | the failing check's `detail` line; usually a footprint/height number |
| Pi resets when motors run | grounds not tied together; Pi not on its own power bank (`build-guide.md` §2) |
| HC-SR04 reads 0 or garbage | ECHO divider wrong / not on GPIO24; TRIG pin; 5 V vs 3.3 V |
| LiDAR selftest empty | wrong `/dev/ttyUSB*`; not in `dialout` group; forward offset |
| Robot curves instead of straight | swap one side's IN pins, or trim that side's PWM in `motors.py` |
| Gazebo: no `/scan` data | `gz-sim-sensors-system` + `--headless-rendering`; check `ros2 topic list` and `config/bridge.yaml` names |
| `colcon build` can't find `ros_gz_*` | wrong metapackage (`ros-humble-ros-gzharmonic` on 22.04, `ros-jazzy-ros-gz` on 24.04) |
| `rclpy` import errors on Ubuntu | conda is active — `conda deactivate`, disable auto-activate |
| `analyze.py` says "no real data" | the example rows are `session 0` / `EXAMPLE`; add real rows |
