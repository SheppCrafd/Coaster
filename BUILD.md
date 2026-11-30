# Build checklist

This is the to-do list for the whole project, from ordering parts to writing up the
results. Each box is one thing to do. Work through the phases in order, because each
phase needs the one before it. When a step needs more detail, the box tells you which
document has it.

The project uses two computers:

- **Your laptop** (Windows 10 or 11). You use it for everything except what happens on
  the robot: checking the 3D designs, running the computer simulation, and doing the final
  analysis.
- **The Raspberry Pi** (the "Pi"). This is the small computer on the robot. You control it
  from your laptop over Wi-Fi.

---

## Read this first

You do not need any experience with robots, Linux or 3D printing. Every command in this
project runs in **Windows PowerShell**.

**How to open PowerShell:** press the Windows key, type `PowerShell`, and press Enter. A
black or blue window opens with a line ending in `>`. That line is the "prompt".

**How to use a command.** A grey box in these documents is a command. Click the copy
button or select the text, paste it into PowerShell with a right-click, and press Enter.
Wait until the prompt comes back before you paste the next one. If a command prints red
text, stop. Look it up in "Troubleshooting (setup)" at the end of this file, before you go
on. Words you may not know are explained in the "Glossary" at the end.

**What the project needs from you:**

| Part | How long | What you need |
|------|----------|---------------|
| Install the software (Phase 0) | an evening | the laptop |
| Run the simulation (Phase 4) | 4 to 5 hours on one processor core; under an hour if you split it across several cores (`docs/build-guide.md`, section 9) | the laptop |
| Order and print the parts (Phase 1) | shipping takes days | about $300, and a 3D printer or a print service |
| Set up the Pi (Phase 1.5) | mostly waiting for downloads | a microSD card and a Wi-Fi network you can join |
| Build and wire the robot (Phases 2 and 3) | several sessions | hand tools and a multimeter |
| The 60 scored runs (Phase 6) | 6 sessions of 10 runs | a flat floor 20 ft by 12 ft, a phone and a tripod |

**"The top folder"** means the folder named `lidar-vs-ultrasonic` that you create in step
0.2. It contains this file. Most commands must run from inside it.

---

## Phase 0: get ready

### 0.1 Read
- [ ] `README.md` (what this project is)
- [ ] `docs/commands.md` (Pi setup first, then every normal command and its options)
- [ ] `docs/experiment-design.md` (what the experiment tests, and why it changes only one thing)
- [ ] `docs/bill-of-materials.md` (what to buy)
- [ ] `docs/procedure.md`, the "Safety" section at the end (the laser, the batteries, and the moving robot)

### 0.2 Install the software on your laptop
- [ ] **Git.** Type `git --version` and press Enter. If it says the command is not found, run `winget install Git.Git`, then close PowerShell and open a new window.
- [ ] **Download the project.** Run `git clone https://github.com/SheppCrafd/lidar-vs-ultrasonic`, then `cd lidar-vs-ultrasonic`. You are now in the top folder.
- [ ] **Install everything else with one command.** Run `powershell -ExecutionPolicy Bypass -File setup-laptop.ps1`. It installs Python if you do not have it, installs every package the project needs, and runs a self-check. It takes a few minutes. **You should see** `DONE. The software is ready.`
- [ ] **OpenSCAD, version 2025 or later.** This program turns the design file into printable parts. The version on `winget` and on the main download page is from 2021 and is too old. Go to <https://openscad.org/downloads.html#snapshots>, download a "Development Snapshot", and unzip it. Then tell the project where it is: `$env:OPENSCAD = "C:\path\to\openscad.exe"`, using your own folder. This setting lasts only for the current PowerShell window.
- [ ] **Bambu Studio** (the slicer for the P1S printer: the program that turns a part into printer instructions).
- [ ] **Raspberry Pi Imager** (free, from raspberrypi.com/software).
- [ ] A **light-meter app** on your phone. Write down which one, because you use it at every run.

In every new PowerShell window, start by switching the Python workspace on: `.venv-rl\Scripts\Activate.ps1`. The start of the prompt then shows `(.venv-rl)`.

### 0.3 Gather tools
- [ ] Small Phillips (cross-head) and hex (Allen) screwdrivers, wire strippers, side cutters
- [ ] A soldering iron and solder (for pin headers on two small boards, and for the joints on the slip ring)
- [ ] A multimeter
- [ ] A kitchen scale that reads in grams (the two robot builds must weigh the same)
- [ ] A phone and a tripod to film from above
- [ ] Painter's tape, a 30 cm ruler, a long tape measure, a pen and a permanent marker
- [ ] Callipers (for the `MEASURE` numbers), a wooden dowel or pencil (for the LiDAR calibration), super glue and electrical tape
- [ ] The printer (Bambu Lab P1S) and 2 rolls of PLA, 1.75 mm. The full list of what you must own is in `docs/bill-of-materials.md`, "What you already own".

### 0.4 Reduced benchmark option
Cut things in this order. First, skip the optional Gazebo check. Second, do 20 runs per
sensor (40 in total) and document the reduced statistical confidence in the evaluation note. Third, do
15 runs per sensor, which is the least that gives a believable result.

**Never cut:** the one fixed course, the validation check, scoring the videos without knowing
which sensor was used, the battery and weight checks, or freezing the code.

**Done when:** `setup-laptop.ps1` ended with `DONE`, and `python hardware/build_stl.py` makes the parts (with `(.venv-rl)` showing).

---

## Phase 1: order, print, and set up the Pi

### 1.1 Write down the plan
- [ ] In a notebook, write the question, the two predictions (H1 and H2), and the "nothing
      is different" prediction (H0). They are in `docs/experiment-design.md`, section 3.

### 1.2 Order the parts (the LiDAR first, because it takes longest to arrive)
Links, prices and backups are in `docs/bill-of-materials.md`.
- [ ] LDROBOT LD19 LiDAR (a spinning laser distance sensor)
- [ ] Raspberry Pi 4 Model B (1 GB) and a 16 GB microSD card
- [ ] A 2-wheel robot chassis kit (plate, wheels, front caster), plus two 1:48 TT motors with wheel-turn sensors (these replace the motors that come with the kit)
- [ ] L298N motor driver, HC-SR04 ultrasonic sensor, FS90R continuous-rotation servo, AS5600 angle sensor with its magnet, 6-wire slip ring, and an MPU-6050 turn sensor (sold as "GY-521")
- [ ] USB-C power bank (5 V, 3 A), two protected button-top 18650 cells, a holder for two 18650 cells in a row, and an 18650 charger
- [ ] A breadboard, a resistor kit (you need 1 kΩ and 2 kΩ), jumper wires (male-to-female and female-to-female), zip ties, and M2, M2.5 and M3 screws and nuts
- [ ] A microSD card reader, if your laptop has no card slot
- [ ] Write each order in the spend table in `docs/bill-of-materials.md`, and keep the receipts in `docs/receipts/` (create the folder)

### 1.3 Make the 3D designs and check them (on the laptop)
**Measure first.** The printed parts are made to fit your exact chassis kit. Before you print the base, measure everything in the first three rows of the table in step 3.4 and type the numbers in as that step says. Printing before you do may give you parts that do not fit.
- [ ] Run `python hardware/build_stl.py`. It should make 14 parts without an error.
- [ ] Run `python hardware/verify_fit.py` and `python hardware/verify_assembly.py`. **Every check must say PASS.** If one fails, stop. Fix the design file `hardware/cad/sensorbot.scad`, and fix the matching number in `hardware/params.py`.
- [ ] Run `python sim/gen_urdf.py`. It should print `XML OK`. Then run `python sim/gen_usd.py`. It should print `USD opens clean`.

### 1.4 Print
What each part does is in `hardware/README.md`. Print in PLA plastic, with 0.2 mm layers, at
least 3 walls and at least 25% infill. Every part prints without supports, lying the way its
file is already turned.
- [ ] **Print the `fit_test` piece first.** Test each of its eight fits with your real parts, as "The test piece" in `hardware/README.md` describes. If anything is too tight or too loose, change the number it names in `hardware/cad/sensorbot.scad`, run `build_stl.py` again, and print a new test piece.
- [ ] Parts for the base: `body`, `roof`, `undertray`, `driver_tray`.
- [ ] Parts for the ultrasonic module: `us_base`, `us_gantry`, `us_rotor`, `us_head`, `us_pinion`.
- [ ] Parts for the LiDAR module: `lidar_base`, `lidar_lid`.
- [ ] 14 `cone` parts and 4 `wall_corner` parts. Before you print the wall corners, set `paper_gap` in `sensorbot.scad` to the thickness of your paper plus a little room.

### 1.5 Set up the Raspberry Pi (while the parts ship)
Full instructions, with what you should see at each step: `docs/build-guide.md`, section 1.
- [ ] Write the operating system onto the microSD card with Raspberry Pi Imager (build-guide 1.1), put the card in the Pi, and power it on
- [ ] Run `powershell -ExecutionPolicy Bypass -File pi\install.ps1` and answer its questions (build-guide 1.2). It sets up everything on the Pi and checks it. **You should see** `DONE. The Pi is ready.`
- [ ] Optional, once you have logged in with the key: turn off password login (build-guide 1.3)

### 1.6 Get the supplies for the arena
Choose either the standard or mini course before building the arena. Their dimensions, cone
counts, maps, and start rules are in `docs/procedure.md` and `docs/mini-course.md`.
- [ ] A flat, smooth, hard floor with a clear area of 20 ft by 12 ft (carpet is not suitable)
- [ ] A roll of paper for the walls (see "Arena" in `docs/bill-of-materials.md`)

### 1.7 Test the wall material first
The ultrasonic sensor needs a sound echo from the walls. If the wall soaks up sound, the
ultrasonic results would be unfair, and the experiment would be testing the wall.
- [ ] Tape one tight sheet of paper to a wall, a few feet wide, ideally held in a printed bracket.
- [ ] Run `python -m src.robot.sensors --selftest ultrasonic` on the Pi while facing the paper from 0.5 m, 1 m and 2 m away, first straight on and then at an angle of 30°. The readings must stay steady.
- [ ] **If the readings are steady,** build the whole wall from paper. **If not,** use coroplast (corrugated plastic sheet) instead (see "Arena" in `docs/bill-of-materials.md`). That goes over the $300 limit, so write the extra cost down.

**Done when:** everything is ordered and printed, `verify_fit.py` shows PASS on every check, and your laptop can log in to the Pi.

---

## Phase 2: build the robot body

Follow the building order in `hardware/README.md`. It lists every screw and its size.
- [ ] Put the chassis together using the motors with wheel-turn sensors (not the plain motors from the kit), the two rear wheels, and the front caster wheel.
- [ ] Build the base in the order in `hardware/README.md` (steps 1 to 8). The turn sensor goes under the undertray and the motor driver goes on its tray first. Then the body and the undertray are screwed together through holes the plate already has, so nothing needs drilling. The battery holder then clicks up into its cage, the power bank slides into the body from the rear, the driver tray (with the motor driver on it) lowers onto the power bank, and the roof goes on last, with the Pi under it.
- [ ] **Balance check, before the first drive.** Put the robot on a table with the wheels and the front caster down. Fit the sensor module you plan to use. Push the robot forward sharply by hand, then pull it back. The front caster must stay on the table. If it lifts, stop: weigh the bought parts and type the real weights into `MASS_G` in `hardware/verify_fit.py`, then run `verify_fit.py` again to see why. Do the check again with the other module.
- [ ] Build the arena: tape the outline of the floor area, stand the walls on the tape, and tape a ruler flat in one corner.
- [ ] Place the selected course's cones where `docs/procedure.md` says: 14 for standard or 7 for
      mini. Draw around each base so a cone can go back to the same spot. Tape the target circle.
- [ ] Set up the camera so the whole course is in view, and mark where the tripod legs stand.

**Done when:** the robot rolls freely when you push it, nothing is loose, and the arena is marked out and photographed (put the photos in `docs/photos/`).

---

## Phase 3: wire it, test it, and measure it

### 3.1 Wire it
The wiring diagram is `docs/figures/wiring_diagram.png`, with the same wiring as tables in
`docs/wiring.html`. The full instructions are in `docs/build-guide.md`, sections 2 to 5.
Run the wires along the two channels at the sides of the body. Plug the Pi's wires in before the roof goes on (step 8 of the building order in `hardware/README.md`).
- [ ] **Power.** Battery pack to the motor driver's `+12V` and `GND`. Power bank to the Pi's USB-C socket. **Join all the grounds together** (battery minus, motor driver `GND`, and the Pi's `GND`).
- [ ] **Motors.** Each motor's two power wires (M+ and M−) go to the motor driver: `OUT1/2` for the left motor, `OUT3/4` for the right.
- [ ] **Pi to motor driver.** ENA to GPIO12. IN1 to GPIO5. IN2 to GPIO6. IN3 to GPIO13. IN4 to GPIO19. ENB to GPIO18.
- [ ] **Wheel-turn sensors.** Left A and B to GPIO16 and GPIO20. Right A and B to GPIO21 and GPIO26. Power them from **3V3**, not 5 V, because at 5 V their signals would put too much voltage on the Pi's pins. Then ground.
- [ ] **MPU-6050 turn sensor.** SDA to GPIO2, SCL to GPIO3, then 3V3 and GND. It is screwed under the undertray, with the chip facing down. Calibration (step 3.2) finds which way it counts.
- [ ] **HC-SR04 ultrasonic sensor** (through the slip ring). VCC to 5 V. TRIG to GPIO23. ECHO goes through the 1 kΩ and 2 kΩ resistor pair (a "voltage divider") to GPIO24. Then GND.
- [ ] **Servo and angle sensor.** Servo signal to GPIO25, then 5 V and GND. AS5600: SDA to GPIO2, SCL to GPIO3, then 3V3 and GND.
- [ ] **LD19 LiDAR** to the Pi's serial port. LiDAR TX to GPIO15, LiDAR PWM to GND (the LD19 has no RX wire), then 5 V and GND.

### 3.2 Test each part by itself
Run these on the Pi, from the `~/robot` folder, with its Python workspace switched on
(`source .venv/bin/activate`).
- [ ] `i2cdetect -y 1` should show **0x36** (the AS5600) and **0x68** (the MPU-6050).
- [ ] `python -m src.robot.sensors --selftest lidar`. It should show a clear low distance towards a box 50 cm in front.
- [ ] `python -m src.robot.sensors --selftest ultrasonic`. It should show a clear low distance near 0°, refreshing about once a second.
- [ ] `python -m src.robot.calibrate`. Work through every step. It prints numbers; paste them into `odometry.py`, `motors.py`, `sensors.py` and `hardware/params.py`.
- [ ] Run the additional live component checks in `hardware/smoke-tests/README.md` for the radar views, servo, encoders, motors, and power supplies.

### 3.3 Fit the sensors
- [ ] Build the ultrasonic module on the bench (`hardware/README.md`, building steps 9 to 18). Build the LiDAR module as well (steps 19 to 21).
- [ ] **To fit a module,** lower it straight down onto the body, so its two holes go over the two pins, and press until both clips click. The wiring plugs itself in. **To take it off,** push the tops of both clips forward and lift the module straight up.
- [ ] Measure the height of the LiDAR's scanning level and the HC-SR04's centre line above the floor. Both must be **101 mm, within 3 mm**.
- [ ] Weigh the robot with each module on. Adjust the nuts in the LiDAR module's weight wells until the two weights agree within 10 g. Write both weights down.

### 3.4 Measure your build and tell the simulation
Where a part has not been measured, the simulation uses a typical value from the part's
datasheet or a guess. Measure each item below, enter the result where the last column says,
then run `python hardware/verify_fit.py` and the simulation again.

| What to measure | How | Where to enter it |
|---|---|---|
| The clear plate's height, thickness and outline; the wheel diameter and the distance between the wheels; where the caster sits and how far it swings; the size of the motors | A ruler and callipers | The numbers in `hardware/cad/kit_plate.scad` (`plate_top`, `plate_t`, `x_front`, `x_rear`, `half_w`, `wheel_d`, `track`, `caster_x`, `motor_*`) and `caster_r` in `sensorbot.scad`, the same numbers in `hardware/params.py` and `src/robot/footprint.py`, and then run `build_stl.py` again |
| The height of the LD19's optical window above its base | Callipers | `ld_optic_h` in `sensorbot.scad` |
| Every other `MEASURE` number in `sensorbot.scad` (slip ring, servo horn, HC-SR04, AS5600 board, power bank, on/off switch, wire connectors) | Callipers | `sensorbot.scad`. Run `build_stl.py` and `verify_fit.py` again before printing |
| How many sensor counts make one wheel turn, and which way each sensor counts | `python -m src.robot.calibrate odometry` | `odometry.py`, and `ENC_COUNTS_PER_WHEEL_REV` in `params.py` |
| How far the robot's own distance reading is wrong | Push the robot along a taped 2.00 m line five times and compare with what it measured | The `enc_scale` range in `sim/rl/env.py` |
| How much the turn sensor drifts and how noisy it is | Record it for 60 seconds with the robot still, after the start-up check | `gyro_bias` and `gyro_noise` in `sim/rl/env.py` |
| Driving speed, and how much to correct for a pulling-to-one-side motor | `python -m src.robot.calibrate motors` | `motors.py` |
| How fast the ultrasonic head turns | `python -m src.robot.calibrate spin` | `sensors.py`, and the `sonar_spin_hz` range in `sim/domain_randomization.py` |
| How wide the ultrasonic beam is | Slide a cone sideways across the beam at 0.5, 1 and 2 m. Write down the angle where the sensor stops seeing it | The `sonar_half_angle_deg` range in `sim/domain_randomization.py` |
| Stray echoes from the floor | Point the head along 4 m of empty floor and record 100 readings | If any reading shorter than 4 m appears, add a floor-echo term to the simulation |
| How reliably the walls echo | Repeat the test in step 1.7 on the finished walls | If readings drop out, add the measured drop-out rate to the simulation |
| How often the robot updates, and how late its readings are | `python -m src.robot.policy_runner fake`, then a practice run | The `ctrl_hz` and `control_latency_ms` ranges |
| How far the robot drifts sideways on a straight line after adjusting | Drive the 1 m line five times and measure the sideways drift | The `heading_bias_deg_per_s` range |

**Done when:** both sensors read correctly, both heights are 101 mm within 3 mm, the two
weights match, the robot covers 1 m in the same time each run (within 0.3 seconds), and
every measurement above is entered.

---

## Phase 4: run and review the simulation (on the laptop)

More detail is in `docs/simulation.md`. Run these from the top folder with `(.venv-rl)` on.
- [ ] `python sim/rl/eval.py --sensor lidar --course random --episodes 200`, then the same line with `--sensor ultrasonic`
- [ ] `python sim/rl/eval.py --sensor lidar --course hero --episodes 60`, then the same line with `--sensor ultrasonic` (these are only a reference)
- [ ] For the mini course, run `python sim/rl/eval.py --sensor lidar --mini-course --episodes 30 --pinned`,
      then the same line with `--sensor ultrasonic`.
- [ ] `python hardware/verify_fit.py` (every check must pass)
- [ ] `python hardware/verify_assembly.py` (every check must pass: it shows that the robot can be put together in the build order)
- [ ] `python analysis/analyze.py sim/results/rl_eval.csv`. Archive the resulting summary and charts as the simulation baseline before hardware benchmarking.
- [ ] On the Pi: `python -m src.robot.policy_runner fake` should report about 50 Hz (50 updates a second)
- [ ] Optional: the Gazebo check (`docs/simulation.md`, "Gazebo cross-check"). It needs Ubuntu, and its controller must be updated first.

**Done when:** the simulation baseline is archived and the Pi holds about 50 updates a second.

---

## Phase 5: validate and tag the configuration

- [ ] Do 5 validation runs per sensor on the selected course, without needing to change any code
- [ ] Check the speed and weight again after swapping a sensor module
- [ ] Two people each score the same 3 trial videos on their own. Their clearance measurements must agree within 2 cm.
- [ ] Tick every box in "The trial-run checklist" in `docs/procedure.md`
- [ ] Commit the validated configuration and create an evaluation tag, for example `git tag release-eval`
- [ ] From now on, do not change `perception.py`, `localize.py`, `navigator.py` or `avoidance.py`. If you do change one, start the data collection again from the beginning.
- [ ] Print the table of run order from `docs/procedure.md`

---

## Phase 6: run the benchmark suite

Follow the checklist for each run in `docs/procedure.md`, every time.
- [ ] Do sessions 1 to 6, with 10 runs in each, switching sensors in the order the run-order table gives
- [ ] After each session, copy `data/runs.csv` and the videos off the Pi and save them in two places
- [ ] Rename each video to `run_<id>.mp4` so its name does not show the sensor. Keep the list of which sensor was used in a separate file, and do not open it until you have finished scoring every video.

**Done when:** `data/runs.csv` has 60 rows (30 for each sensor), every video is saved in two places, and every battery reading was within the allowed range.

---

## Phase 7: analyze the benchmark dataset

### 7.1 Score captured runs without condition labels
- [ ] Watch every video and fill in `collision`, `min_clearance_cm` and `reaction_dist_cm` in `data/runs.csv`. You must not know which sensor was used.
- [ ] Only after that, join in the sensor list and fill in the `sensor` column.

### 7.2 Analyse
- [ ] Run `pip install -r analysis/requirements.txt`, then `python analysis/analyze.py data/runs.csv`. It writes `analysis/summary.md` and the charts in `analysis/figures/`.
- [ ] Compare the hardware distribution with the Phase 4 simulation baseline. Document the model assumptions that best explain any difference.

### 7.3 Publish the evaluation note
- [ ] Prepare a concise evaluation note. State the scope limits: 30 runs per sensor, one course, one build of each sensor module, and the slower scan rate of the turning ultrasonic head.
- [ ] Include `analysis/figures/collision_rate.png` and `clearance.png`
- [ ] Archive `data/runs.csv` and `analysis/summary.md` with the evaluation note

---

## Final check

- [ ] `hardware/verify_fit.py` passes and the printed parts fit together
- [ ] The robot finishes the course with both sensors, and the evaluated revision is tagged
- [ ] Both sensor heights were measured at 101 mm within 3 mm, and both builds weigh within 10 g of each other
- [ ] `data/runs.csv` has 60 real rows, and every battery reading was between 7.2 and 8.0 V
- [ ] All videos were scored without knowing the sensor, and only then labelled
- [ ] `analysis/analyze.py` makes both charts and `summary.md`
- [ ] The evaluation note is complete and states every scope limit
- [ ] The total spend is written down in `docs/bill-of-materials.md` and is $300 or less

---

## Troubleshooting (robot)

| What you see | What to check |
|---|---|
| `verify_fit.py` fails after you edited `params.py` | Read the line under the failing check. It is usually a footprint or height number. |
| The Pi restarts when the motors run | The grounds are not all joined, or the Pi is not on its own power bank (`docs/build-guide.md`, section 2). |
| The HC-SR04 reads 0 or jumps about | The wiring of the ECHO resistor pair and GPIO24, the TRIG pin, and the 5 V supply to the sensor. |
| The LiDAR test shows nothing | The serial port is not switched on, or the line `dtoverlay=disable-bt` is missing, or the LiDAR's TX wire is not on GPIO15. |
| The robot seems to move forward at almost no speed | The wheel sensors count the wrong way. Run `python -m src.robot.calibrate odometry` again. |
| The robot curves when it should go straight | Adjust the correction in `motors.py` by running `python -m src.robot.calibrate motors`. |
| `analyze.py` says there is no real data | The rows in the file are examples from session 0. Add real rows. |

---

## Troubleshooting (setup)

| What you see | What to do |
|---|---|
| `running scripts is disabled on this system` | Run `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, answer `Y`, and try again. |
| `python` or `git` is not recognised | Install it with `winget` (step 0.2), then open a new PowerShell window. |
| `ssh` is not recognised | Open Settings, then Apps, then Optional features, and add **OpenSSH Client**. |
| `ping robot.local` finds nothing | Wait two more minutes. Check that the laptop is on the same Wi-Fi as the Pi. If it still fails, find the Pi in your router's list of devices and use its number instead of `robot.local`. |
| `Host key verification failed` after you wrote the card again | Run `ssh-keygen -R robot.local`, then connect again. |
| `No module named 'trimesh'` (or a similar name) | The Python workspace is not switched on. Run `.venv-rl\Scripts\Activate.ps1`, then install again. |
| `OpenSCAD not found` | Install OpenSCAD 2025 or later and set `$env:OPENSCAD` (step 0.2). |

---

## Glossary

| Word | What it means |
|------|---------------|
| Pi | The Raspberry Pi 4. It is the small computer on the robot that runs the program. |
| SSH | A way to type commands on the Pi from your laptop, over Wi-Fi. `ssh` and `scp` (which copies a file) are already part of Windows. |
| PowerShell / terminal | The window where you type commands. |
| Virtual environment | A private folder of Python add-ons for this project, so it does not disturb the rest of your computer. |
| LiDAR | A distance sensor that uses a spinning laser. Here it is the LDROBOT LD19. |
| Ultrasonic sensor (HC-SR04) | A distance sensor that uses sound. Here a small motor turns it so it can look all the way round. |
| GPIO / BCM | The numbered pins on the Pi. "GPIO12" and "BCM 12" mean the same pin. |
| Serial port (UART) | A simple data connection. The LiDAR sends its readings to the Pi through one. |
| I2C | A two-wire connection shared by two small sensors, the AS5600 and the MPU-6050. |
| AS5600 | A sensor that reads the angle of the turning ultrasonic head. |
| MPU-6050 | A sensor that measures how fast the robot is turning. Also called a gyro or an IMU. |
| Wheel-turn sensor (encoder) | A sensor on each motor that counts wheel turns. |
| L298N | The circuit board that powers the two motors. |
| Slip ring | A connector that lets wires pass into a part that spins. |
| Dock and socket | The two halves of the sensor module's wiring plug. The dock on the robot's body holds 12 jumper pins, pointing up. The socket under each module lands on them as the module goes down. |
| Captive nut | A nut held in a six-sided pocket in the printed part, so you can tighten the screw without holding the nut. |
| `MEASURE` number | A size in the design file that depends on your exact parts. You measure it and type it in before you print. |
| Prediction written down in advance (pre-registration) | You write down what you expect, and how you will analyse it, before the real runs. That way you cannot adjust it later to fit what happened. |
| Trixie | The name of Debian 13, the version of Linux that runs on the Pi. |
| `Robot-Fallback` | A Wi-Fi network that the Pi makes by itself when it cannot join yours, so you can still reach it. |
