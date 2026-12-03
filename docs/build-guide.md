# Build guide and command reference

This guide takes you from a bare Raspberry Pi to a tested robot, one part at a time.
Test each part before you add the next: a wiring mistake is much easier to find when only
one thing is connected. `BUILD.md` is the checklist for the whole project; this guide
has the detail for each step.

![Coaster wiring schematic](figures/wiring_schematic.png)

Start with the system schematic to understand the power and signal paths, then use the numbered connections in [wiring.html](wiring.html) while building.

The wiring is drawn in `docs/figures/wiring_diagram.png`: one numbered wire per row (W1 to W48),
with the pin it starts on, its colour, and the pin it ends on. `docs/wiring.html` shows
the same wiring as tables. To redraw the picture, run `python docs/figures/scripts/wiring_diagram.py`.
Section 9 at the end lists the commands for the computer simulation and the checks you run
on your laptop.

---

## 1. Set up the Raspberry Pi

The Raspberry Pi (the "Pi") is the small computer on the robot. It has no screen or keyboard.
You set it up from your laptop, over Wi-Fi. There are only two steps, plus one optional step at
the end.

**You need:**
- the Pi, its 5 V power supply (a phone-style USB-C charger or a power bank, never the robot's battery pack), and the microSD card
- a way to plug the microSD card into your laptop
- the name and password of a Wi-Fi network that both the laptop and the Pi can join
- time: most of the work is waiting for downloads

### 1.1 Put the operating system on the card

1. Install **Raspberry Pi Imager** (free, from raspberrypi.com/software) and open it.
2. Choose **Raspberry Pi 4** as the device, **Raspberry Pi OS Lite (64-bit)** as the system, and your
   microSD card as the storage. Everything on the card will be erased.
3. When Imager asks for settings, fill in these:
   - **Hostname:** `robot`
   - **Location:** the capital city nearest you. This also tells the Wi-Fi which country's rules to
     use. If you skip it, the Wi-Fi stays switched off.
   - **User name and password:** pick a short user name in lowercase letters (for example your first
     name). Write the name and the password down.
   - **Wi-Fi:** the name and password of your network.
   - **SSH (remote access):** turn it on, and choose to log in with a password.
4. Click **Write** and wait until Imager says it is finished.
5. Put the card in the Pi and plug in the power supply.

**If Windows asks for an administrator password** when you click Write, and you do not have one,
Imager cannot write the card on this computer. Write the card on another computer, then carry on.

**If your version of Imager has no user name or SSH settings**, do this instead. After writing, take the
card out and put it back in. Windows shows a small drive called `bootfs`. Note its drive letter (below it is
`E:`) and paste this in PowerShell, changing the letter and `<user>` to your user name:
```powershell
$boot = 'E:\'      # the bootfs drive letter
$openssl = "$env:ProgramFiles\Git\usr\bin\openssl.exe"   # comes with Git for Windows
$hash = & $openssl passwd -6      # asks you to type the password twice
$utf8 = New-Object System.Text.UTF8Encoding $false
[IO.File]::WriteAllText("${boot}ssh", '', $utf8)
[IO.File]::WriteAllText("${boot}userconf.txt", "<user>:$hash`n", $utf8)
```
This creates two small files that switch SSH on and create your user. It cannot set the Wi-Fi. For Wi-Fi,
use Imager's Wi-Fi settings, or plug the Pi into your router with a network cable and run
`sudo nmcli device wifi connect '<network name>' --ask` once.

### 1.2 Run the setup

Wait two minutes after you power the Pi on. Then open PowerShell **in the top folder of the project** and run
this one command:
```powershell
powershell -ExecutionPolicy Bypass -File pi\install.ps1
```
It does everything for you, one step at a time, and prints what it is doing. It asks you for:
1. **Your Pi user name** (the one you chose in Imager).
2. **The Pi's password.** You type it a few times. This is normal.
3. **The name of your normal Wi-Fi network,** exactly as it is written, including capital letters.
4. **A new password for the `Robot-Fallback` network.** Make one up, with 8 to 63 characters, and type it twice.
   `Robot-Fallback` is a Wi-Fi network that the Pi starts itself if it cannot join yours for about a minute,
   so you can still reach it.
5. **A GitHub code.** The script shows a short code and a web address. Open the address in a browser on your
   laptop, sign in to GitHub if asked, and type in the code. This lets the Pi download the robot's program.

**You should see** `DONE. The Pi is ready.` in green at the end. Just above it is a list of checks. Good results look
like this: the name is `robot`, the Wi-Fi is connected, `pigpiod` is `active`, `throttled=0x0` (the power supply is
strong enough), and `ALL ROBOT PYTHON PACKAGES OK`. One empty result is expected: `i2cdetect` shows no devices
until you wire up the sensors later.

**If it stops with a message,** read the message. It says what failed. Fix the problem and run the same command
again. Running it again is safe, and it carries on from the start.

**What the script does:**
- finds the Pi on your Wi-Fi, and makes a "key" for logging in, so you do not need the password after this
- installs the programs and settings the robot needs, and turns on the Pi's serial port and I2C port
  (the two ways the sensors talk to it)
- builds a helper program that reads the wheel sensors (`pigpio`)
- sets up the Wi-Fi safety net, and a timer that restarts the Pi if it freezes
- restarts the Pi, and installs the robot's program in the `~/robot` folder
- runs `verify.sh`, a read-only check you can run again at any time:
  `ssh -t -i "$env:USERPROFILE\.ssh\id_ed25519_robot" <user>@robot.local "bash verify.sh"`

Nothing it does can make the robot move. The robot's program does not start by itself.

### 1.3 Optional last step: turn off password login

This makes the Pi safer: only your key can log in. Do it only once you have logged in with the key at least
once. If you lock yourself out, the only fix is to write the card again.

1. Open PowerShell and run these three lines. Replace `<user>` with your Pi user name. Leave this window
   open. If something goes wrong later, it is your way back in (type `bash lockdown.sh undo` in it).
   ```powershell
   $pi = '<user>@robot.local'
   $key = "$env:USERPROFILE\.ssh\id_ed25519_robot"
   ssh -i $key -o IdentitiesOnly=yes $pi
   ```
2. Open a **second** PowerShell window, run the same first two lines (`$pi = ...` and `$key = ...`), and then:
   ```powershell
   ssh -t -i $key -o IdentitiesOnly=yes $pi "bash lockdown.sh"
   ```
   It lists the keys that will keep working and asks you to type `LOCKDOWN`.
3. Check it from a **third** window (run the first two lines there too). The first command should work. The
   second should end with `Permission denied`:
   ```powershell
   ssh -i $key -o IdentitiesOnly=yes $pi "echo key login works"
   ssh -o PubkeyAuthentication=no -o PreferredAuthentications=password $pi
   ```

**If the Pi ever drops off your Wi-Fi:** join the laptop to the `Robot-Fallback` network, using the password you
chose, then run `ssh -i $key -o IdentitiesOnly=yes <user>@10.42.0.1`. The Pi does not go back to your normal network
by itself once it has started this network. Restart it after your normal network works again.

---

## 2. Power

The robot has two separate power supplies. The Pi gets its own, so that the motors cannot
disturb it.

```
 two 18650 cells (about 7.4 V) ──► kill switch ──► L298N motor driver (+12V and GND)
 USB-C power bank (5 V, 3 A) ───────────────────► Raspberry Pi (USB-C socket)
 every ground joined: battery −, L298N GND, Pi GND
```

- **Join all the grounds.** "Ground" (GND, or the minus wire) is the common return path.
  The three parts must share one, or their signals will not make sense to each other.
- **Do not power the Pi from the motor driver's 5 V output.** When the motors draw current
  that output dips, and the Pi restarts in the middle of a run.
- **Leave the small plastic jumper marked `5V-EN` on the motor driver.** Its 5 V output
  powers only the driver's own circuits.
- **The kill switch goes in the battery pack's plus (red) wire.** Switching it off cuts the
  power to the motors at once.

**From this section on, most test commands run on the Pi.** To get to the Pi, open
PowerShell on your laptop and run these lines. Then run the second set to get to the robot's
program. When you are done, type `exit` to come back to your laptop.
```powershell
$pi = '<user>@robot.local'
$key = "$env:USERPROFILE\.ssh\id_ed25519_robot"
ssh -i $key -o IdentitiesOnly=yes $pi
```
```bash
cd ~/robot
source .venv/bin/activate
```
After the second set, the start of the line shows `(.venv)`. The commands marked `bash` in
this guide run on the Pi at that point.

---

## 3. Motors and the L298N motor driver

Each motor has a cable with six wires: two carry power to the motor, and four belong to the
wheel-turn sensor ("encoder"). The two power wires (M+ and M−) go to the L298N. The left
motor goes to `OUT1` and `OUT2`, and the right motor to `OUT3` and `OUT4`. The sensor wires
are in section 6. The caster (the small front wheel) has no wires.

Connect the L298N to the Pi like this. The numbers are the Pi's pin numbers ("GPIO" numbers,
the labels used in the Pi's pin diagrams):

| L298N pin | Pi pin | What it does |
|---|---|---|
| ENA | GPIO 12 | left motor speed |
| IN1 | GPIO 5 | left motor direction |
| IN2 | GPIO 6 | left motor direction |
| IN3 | GPIO 13 | right motor direction |
| IN4 | GPIO 19 | right motor direction |
| ENB | GPIO 18 | right motor speed |
| GND | GND | shared ground (you must connect this) |

**Test it.** First lift the robot so its wheels are off the table, and keep your hand near the
kill switch. Then run this on the Pi. It is one long line:
```bash
python -c "from gpiozero import Robot; from time import sleep; r=Robot(left=(5,6,12), right=(13,19,18)); r.forward(0.4); sleep(1); r.stop()"
```
**You should see** both wheels turn forward for about one second, then stop. If one wheel turns
backward, swap that motor's M+ and M− wires. Later, `python -m src.robot.calibrate motors` sets
the exact speed and corrects any pull to one side. The target speed is 0.25 m/s, which covers a
1 m line in about 4 seconds.

---

## 4. The ultrasonic head

The HC-SR04 sound sensor sits in `us_head`, which clips onto a turning part called
`us_rotor`. A small servo motor (the FS90R) turns the rotor through two gears, with
`us_pinion` on the servo's arm. The sensor's four wires pass through a slip ring, a connector
that lets wires enter a spinning part without twisting. The AS5600 angle sensor sits on
`us_gantry`. It reads a small magnet in the top of the rotor and tells the Pi the rotor's angle.

### HC-SR04 (through the slip ring)

The HC-SR04's four pins connect to four of the slip ring's wires on the spinning side. The
matching wires on the fixed side go to the Pi. The ECHO signal is 5 V, which is too much for
the Pi's pin. So it goes through a "voltage divider", two resistors that cut the voltage. On
the fixed side, put a 1 kΩ resistor between ECHO and the Pi pin, and a 2 kΩ resistor between
that Pi pin and GND.

| HC-SR04 | Pi |
|---|---|
| VCC | 5 V |
| TRIG | GPIO 23 |
| ECHO | GPIO 24, through the divider |
| GND | GND |

### Servo (fixed side; it does not go through the slip ring)

| Servo wire | Pi |
|---|---|
| Signal | GPIO 25 |
| + | 5 V |
| − | GND |

### AS5600 (on the fixed gantry; it does not go through the slip ring)

| AS5600 | Pi |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO 2 |
| SCL | GPIO 3 |

On the Pi, run `i2cdetect -y 1`. **You should see** the number `36` in the grid. That is the
AS5600 answering.

### Assembly

Build this module on the bench first, then put it on the robot. Every screw is listed in
`hardware/README.md` ("Screws", and "Building order" steps 9 to 18).

1. Push the servo down into its opening in `us_base`, with its shaft pointing up and its flange
   on the shelf (2 screws, M2 × 8, with nuts underneath).
2. Trim the arms of the servo's cross-shaped arm to 19 mm from tip to tip. Fit it with the screw
   that comes with the servo.
3. Drop the slip ring's body into the stub, with its flange on top (3 screws, M3 × 8). Lead its
   fixed-side wires down through the stub and out of the slot at the back of the collar.
4. Press the round magnet into the pocket on top of `us_rotor`. Lower the rotor onto the stub,
   threading the slip ring's turning wires up through its middle.
5. Drop `us_pinion` over the servo's arm, and turn it a little until its teeth mesh with the rotor's.
6. Put 1 to 5 M3 nuts in each of the four wells in the counterweight of `us_head`, and drive the
   four M3 × 20 bolts up through them from below. Lower the head over the rotor until its two
   fingers click into the groove.
7. Drop the HC-SR04 into the head from the top, with its transducers facing outward, until the two
   snaps click. Connect it to the slip ring's turning wires.
8. Turn the head by hand. It should spin freely, and the gears should not bind. If it spins
   unevenly once the wires are fitted, move nuts between the wells.
9. Screw the AS5600 under the arm of `us_gantry`, chip facing down (2 screws, M3 × 8). Then screw
   the gantry onto its post (2 screws, M3 × 16). The chip should sit about 2 mm above the magnet.
   `i2cdetect` should still show `36` while you turn the head.
10. Slide the 12 female jumper housings into the module's socket from its rear end, and tie the
    wires to the loops on top with cable ties.
11. Lower the module straight down onto the robot's body until both clips click (see "Swapping
    sensors" in `hardware/README.md`). The wiring plugs itself in.

### Calibrate and test

Run these three commands on the Pi, in this order. Each one asks you to do something and tells
you what to do.

1. `python -m src.robot.calibrate sonar-dir`. Turn the rotor by hand, with the power off, a
   quarter turn **anticlockwise** (counter-clockwise, as seen from above). This teaches the
   program which way is which, so that +90° is to the left, the same as in the simulation, no
   matter how the magnet was glued.
2. `python -m src.robot.calibrate spin`. This finds the servo setting that turns the rotor at
   about once a second (1.0 turns a second, measured), anticlockwise. If the rotor turns the other way, the step reverses it itself.
3. `python -m src.robot.calibrate sonar-offset`. With the HC-SR04 pointing straight ahead, this
   sets the angle so that straight ahead reads 0°.

Then test the sensor:
```bash
python -m src.robot.sensors --selftest ultrasonic
```
Hold a book 10, 30 and 60 cm in front of the sensor. **You should see** a clear low number near
0° and `--` (meaning no echo) at other angles. The display refreshes about once a second.

---

## 5. The LiDAR (LD19)

The LD19 plugs directly into the Pi's serial port. You do not use the small USB adapter that
comes with it.

1. Wire the LD19's four-wire cable like this:
   - the 5 V wire to **5 V**
   - GND to **GND**
   - the LiDAR's TX (transmit) wire to **GPIO 15** (the Pi's receive pin)
   - the LiDAR's PWM wire to **GND**

   The LD19 has no RX wire: its four wires are TX, PWM, GND and 5 V (the pin names are printed on the plug). The
   PWM wire sets the motor's speed from outside. Ground it, as the LD19's manual says, and the LD19 spins at its
   own steady speed of about 10 turns a second. The Pi never sends the LD19 anything, so GPIO 14 stays unused.
   The LD19's signal is 3.3 V, so its TX connects straight to the Pi.
2. The program reads it from `/dev/serial0`, set by `LIDAR_PORT` in `src/robot/sensors.py`. The Pi setup in
   section 1 already switched this on.
3. The file `src/robot/lidar_ld19.py` is the driver. On every update it:
   - reads the bytes waiting on the serial port
   - decodes the 47-byte packets (230400 baud, 8N1)
   - checks each packet for damage (the "CRC-8" check)
   - turns each angle into the robot's anticlockwise convention
   - keeps the newest reading at each angle
4. Press three M2.5 nuts into the pockets in the top of `lidar_base`, and screw the LD19 onto them
   (3 screws, M2.5 × 6), with its forward mark pointing ahead. Fill the weight wells and press on
   `lidar_lid`. Slide the jumper housings into the socket. Then lower the module straight down
   onto the robot's body until both clips click.
5. Run `python -m src.robot.calibrate lidar`. It asks you to hold a dowel straight ahead and measures
   the remaining angle error (`LIDAR_FORWARD_OFFSET_DEG`). Then it asks you to hold the dowel on the
   robot's left and checks it reads +90°. The LD19 counts angles clockwise and the robot counts
   anticlockwise, so this check confirms that the program's conversion is right on your hardware.

Then test the sensor:
```bash
python -m src.robot.sensors --selftest lidar
```
Put a box 50 cm in front. **You should see** a clear low number near 0°.

---

## 6. The turn sensor and the wheel-turn sensors

These give the robot its own idea of how it is moving (`src/robot/odometry.py`). The turn sensor
(a gyroscope) gives the direction it faces, and the wheel sensors give its speed.

### MPU-6050 turn sensor

Screw the board flat to its pads under the undertray's spine, with the chip facing down (2 screws,
M3 × 8). Its Z axis must be vertical, because the robot reads its turning from that axis. Upside
down, the sensor counts turns the opposite way. The odometry calibration below finds this and sets
`GYRO_SIGN` to match.

| MPU-6050 | Pi |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO 2 |
| SCL | GPIO 3 |

It shares its two wires with the AS5600. On the Pi, `i2cdetect -y 1` should now show **68** as
well as 36.

### Wheel-turn sensors (encoders)

| Sensor pin | Pi |
|---|---|
| Left A and B | GPIO 16 and GPIO 20 |
| Right A and B | GPIO 21 and GPIO 26 |
| VCC | **3.3 V** |
| GND | GND |

Power these from **3.3 V, not 5 V**. Their signals swing up to whatever voltage they are powered at,
and the Pi's pins can only take 3.3 V. The `pigpiod` program must be running (the setup in section 1
made it start by itself).

### Calibrate

```bash
python -m src.robot.calibrate odometry
```
With the motors switched off, push the robot by hand along a 1.00 m line. Then turn it one full turn
anticlockwise. The script prints how many counts make one wheel turn, and which way each wheel sensor and
the turn sensor count, and saves them in `src/robot/calibration.json`.

---

## 7. Check the build

- [ ] `python hardware/verify_fit.py` passes (run it on your laptop)
- [ ] The LiDAR's scanning level and the HC-SR04's centre line are both 101 mm above the floor, within 3 mm
- [ ] Both sensors point straight ahead when at rest, on the robot's centre line
- [ ] Nothing except the sensor reaches the 101 mm level, and the wires run low
- [ ] Everything on the robot is fastened and does not shift between runs
- [ ] You can reach the kill switch without chasing the robot
- [ ] The robot weighs the same, within 10 g, with either module. Use spare nuts in the LiDAR module's weight wells to match them. Write both weights down.

---

## 8. Run the robot

Run this on the Pi:
```bash
python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN
```
Replace `<lidar|ultrasonic>` with `lidar` or `ultrasonic`, `N` with the session number, and `NN` with the
run number (for example `--session 1 --run 03`).

The program checks that the sensor is sending data, then waits for you to press Enter. It then drives the
course, updating 50 times a second. At the end it asks for the values it cannot measure, and adds one row to
`data/runs.csv`. Leave out `--controller policy` to run the simple reference program instead. After every
session, copy `data/runs.csv` off the Pi.

### Before the first trial

Run these on the Pi, from the `~/robot` folder with `(.venv)` showing:
```bash
python -m src.robot.calibrate
python -m src.robot.policy_runner fake     # runs the whole program with no hardware; it should hold about 50 updates a second
python -m src.robot.run_trial --sensor lidar --controller policy --session 0 --run 00   # a practice run; session 0 is thrown away
```

`calibrate` goes through each step and SAVES every number it measures in `src/robot/calibration.json`.
`odometry.py`, `sensors.py`, `motors.py`, `hardware/params.py` and the simulation all read them from that one
file, so there is nothing to paste. You can also run one step on its own, for example
`python -m src.robot.calibrate odometry`. The other steps are `motors`, `lidar`, `sonar-dir`, `spin` and
`sonar-offset`. Run the three ultrasonic ones in that order (each one reads what the one before saved).

Then copy the file to the laptop and commit it, so it is kept and the simulation uses the same numbers.
On the laptop, in the repo folder:
```bash
scp -i ~/.ssh/id_ed25519_robot sheppcrafd@<the Pi's address>:robot/src/robot/calibration.json src/robot/
git add src/robot/calibration.json && git commit -m "Calibration from the robot" && git push
```
Then, on the Pi, `git checkout -- src/robot/calibration.json && git pull` (the pulled file is the same one).
`run_trial` warns about any value that has never been measured on the robot.

---

## 9. Laptop commands: simulator, CAD checks, tests

### Logs

Every Coaster command-line tool writes concise progress to the terminal and appends detailed,
timestamped records to `runs/logs/coaster.log`. The log rotates automatically, retaining five
1 MB files. Add `--log-level DEBUG` when diagnosing a problem, or set a custom destination with
`--log-file path/to/log.txt`.

These run in PowerShell on Windows. Background: [`simulation.md`](simulation.md).

### Laptop setup (once)

If you have not already done it in `BUILD.md` step 0.2, run this in PowerShell in the top folder:
```powershell
powershell -ExecutionPolicy Bypass -File setup-laptop.ps1
```
It installs Python if needed, makes the private Python workspace (`.venv-rl`), installs every package, and runs
the project's self-check. In each new PowerShell window, switch the workspace on first:
```powershell
.venv-rl\Scripts\Activate.ps1
```

### Simulate

Results are appended to `sim/results/rl_eval.csv` unless `--out` is given.

```bash
# standard evaluation: placed anywhere, any heading
python sim/rl/eval.py --sensor lidar      --course random --episodes 200
python sim/rl/eval.py --sensor ultrasonic --course random --episodes 200

# one fixed start pose, as a reference
python sim/rl/eval.py --sensor lidar      --course hero --episodes 60
python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

# mini course (10 by 6 ft, seven cones); use this mode for every benchmark run when mini is selected
python sim/rl/eval.py --sensor lidar      --mini-course --episodes 30 --pinned
python sim/rl/eval.py --sensor ultrasonic --mini-course --episodes 30 --pinned

# inspect either selected course in RANGE 3D
python sim/rl/eval.py --sensor lidar --mini-course --episodes 1 --pinned --view

python analysis/analyze.py sim/results/rl_eval.csv
```

`eval.py` uses one CPU core. To use several, run copies with non-overlapping
seeds and separate output files, then combine them:

```powershell
# 10 copies: 5 per sensor, 40 episodes each. Needs about 6 free cores and 4 GB of memory.
$jobs = foreach ($sensor in 'lidar', 'ultrasonic') {
  0..4 | ForEach-Object {
    Start-Process python -NoNewWindow -PassThru -ArgumentList "sim/rl/eval.py --sensor $sensor --course random --episodes 40 --seed0 $(10000 + $_*40) --out shard_${sensor}_$_.csv"
  }
}
$jobs | Wait-Process        # roughly 35 to 60 minutes; each file appears only when its copy finishes
python -c "import glob, pandas as pd; pd.concat(map(pd.read_csv, sorted(glob.glob('shard_*.csv')))).to_csv('sim/results/rl_eval.csv', index=False)"
python analysis/analyze.py sim/results/rl_eval.csv
```

One episode takes about 28 seconds, so 200 episodes per sensor take about 1.5 hours on a
single core. The split above brings the whole 400 down to roughly the time of 40.

On Linux or macOS:

```bash
for i in 0 1 2 3 4; do
  python sim/rl/eval.py --sensor lidar --course random \
    --episodes 40 --seed0 $((10000 + i*40)) --out shard_$i.csv &
done; wait
```

Each run prints the share of episodes that cleared, collided, left the arena,
timed out, or failed to localise. Record the numbers in the evaluation record before
any real runs.

`--course heldout` uses unseen cone layouts. The robot is given this course's
map, so it is expected to fail there; it is a stress test only.

### Check the build geometry

```powershell
python hardware/build_stl.py         # make the parts from hardware/cad/sensorbot.scad
python hardware/verify_fit.py        # fit, clearance, and sim-vs-CAD checks -> hardware/FIT_REPORT.md
python hardware/verify_assembly.py   # can it be put together in the build order? -> hardware/ASSEMBLY_REPORT.md
```

`build_stl.py` needs OpenSCAD 2025 or later on the PATH (or set `OPENSCAD`).
`verify_fit.py` needs `pip install trimesh manifold3d shapely`. Every check must
pass before printing, and after any change to `sensorbot.scad`, `kit_plate.scad`
or `params.py`.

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
