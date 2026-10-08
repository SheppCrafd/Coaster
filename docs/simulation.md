# Simulation

The experiment's predictions come from a 2-D simulator of this robot and arena,
`sim/rl/world2d.py`, driven by `sim/rl/eval.py`. It runs the robot's own
perception, localisation, and navigation code (`src/robot/`), so the only thing
simulated is the physical world: the robot's motion, its sensors, and the course.

A Gazebo Harmonic + ROS 2 package (`sim/ros2_ws/`) models the same robot in 3-D
as an independent cross-check. It has not yet been updated for the current
controller; see [Gazebo cross-check](#gazebo-cross-check-not-yet-current) below.

## What the simulator is for

1. **Prediction.** Before any real runs, the simulator's success rate, collision
   rate, and clearances for each sensor are recorded as the pre-registered
   prediction.
2. **Sim-to-real gap.** After the real runs, the real results are compared with
   the simulated distribution to show how far reality lands from the model and
   which modelled factor explains the difference.

## Design rules

**The same code runs in the simulator and on the robot.** The simulator imports
`perception.py`, `localize.py`, `navigator.py`, `footprint.py`, and `obs_spec.py`
from `src/robot/`. Nothing in the control path is reimplemented.

**Every physical effect with a known value is modelled exactly.**

| Effect | How it is modelled |
|---|---|
| Cone shape | Each printed cone is a frustum: 101.6 mm across at the floor, 30 mm at the top, 228.6 mm tall. |
| LiDAR return off a cone | The cone's radius at the height where the beam arrives: the sensor height plus any tilt of the scan plane over the distance travelled. |
| Ultrasonic return off a cone | The nearest point of the cone's surface inside the beam, which on a smooth surface is also the point of mirror reflection. When that point lies below the beam's lower edge, the echo comes from where the lower edge meets the surface. |
| Robot outline | The deck, both drive wheels, the caster, and, with the ultrasonic fitted, the full circle swept by its spinning head (`src/robot/footprint.py`). |
| Contact with a cone | Each part is tested at its own height against the cone's radius there: the deck and caster at their lowest point, each wheel slice by slice around its circular profile, the ultrasonic head at its lowest point. |
| Contact with a wall | The outline's full extent at the current heading. |
| Sensor positions | Both sensors spin about the same axis, 88 mm ahead of the rear axle; the ultrasonic transducer orbits 40 mm from that axis. |
| Self-occlusion | Each sensor's blind slice, measured from the CAD by `hardware/verify_fit.py`, is blanked identically in the simulator and in `src/robot/sensors.py`. |
| Wheel encoders | Whole counts per wheel at the robot's calibrated counts-per-revolution, decoded the way `odometry.py` decodes them. |
| Gyro | 16-bit output (131 counts per °/s), saturating at ±250 °/s, behind the MPU-6050's 44 Hz on-chip low-pass filter. |
| Drive mixing | The wheel-duty mix and clip from `motors.Drive.velocity`, so a hard turn while driving loses speed exactly as it does on the robot. |
| Timing | The simulator integrates odometry and the sensor sweep over the same real loop time the robot measures. |
| Ultrasonic data rate | the ping thread in `sensors.py`: a ping at least 30 ms after the last, then the echo's round trip (or the HC-SR04's no-echo timeout). Each range is stored with the rotor angle read when it was fired, and the controller reads the latest finished pair every step, exactly as `sensors.py` does (`src/robot/sensor_timing.py`). |
| LiDAR data age | The LD19's head turns clockwise at its randomised rotor speed; each whole-degree slot holds the newest return captured there, from the robot's pose at that moment, up to 0.3 s old, as `lidar_ld19.py` keeps them. |
| Run limits | The same 80 s timeout and 10 s goal hold as the robot (`src/robot/course.py`). The timeout starts when the robot starts driving, after its startup self-location, on both. |
| Start placement | Anywhere in the arena with the rear axle at least 20 cm from every cone edge, wall, and the goal circle, at any heading, as in `docs/procedure.md`. |

`hardware/verify_fit.py` asserts that the outline, sensor positions, part
heights, cone taper, and encoder resolution in the simulator equal the CAD
parameters in `hardware/params.py`, and fails if any drift.

**Everything that varies is randomised.** Values that differ between builds,
runs, or moments are drawn fresh from `sim/domain_randomization.py` every
simulated run (`python sim/domain_randomization.py --schema` prints the table):

| Group | Factors |
|---|---|
| LiDAR | range noise (5–30 mm σ), missed returns (0.5–4%), multipath misreads that read falsely close (0.5–3%), faint returns off a cone's curved face (0–6%), angular jitter (0.2–2°), rotor speed (7–12 Hz), scan-plane tilt (±1.5°), cable-exit blind slice (0–3° half-angle) |
| Ultrasonic | beam half-angle (11–18°), multipath echoes (2–12%), close-range dead zone (3–6 cm), turret speed (0.9–1.6 rev/s) and rev-to-rev wobble (0–15%), angle-encoder error (0.3–3°), speed of sound versus room temperature (±1.8%), encoder-post blind slice (3.2–4.3° half-angle) |
| Vibration | angular jitter that grows with speed and turn rate, extra range noise (0–10 mm), sensor-aim wobble (0–1.5°) |
| Drivetrain | motor gain (0.93–1.08 after calibration), motor lag, residual veer (±0.6°/s after trim), floor friction and slip, motor deadband |
| Odometry | gyro scale (±0.4%), residual gyro bias, gyro noise, encoder scale from wheel-radius tolerance (±0.8%), encoder edge jitter |
| Timing | control-loop latency (20–90 ms) with occasional 2–4× scheduler spikes; control rate 40–50 Hz |
| Build tolerances | sensor height (95 ± 5 mm), sensor forward offset (± 5 mm), turret radius (± 3 mm), start-heading error, the ±10 g mass gap between builds |
| Course | cone placement error (±3 cm), wall position relative to the tape (0–3 cm) |
| Within a session | battery sag (motor gain falls up to 10%) and floor dust (friction drifts up to 8%) |

`run` factors are redrawn every episode; `build` factors stay fixed for a block
of ten, like one physical assembly; `drift` factors ramp across that block.

Several of these ranges come from datasheets or estimates because the parts are
not yet in hand. Once the robot is built, each is measured and its range
narrowed; `BUILD.md` Phase 3 lists the measurements.

### Deliberately not modelled

Faults that mean the robot is broken rather than imperfect: a Pi brown-out from
motor current (the supplies are separate), electrical noise from a bad ground,
loose connectors, a dead sensor, a battery run below 7.2 V (the protocol forbids
it). The fix for any of these is to repair the robot.

## Results

| Test | LiDAR | Ultrasonic | What it measures |
|---|---|---|---|
| **Placed anywhere** (`--course random`) | **197/200 cleared (98.5%)**; 0 cone contacts, 2 wall contacts, 1 timeout (mean closest approach 17.0 cm) | **199/200 cleared (99.5%)**; 0 cone contacts, 0 wall contacts, 1 timeout (mean closest approach 17.7 cm) | The real protocol: started anywhere by the placement rule, any heading. This is the prediction for the 60 real runs. |
| **Fixed start** (`--course hero`) | **60/60 cleared** (mean closest approach 20.4 cm) | **60/60 cleared** (mean closest approach 20.4 cm) | One fixed start pose, as a reference. |
| **Different cone layout** (`--course heldout`) | ~5% | ~5% | A layout the robot was not given; measured before the Session 6 corrections. |

These results were produced on 2026-10-02 with the printed parts' real outline
(`hardware/params.py` `OUTLINE`, checked against the CAD by `verify_fit.py`) and
each sensor's real data timing: the HC-SR04's ping cycle and the
LD19's sample age (`src/robot/sensor_timing.py`). Placed anywhere uses seeds
10000-10199; the fixed start uses seeds 10000-10059. The ultrasonic's own
ping thread stamps each range with the rotor bearing at the moment of the ping,
and pings every 30 ms (or when the previous echo ends, if later), so every range
is paired with the bearing it was measured on.
Record them in the lab notebook as the prediction before any real runs.

## Running it

### Setup

```powershell
python -m venv .venv-rl
.venv-rl\Scripts\Activate.ps1        # Linux/macOS: source .venv-rl/bin/activate
pip install -r sim/rl/requirements-rl.txt
```

### Evaluate

```bash
# the real protocol: placed anywhere, any heading
python sim/rl/eval.py --sensor lidar      --course random --episodes 200
python sim/rl/eval.py --sensor ultrasonic --course random --episodes 200

# the fixed standard start, as a reference
python sim/rl/eval.py --sensor lidar      --course hero --episodes 60
python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

python analysis/analyze.py sim/results/rl_eval.csv
```

`eval.py` runs on one core. To use more, run several copies with different
`--seed0` values and separate `--out` files (see [`commands.md`](commands.md)).
Each run prints the share of episodes that cleared, collided, left the arena,
timed out, or failed to localise. Record these in the lab notebook before any
real runs; that is the pre-registration.

`--course heldout` uses a different cone layout. It is a stress test, not a
deploy condition: the robot is given the hero course's map, so it is expected to
fail there.

### Watch episodes

```bash
python sim/rl/view_web.py --sensor lidar --episodes 20
```

This writes `sim/rl/viewer.html`, a self-contained playback page showing the
sensor sweep, the wall/cone classification, the cone map, and localisation
confidence.

## Gazebo cross-check (not yet current)

`sim/ros2_ws/src/lekiwi_sim` is a Gazebo Harmonic + ROS 2 package with the same
robot (generated from `hardware/params.py` by `sim/gen_urdf.py`) and the 14-cone
course (`sim/gen_arena_sdf.py`). Its controller node, `avoider_node.py`, still
targets a retired neural-network controller and has not been run in a live
session. Before use it needs to call the current perception, localisation, and
navigation modules the way `sim/rl/eval.py` does. Version-sensitive spots are
marked `# VERIFY ON UBUNTU` in the node.

This cross-check is optional and Linux-only; everything above runs on Windows. Supported platform: Ubuntu 24.04 with ROS 2 Jazzy (`ros-jazzy-ros-gz`), or
Ubuntu 22.04 with ROS 2 Humble (`ros-humble-ros-gzharmonic`), with Gazebo
Harmonic.

```bash
python sim/gen_urdf.py
source /opt/ros/$ROS_DISTRO/setup.bash
cd sim/ros2_ws && colcon build --packages-select lekiwi_sim && source install/setup.bash
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 gz_extra:='-s --headless-rendering '
```

Results append to `sim/results/sim_runs.csv` with the same columns as
`data/runs.csv`.

`sim/worlds/arena.wbt` and `sim/controllers/` are an earlier Webots model of a
superseded three-obstacle course, kept for reference only. `sim/lekiwi_bot.usda`
is an OpenUSD model of the robot for Isaac Sim.
