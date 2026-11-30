# Simulation

This repository includes a 2-D simulation of the robot and arena. The simulation is in
`sim/rl/world2d.py`, and `sim/rl/eval.py` runs it. It runs the robot's own code for seeing, finding its position, and
planning (`src/robot/`). So the only thing that is simulated is the physical world: how the robot moves, how its sensors
work, and the course.

An experimental Gazebo Harmonic and ROS 2 package (`sim/ros2_ws/`) provides a separate 3-D
integration path. It does not use the active navigation stack and is not a validation target.

![Standard course used by the simulator](figures/course_map.png)

## Purpose

1. **Evaluate the active control stack.** Run the same perception, localization, and navigation
   modules against repeatable physical conditions.
2. **Characterize model-to-hardware differences.** Compare recorded hardware metrics with the
   corresponding simulated distributions to identify model assumptions that need calibration.

## Course profiles

Choose one profile before collecting a benchmark set and use it for both sensors. The **standard
course** is 20 by 12 ft with 14 cones and randomized valid start poses. The **mini course** is
10 by 6 ft with 7 cones and a marked fixed start pose. Both use the same 3 ft target, 120 s
driving limit, 10 s target hold, control stack, and sensor models. Use `--mini-course` for the
mini profile; otherwise `eval.py` uses the standard course.

## Rules of the design

**The same code runs in the simulation and on the robot.** The simulation imports `perception.py`, `localize.py`, `navigator.py`,
`footprint.py` and `obs_spec.py` from `src/robot/`. Nothing that controls the robot is written a second time.

**Every physical effect with a known value is modelled exactly.**

| Effect | How it is modelled |
|---|---|
| The shape of a cone | Each printed cone narrows towards the top: 101.6 mm across at the floor, 30 mm across at the top, and 228.6 mm tall. |
| The LiDAR's return off a cone | The cone's width at the height where the beam arrives: the sensor height, plus any tilt of the scanning level over the distance travelled. |
| The ultrasonic return off a cone | The nearest point of the cone's surface inside the beam, which on a smooth surface is also the point where the sound reflects straight back. If that point is below the beam's lower edge, the echo comes from where the lower edge meets the surface. |
| The robot's outline | The clear plate's real shape (everything on top of it stays inside it), the parts under the plate, both drive wheels, the caster, and (with the ultrasonic sensor fitted) the full circle swept by its spinning head (`src/robot/footprint.py`). |
| Touching a cone | Each part is tested at its own height against the cone's width there: the plate, the parts under it and the caster at their lowest points, each wheel slice by slice round its circular side, and the ultrasonic head at its lowest point. |
| Touching a wall | The full reach of the outline, at the current direction. |
| The sensor positions | Both sensors spin round the same axis, 83.5 mm ahead of the rear axle and 101 mm above the floor. The ultrasonic transducer circles 40 mm from that axis. |
| The blind slices | Each sensor's blind slice, measured from the 3D design by `hardware/verify_fit.py`, is blanked out in the same way in the simulation and in `src/robot/sensors.py`. |
| The wheel sensors | Whole counts per wheel, at the robot's calibrated counts per wheel turn, decoded the way `odometry.py` decodes them. |
| The gyro | 16-bit output (131 counts per degree per second), stopping at ±250 degrees per second, behind the MPU-6050's own 44 Hz smoothing filter. |
| Mixing the drive commands | The mixing and capping of wheel power from `motors.Drive.velocity`. So a hard turn while driving loses speed exactly as it does on the robot. |
| Timing | The simulation adds up the robot's movement and the sensor sweep over the same real loop time that the robot measures. |
| How often the ultrasonic data arrives | The ping thread in `sensors.py` sends a ping at least 30 ms after the last one, then waits for the echo's round trip (or the HC-SR04's time-out when there is no echo). Each distance is stored with the head's angle at the moment the ping was sent. The program reads the newest finished pair on every step, exactly as `sensors.py` does (see `src/robot/sensor_timing.py`). |
| How old the LiDAR data is | The LD19's head turns clockwise at its randomly varied speed. Each whole-degree slot holds the newest return caught there, taken from the robot's position at that moment, up to 0.3 s old, as `lidar_ld19.py` keeps them. |
| The limits of a run | The same 120 s time limit and 10 s hold in the target as the robot (`src/robot/course.py`). On both, the time limit starts when the robot starts to drive, after it has found its position. |
| Where the robot starts | Standard course: anywhere in the arena with the rear axle at least 20 cm from every cone edge, wall, and target edge, facing any direction. Mini course: its marked fixed start pose. See `docs/procedure.md`. |

`hardware/verify_fit.py` checks that the outline, the sensor positions, the part heights, the cone shape and the wheel-sensor
resolution in the simulation equal the 3D design's numbers in `hardware/params.py`. It fails if any of them drift apart.

**Everything that varies is randomised.** Values that differ from build to build, from run to run, or from moment to moment
are drawn fresh from `sim/domain_randomization.py` for every simulated run. (`python sim/domain_randomization.py --schema`
prints the whole table.)

| Group | What varies |
|---|---|
| LiDAR | distance noise (5 to 30 mm), missed returns (0.5 to 4%), readings that look falsely close because of a bounce (0.5 to 3%), faint returns off a cone's curved face (0 to 6%), angle shake (0.2 to 2°), head speed (7 to 12 turns a second), tilt of the scanning level (±1.5°), and the blind slice where the cable leaves it (0 to 3° to each side) |
| Ultrasonic | beam half-width (11 to 18°), echoes that bounce off two surfaces (2 to 12%), the dead zone close to the sensor (3 to 6 cm), head speed (0.9 to 1.6 turns a second) and its change from turn to turn (0 to 15%), error in the head's angle (0.3 to 3°), the speed of sound changing with the room temperature (±1.8%), and the blind slice behind the angle-sensor post (2.5 to 3.4° to each side) |
| Vibration | angle shake that grows with speed and turning, extra distance noise (0 to 10 mm), and wobble in where the sensor points (0 to 1.5°) |
| The drive | motor strength (0.93 to 1.08 after calibration), motor delay, the leftover sideways pull (±0.6° per second after trimming), floor grip and slipping, and the motor dead band |
| Position tracking | gyro scale error (±0.4%), leftover constant gyro offset, gyro noise, wheel-sensor scale error from the wheel-radius tolerance (±0.8%), and jitter at the wheel-sensor signal edges |
| Timing | delay of the control loop (20 to 90 ms), with occasional steps that are 2 to 4 times slower, and a loop rate of 40 to 50 steps a second |
| Build tolerances | sensor height (101 ± 5 mm), how far forward the sensor sits (83.5 ± 5 mm), the radius of the turning head (40 ± 3 mm), error in the starting direction, and the ±10 g weight difference between the builds |
| The course | error in where each cone is placed (±3 cm), and the wall position relative to the tape (0 to 3 cm) |
| Within a session | battery sag (the motors weaken by up to 10%) and floor dust (grip changes by up to 8%) |

Values of the kind `run` are drawn again for every run. Values of the kind `build` stay fixed for a block of ten runs, like
one physical assembly. Values of the kind `drift` build up gradually across that block.

Several of these ranges come from datasheets or from estimates, because the parts are not yet in hand. Once the robot is built, you
measure each one and narrow its range. `BUILD.md`, Phase 3 lists the measurements.

### What is deliberately not modelled

These are faults that mean the robot is broken, not just imperfect: the Pi restarting from motor current (the two power supplies are
separate), electrical interference from a bad ground, loose connectors, a dead sensor, and a battery run below 7.2 V (the procedure
forbids it). The fix for any of these is to repair the robot.

## Evaluation workflow

Run setup, evaluation, replay, and test commands from
[`build-guide.md`](build-guide.md#9-laptop-commands-simulator-cad-checks-tests). Save generated
CSV files with the configuration, seed range, and Git revision that produced them. The repository
does not present unversioned local outputs as benchmark results.

## Experimental Gazebo integration

`sim/ros2_ws/src/lekiwi_sim` is a Gazebo Harmonic and ROS 2 package with the same robot (made
from `hardware/params.py` by `sim/gen_urdf.py`) and the 14-cone course
(`sim/gen_arena_sdf.py`). Its controller node currently depends on an ONNX policy interface,
whereas the active evaluation stack is rule-based. Do not use this package for performance
claims until its controller has been brought onto the active interface.

This cross-check is optional and works only on Linux. Everything above runs on Windows. It needs Ubuntu 24.04 with ROS 2 Jazzy
(`ros-jazzy-ros-gz`), or Ubuntu 22.04 with ROS 2 Humble (`ros-humble-ros-gzharmonic`), with Gazebo Harmonic.

```bash
python sim/gen_urdf.py
source /opt/ros/$ROS_DISTRO/setup.bash
cd sim/ros2_ws && colcon build --packages-select lekiwi_sim && source install/setup.bash
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 gz_extra:='-s --headless-rendering '
```

The results are added to `sim/results/sim_runs.csv`, with the same columns as `data/runs.csv`.

`sim/worlds/arena.wbt` and `sim/controllers/` are archived Webots assets and are outside the
active evaluation path. `sim/lekiwi_bot.usda` is an OpenUSD model of the robot for Isaac Sim.
