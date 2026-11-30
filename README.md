<p align="center">
  <img src="docs/coaster-banner.png" alt="Coaster: isometric black silhouette of the robot with its LiDAR module and eyes" width="100%">
</p>

<p align="center">
  <a href="LICENSE.md"><img alt="MIT License" src="https://img.shields.io/badge/license-MIT-111111"></a>
  <img alt="Python 3.11 or newer" src="https://img.shields.io/badge/Python-3.11%2B-111111?logo=python&logoColor=white">
  <img alt="Raspberry Pi platform" src="https://img.shields.io/badge/platform-Raspberry%20Pi-111111?logo=raspberrypi&logoColor=white">
  <img alt="LiDAR and ultrasonic sensors" src="https://img.shields.io/badge/sensors-LiDAR%20%2B%20ultrasonic-111111">
</p>

# Coaster

Coaster is an open mobile-robot platform for building, simulating, and evaluating obstacle-aware navigation with interchangeable LiDAR and ultrasonic sensor modules. The same navigation stack runs on a Raspberry Pi and in the simulator, so a run can move from a course map to hardware without changing the core logic.

**Tags:** `robotics` · `raspberry-pi` · `lidar` · `ultrasonic` · `simulation` · `navigation` · `computer-vision`

<table>
  <tr>
    <td width="50%"><img src="docs/figures/robot_assembly.png" alt="Coaster robot assembly render"><br><sub>Shared chassis with exchangeable sensor modules.</sub></td>
    <td width="50%"><img src="docs/figures/course_map.png" alt="Standard Coaster course map"><br><sub>Standard 20 ft × 12 ft course and goal.</sub></td>
  </tr>
</table>

## What it does

- Uses either an LD19 spinning LiDAR or HC-SR04 ultrasonic module on the same chassis.
- Finds its starting pose from walls and an asymmetric cone map before driving.
- Builds a cone map, plans around obstacles, and continuously replans while moving.
- Includes a 2D simulator, RANGE 3D viewer, real-hardware runner, radar diagnostic, reproducible analysis, CAD, printable parts, and wiring documentation.
- Supports the standard 20 ft × 12 ft arena and a compact 10 ft × 6 ft mini course.

## Start here

| I want to… | Go here |
| --- | --- |
| Build the robot from parts | [BUILD.md](BUILD.md) |
| Check wiring before power-on | [Wiring schematic and numbered sheet](docs/wiring.html) |
| Find any command and its options | [Command reference](docs/commands.md) |
| Run the simulation | [Simulation guide](docs/simulation.md) |
| Use the compact arena | [Mini-course guide](docs/mini-course.md) |
| Understand localization and planning | [How Coaster works](docs/how-it-works.md) |
| Run hardware checks one component at a time | [Hardware smoke tests](hardware/smoke-tests/README.md) |

## Quick start

### 1. Set up a development environment

```powershell
py -3.11 -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements-dev.txt
python -m unittest discover -s tests
```

### 2. Run a simulated course

```powershell
python sim/rl/eval.py --sensor lidar --course hero --episodes 10
python sim/rl/eval.py --sensor ultrasonic --mini-course --episodes 10 --pinned
```

Results are appended to `sim/results/rl_eval.csv`. Each command also writes timestamped operational events to `runs/logs/coaster.log`.

### 3. Watch the simulation

```powershell
python sim/rl/eval.py --sensor lidar --mini-course --episodes 1 --pinned --view
```

Open `http://localhost:8080/3d` while the run is active.

### 4. Inspect a physical sensor without driving

Run this on the Pi:

```bash
PYTHONPATH=src python hardware/smoke-tests/radar.py lidar
# or: PYTHONPATH=src python hardware/smoke-tests/radar.py ultrasonic
```

Open `http://robot.local:8080` from a device on the same network. This starts the flat radar diagnostic only; it does not command the motors.

## Courses

<table>
  <tr>
    <td width="50%"><img src="docs/figures/course_map.png" alt="Standard 20 foot by 12 foot course"><br><sub><b>Standard course.</b> A 20 ft × 12 ft arena with 14 cones and variable starts.</sub></td>
    <td width="50%"><img src="docs/figures/mini_course_map.png" alt="Mini 10 foot by 6 foot course"><br><sub><b>Mini course.</b> A 10 ft × 6 ft fixed-start arena with seven asymmetric cones.</sub></td>
  </tr>
</table>

The mini course uses a deliberately irregular layout. There is no unobstructed straight-line route to the target from every valid position, and the target area is kept clear of cones. See [the mini-course guide](docs/mini-course.md) for dimensions, setup, and commands.

## System overview

```text
sensor → perception → localization → cone map → path planner → motor command
             ↑             ↓                         ↓
        live radar     RANGE 3D                 simulator / hardware
```

The navigation loop runs at a 50 Hz target rate. It starts with a stationary sensor sweep, estimates pose from known arena geometry, and then fuses encoder and gyro measurements with cone and wall observations while it plans. The full explanation is in [How Coaster works](docs/how-it-works.md).

## Hardware and wiring

<p align="center">
  <a href="docs/wiring.html"><img src="docs/figures/wiring_schematic.png" alt="Coaster wiring schematic" width="100%"></a>
</p>

The [interactive wiring reference](docs/wiring.html) starts with the system schematic and follows it with the 48 numbered physical connections, including pin labels and wire colours. Use the [bill of materials](docs/bill-of-materials.md) and [build guide](docs/build-guide.md) together with it.

## Repository map

```text
docs/          build, course, simulation, wiring, and operating guides
hardware/      CAD, printable parts, shared dimensions, diagrams, smoke tests
src/robot/     hardware control, sensing, localization, planning, RANGE 3D
sim/           2D evaluation and visual simulation tools
analysis/      report and chart generation from run data
tests/         automated checks for shared logic and hardware interfaces
```

## Operational logs

Command-line tools write clear status to the terminal and rotate a durable file log at `runs/logs/coaster.log`. Use `--log-level DEBUG` for more detail or `--log-file path/to/log.txt` to choose a different destination. Run artifacts and logs stay local by default.

## Contributing and security

See [CONTRIBUTING.md](CONTRIBUTING.md) for setup and contribution checks, [SECURITY.md](SECURITY.md) for responsible disclosure, and [LICENSE.md](LICENSE.md) for the MIT license.
