# Command reference

This is the quick, complete reference for running Coaster. Commands are grouped by where
they run. Start with the Raspberry Pi setup, then use the laptop, simulator, hardware, and
asset commands as needed. For the why and the physical steps behind a command, follow the
linked guides rather than guessing at hardware settings.

## Reading an option list

Every supported command entry point is listed below with every argument it parses, including
its default. For commands built with `argparse`, `-h` and `--help` also print the same list
from the installed code. A command shown without brackets or an option table takes no arguments.

## 1. Raspberry Pi setup first

These steps are required before any command that reads a physical sensor or drives the robot.
They start from a Windows PowerShell window in the repository root.

1. Write Raspberry Pi OS Lite (64-bit) to the microSD card with Raspberry Pi Imager. Enable
   SSH, configure Wi-Fi, and set the hostname to `robot`. The detailed steps are in the
   [build guide](build-guide.md#1-set-up-the-raspberry-pi).
2. Power the Pi, wait for it to join the network, then run the installer:

   ```powershell
   powershell -ExecutionPolicy Bypass -File pi\install.ps1
   ```

   The script creates an SSH key, configures the Pi, installs the project, and runs a check.
   Supply `-User <pi-user>` to skip the user-name prompt.
3. Connect later with:

   ```powershell
   ssh -i "$env:USERPROFILE\.ssh\id_ed25519_robot" -o IdentitiesOnly=yes <pi-user>@robot.local
   ```

4. On the Pi, start every robot command from the project directory and activate its environment:

   ```bash
   cd ~/robot
   source .venv/bin/activate
   ```

Use `bash verify.sh` on the Pi to recheck the installed services and hardware prerequisites.
For optional key-only hardening, see [Pi security setup](build-guide.md#13-turn-off-password-login-optional-once-the-key-works).

## 2. Laptop environment

Run these from the repository root on Windows.

```powershell
powershell -ExecutionPolicy Bypass -File setup-laptop.ps1
.venv-rl\Scripts\Activate.ps1
```

`setup-laptop.ps1` creates `.venv-rl`, installs simulation, analysis, CAD, and test
dependencies, and runs the test suite. Activate the environment again in each new PowerShell
window. See the [build checklist](../BUILD.md#phase-0-get-ready) for prerequisites.

## 3. Hardware diagnostics on the Pi

### Flat live radar

```bash
PYTHONPATH=src python hardware/smoke-tests/radar.py <lidar|ultrasonic>
```

Open `http://robot.local:8080` from a device on the same network. This reads the selected
sensor and shows its flat radar/map view; it does **not** command the drive motors.

| Option | Meaning |
| --- | --- |
| `sensor` | Required positional sensor selection: `lidar` or `ultrasonic`. |
| `--log-level DEBUG|INFO|WARNING|ERROR` | Terminal and file logging threshold. Default: `INFO`. |
| `--log-file PATH` | Log destination. Default: `runs/logs/coaster.log`. |

Use [LiDAR radar instructions](../hardware/smoke-tests/lidar.md) or
[ultrasonic radar instructions](../hardware/smoke-tests/ultrasonic.md) for the physical
preflight checks.

### Sensor self-test

```bash
python -m src.robot.sensors --selftest <lidar|ultrasonic|fake>
```

Prints front/left/right returns. It is useful before calibration and does not drive the wheels.
`fake` exercises the display path without a physical sensor.

### Calibration

```bash
python -m src.robot.calibrate [all|odometry|motors|lidar|sonar-dir|spin|sonar-offset]
```

With no positional argument, all calibration steps run in order. Pick one step to repeat only
that measurement. Follow the prompts and copy the reported constants only after confirming the
measurement. More detail: [calibration and build checks](build-guide.md#7-check-the-build).

| Option | Meaning |
| --- | --- |
| `step` | Optional positional step: `all`, `odometry`, `motors`, `lidar`, `sonar-dir`, `spin`, or `sonar-offset`. Default: `all`. |
| `--log-level DEBUG|INFO|WARNING|ERROR` | Logging threshold. Default: `INFO`. |
| `--log-file PATH` | Log destination. Default: `runs/logs/coaster.log`. |

### Run one physical trial

```bash
python -m src.robot.run_trial --sensor <lidar|ultrasonic|fake> --session <id> --run <id>
```

Important options:

| Option | Meaning |
| --- | --- |
| `--sensor lidar|ultrasonic|fake` | Required sensor selection. `fake` is software-only. |
| `--session ID` | Required session identifier written to the results row. |
| `--run ID` | Required run identifier written to the results row. |
| `--controller policy|reflex` | Navigation controller. Default: `policy`; mini course requires it. |
| `--mini-course` | Use the fixed 10 ft × 6 ft course. Default: off. |
| `--timeout SECONDS` | Maximum drive time. Default: `120.0` seconds. |
| `--lighting-lux N` | Record ambient lighting with the run. Default: `0`. |
| `--view` | Serve RANGE 3D during the run at port 8080. |
| `--no-motor-feedback` | Disable encoder-based left/right correction for diagnosis only. |
| `--log-level DEBUG|INFO|WARNING|ERROR` | Logging threshold. Default: `INFO`. |
| `--log-file PATH` | Log destination. Default: `runs/logs/coaster.log`. |

`--sensor fake` is for software checks; it does not use a physical distance sensor. The command
prompts for safety and run metadata, then appends a row to `data/runs.csv`. See the
[run procedure](procedure.md).

### Direct full-loop diagnostic

```bash
python -m src.robot.policy_runner [lidar|ultrasonic|fake] [SECONDS]
```

This is a short direct check of localization, planning, and the control loop. With no
arguments it uses `fake` for 6 seconds. It is a diagnostic rather than a recorded trial:
it does not ask for run metadata or write `data/runs.csv`.

## 4. Simulation and viewers on the laptop

### Evaluate simulated episodes

```powershell
python sim/rl/eval.py --sensor <lidar|sonar|ultrasonic> --episodes N
```

Main options:

| Option | Meaning |
| --- | --- |
| `--sensor lidar|sonar|ultrasonic` | Required RANGE 3D sensor model. `sonar` is an alias for `ultrasonic`. |
| `--episodes N` | Positive number of episodes. Default: `200`. |
| `--course hero|random|heldout` | Standard-course mode. Default: `hero`; `random` chooses valid starts and `heldout` is a stress mode. |
| `--mini-course` | Use the mini course. Default: off. Cannot combine with `--course random` or `heldout`. |
| `--pinned` | Use the profile’s designated start pose. Default: off. |
| `--seed0 N` | First reproducible random seed. Default: `10000`. |
| `--out PATH` | CSV destination. Default: `sim/results/rl_eval.csv`. |
| `--view` | Open a live RANGE 3D server for the run. Default: off. |
| `--port N` | RANGE 3D server port. Default: `8080`. |
| `--motors` | Send simulated commands to physical motors. Default: off. Requires `--view --wheels-up --episodes 1`; leave it off for simulation-only runs. |
| `--wheels-up` | Required confirmation when `--motors` is used. Default: off. |
| `--max-v MPS` | Physical-motor speed limit used with `--motors`. Default: `0.06` m/s. |
| `--max-w RAD_PER_S` | Physical-motor turn-rate limit used with `--motors`. Default: `0.35` rad/s. |
| `--log-level DEBUG|INFO|WARNING|ERROR` | Logging threshold. Default: `INFO`. |
| `--log-file PATH` | Log destination. Default: `runs/logs/coaster.log`. |

For one fully simulated LiDAR run in RANGE 3D:

```powershell
python sim/rl/eval.py --sensor lidar --course hero --episodes 1 --pinned --view
```

Open `http://localhost:8080/3d`. See [simulation](simulation.md) and the
[mini-course guide](mini-course.md) for interpretation and reproducible batches.

### Replay simulated episodes in a browser

```powershell
python sim/rl/view_web.py --sensor lidar --episodes 4
```

| Option | Meaning |
| --- | --- |
| `--sensor lidar|sonar|ultrasonic` | Sensor model. Default: `lidar`; `sonar` is an alias for `ultrasonic`. |
| `--episodes N` | Positive number of replays. Default: `4`. |
| `--seed N` | Optional reproducible seed. Default: a new random seed. |
| `--course hero|random|heldout` | Course mode. Default: `hero`. |
| `--pinned` | Use the profile’s designated start pose. Default: off. |
| `--out PATH` | Standalone playback page. Default: `sim/rl/viewer.html`. |

### Live RANGE playback

```powershell
python sim/rl/range_sim.py --sensor lidar
```

| Option | Meaning |
| --- | --- |
| `--sensor lidar|ultrasonic` | Sensor model. Default: `lidar`. |
| `--seed N` | Seed for the replay course. Default: `10000`. |
| `--course hero|random|heldout` | Course mode. Default: `hero`. |
| `--speed FACTOR` | Playback multiplier; `2` is twice normal speed. Default: `1.0`. |
| `--port N` | RANGE 3D server port. Default: `8080`. |

Open `/3d` on the chosen port. This is playback of a simulated run, not a physical-motor command.

## 5. Analysis

```powershell
python analysis/analyze.py [runs.csv]
```

| Option | Meaning |
| --- | --- |
| `runs.csv` | Input run table. Default: `../data/runs.csv` when run from `analysis/`; prefer `data/runs.csv` from the repository root. |
| `--sim-baseline PATH` | Add a simulator-versus-hardware panel from an `eval.py` CSV. |
| `--demo` | Generate a clearly labelled synthetic preview instead of using real results. |
| `--log-level DEBUG|INFO|WARNING|ERROR` | Logging threshold. Default: `INFO`. |
| `--log-file PATH` | Log destination. Default: `runs/logs/coaster.log`. |

The report is written to `analysis/summary.md`; charts go in `analysis/figures/`. See
[experiment design](experiment-design.md) for the metrics and controls.

## 6. CAD, printable parts, and documentation assets

```powershell
python hardware/build_stl.py [--jobs N]
python hardware/build_plates.py
python hardware/verify_fit.py
python hardware/verify_assembly.py
python docs/figures/scripts/wiring_diagram.py [--out PATH] [--schematic-out PATH]
python sim/render_course_map.py [--hero|--mini] [--seed N] [--out PATH]
```

| Command | Options and defaults |
| --- | --- |
| `hardware/build_stl.py` | `--jobs N`: parallel OpenSCAD jobs. Default: half the available CPU count, never below `1`. |
| `hardware/build_plates.py` | No options. Arranges generated STLs on printable plates. |
| `hardware/verify_fit.py` | No options. Checks geometry and simulator/CAD agreement. |
| `hardware/verify_assembly.py` | No options. Checks the build order. |
| `docs/figures/scripts/wiring_diagram.py` | `--out PATH`: numbered wiring sheet, default `docs/figures/wiring_diagram.png`; `--schematic-out PATH`: wiring schematic, default `docs/figures/wiring_schematic.png`. |
| `sim/render_course_map.py` | `--seed N`: layout seed, default `0`; mutually exclusive `--hero` or `--mini`: fixed standard or mini course, default neither (seeded generated layout); `--out PATH`: PNG destination, default `course_map.png`. |

`wiring_diagram.py` regenerates the numbered sheet and system schematic used by
[wiring.html](wiring.html).

These less-frequent asset commands regenerate the README/docs visuals from their sources:

```powershell
.venv-rl\Scripts\python.exe hardware/build_view_model.py
python docs/figures/scripts/render_coaster_banner.py [--out PATH]
python docs/figures/scripts/render_assembly_reference.py [--out PATH]
```

Run the model builder first when CAD or bought-part geometry changes; the other two scripts render
from the same RANGE 3D model. `build_view_model.py` has no options.
`render_coaster_banner.py --out PATH` defaults to `docs/coaster-banner.png`;
`render_assembly_reference.py --out PATH` defaults to `docs/figures/robot_assembly.png`.
See [hardware documentation](../hardware/README.md).

### Simulator and documentation maintenance generators

These generate simulator assets or documentation figures. They are not needed to run a robot.

```powershell
python sim/domain_randomization.py [--n N] [--schema]
python sim/gen_urdf.py
python sim/gen_usd.py
python sim/gen_arena_sdf.py
python docs/figures/scripts/make_step_figures.py [--seed N] [--sensor lidar|sonar]
```

| Command | Options and defaults |
| --- | --- |
| `sim/domain_randomization.py` | `--n N`: print N sampled configurations, default `0`; `--schema`: print the parameter schema, default off. |
| `sim/gen_urdf.py` | No options. Regenerates the URDF robot description. |
| `sim/gen_usd.py` | No options. Regenerates the USD robot asset; requires the USD package. |
| `sim/gen_arena_sdf.py` | No options. Regenerates the Gazebo arena asset. |
| `docs/figures/scripts/make_step_figures.py` | `--seed N`: simulation seed, default `10000`; `--sensor lidar|sonar`: model for figures, default `lidar`. |

## 7. Tests and help

```powershell
python -m unittest discover -s tests
python sim/rl/eval.py --help
python -m src.robot.run_trial --help
```

Every command-line tool supports `--help`; use it to check the installed version’s exact defaults.
For component-specific checks, start at [hardware smoke tests](../hardware/smoke-tests/README.md).

## Related guides

- [Build checklist](../BUILD.md) — end-to-end build and benchmark flow.
- [Build guide](build-guide.md) — Pi, wiring, calibration, and operating detail.
- [Wiring reference](wiring.html) — schematic and all numbered wire connections.
- [Simulation guide](simulation.md) — model assumptions and evaluation workflow.
- [Mini course](mini-course.md) — compact-course setup and commands.
- [Procedure](procedure.md) — course setup, scoring, and safety.
