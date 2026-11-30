# Command reference

This is the quick, complete reference for running Coaster. Commands are grouped by where
they run. Start with the Raspberry Pi setup, then use the laptop, simulator, hardware, and
asset commands as needed. For the why and the physical steps behind a command, follow the
linked guides rather than guessing at hardware settings.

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

`radar.py`, calibration, physical trials, simulator evaluation, and analysis share these
logging options:

| Option | Meaning |
| --- | --- |
| `--log-level DEBUG|INFO|WARNING|ERROR` | Terminal and file logging threshold. Default: `INFO`. |
| `--log-file PATH` | Log destination. Default: `runs/logs/coaster.log`. |

Use [LiDAR radar instructions](../hardware/smoke-tests/lidar.md) or
[ultrasonic radar instructions](../hardware/smoke-tests/ultrasonic.md) for the physical
preflight checks.

### Sensor self-test

```bash
python -m src.robot.sensors --selftest <lidar|ultrasonic>
```

Prints front/left/right returns. It is useful before calibration and does not drive the wheels.

### Calibration

```bash
python -m src.robot.calibrate [all|odometry|motors|lidar|sonar-dir|spin|sonar-offset]
```

With no positional argument, all calibration steps run in order. Pick one step to repeat only
that measurement. Follow the prompts and copy the reported constants only after confirming the
measurement. More detail: [calibration and build checks](build-guide.md#7-check-the-build).

### Run one physical trial

```bash
python -m src.robot.run_trial --sensor <lidar|ultrasonic|fake> --session <id> --run <id>
```

Important options:

| Option | Meaning |
| --- | --- |
| `--controller policy|reflex` | Navigation controller. Default: `policy`; mini course requires it. |
| `--mini-course` | Use the fixed 10 ft × 6 ft course. |
| `--timeout SECONDS` | Maximum drive time. |
| `--lighting-lux N` | Record ambient lighting with the run. |
| `--view` | Serve RANGE 3D during the run at port 8080. |
| `--no-motor-feedback` | Disable encoder-based left/right correction for diagnosis only. |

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
| `--sensor lidar|sonar|ultrasonic` | RANGE 3D sensor model to evaluate. `sonar` is an alias for `ultrasonic`. |
| `--course hero|random|heldout` | Standard course mode. `hero` is fixed; `random` chooses valid starts; `heldout` is a stress mode. |
| `--mini-course` | Use the mini course; cannot be combined with `--course random` or `heldout`. |
| `--pinned` | Use the profile’s designated start pose. |
| `--seed0 N` | First reproducible random seed. |
| `--out PATH` | CSV destination; default `sim/results/rl_eval.csv`. |
| `--view` | Open a live RANGE 3D server for the run. |
| `--port N` | RANGE 3D server port; default `8080`. |
| `--motors` | Send the simulated command to physical motors. Requires `--view --wheels-up --episodes 1`; leave it off for simulation-only runs. |
| `--wheels-up` | Required confirmation when `--motors` is used. |
| `--max-v MPS`, `--max-w RAD_PER_S` | Physical-motor limits when `--motors` is used. |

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

Options: `--sensor lidar|sonar|ultrasonic`, `--episodes N`, `--seed N`,
`--course hero|random|heldout`, `--pinned`, and `--out PATH`. It writes a standalone
playback page, defaulting to `sim/rl/viewer.html`.

### Live RANGE playback

```powershell
python sim/rl/range_sim.py --sensor lidar
```

Options: `--sensor lidar|ultrasonic`, `--seed N`, `--course hero|random|heldout`,
`--speed FACTOR`, and `--port N`. Open `/3d` on the chosen port. This is playback of a
simulated run, not a physical-motor command.

## 5. Analysis

```powershell
python analysis/analyze.py [runs.csv]
```

| Option | Meaning |
| --- | --- |
| `runs.csv` | Input run table. Default: `../data/runs.csv` when run from `analysis/`; prefer `data/runs.csv` from the repository root. |
| `--sim-baseline PATH` | Add a simulator-versus-hardware panel from an `eval.py` CSV. |
| `--demo` | Generate a clearly labelled synthetic preview instead of using real results. |

The report is written to `analysis/summary.md`; charts go in `analysis/figures/`. See
[experiment design](experiment-design.md) for the metrics and controls.

## 6. CAD, printable parts, and documentation assets

```powershell
python hardware/build_stl.py [--jobs N]
python hardware/verify_fit.py
python hardware/verify_assembly.py
python hardware/wiring_diagram.py [--out PATH] [--schematic-out PATH]
python sim/render_course_map.py [--hero|--mini] [--seed N] [--out PATH]
```

- `build_stl.py` exports printable parts and accepts `--jobs N` to control parallel OpenSCAD work.
- `verify_fit.py` checks geometry and simulator/CAD agreement; `verify_assembly.py` checks build order.
- `wiring_diagram.py` regenerates the numbered sheet and system schematic used by [wiring.html](wiring.html).
- `render_course_map.py` generates a standard (`--hero`) or mini (`--mini`) course map. Without either,
  it uses a seeded generated layout.

These less-frequent asset commands regenerate the README/docs visuals from their sources:

```powershell
.venv-rl\Scripts\python.exe hardware/build_view_model.py
python hardware/render_coaster_banner.py
python hardware/render_assembly_reference.py
```

Run the model builder first when CAD or bought-part geometry changes; the other two scripts render
from the same RANGE 3D model. See [hardware documentation](../hardware/README.md).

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
