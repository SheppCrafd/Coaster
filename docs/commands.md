# Command reference

The commands for simulation, calibration, and real runs, in the order you need
them. Background: [`simulation.md`](simulation.md), [`procedure.md`](procedure.md).

## Laptop setup (once)

```powershell
python -m venv .venv-rl
.venv-rl\Scripts\Activate.ps1        # Linux/macOS: source .venv-rl/bin/activate
pip install -r sim/rl/requirements-rl.txt
```

## Simulate

Results are appended to `sim/results/rl_eval.csv` unless `--out` is given.

```bash
# the real protocol: placed anywhere, any heading -- the pre-registered prediction
python sim/rl/eval.py --sensor lidar      --course random --episodes 200
python sim/rl/eval.py --sensor ultrasonic --course random --episodes 200

# one fixed start pose, as a reference
python sim/rl/eval.py --sensor lidar      --course hero --episodes 60
python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

python analysis/analyze.py sim/results/rl_eval.csv
```

`eval.py` uses one CPU core. To use several, run copies with non-overlapping
seeds and separate output files, then combine them:

```powershell
0..4 | ForEach-Object {
  Start-Process python -NoNewWindow -ArgumentList "sim/rl/eval.py --sensor lidar --course random --episodes 40 --seed0 $(10000 + $_*40) --out shard_$_.csv"
}
```

On Linux or macOS:

```bash
for i in 0 1 2 3 4; do
  python sim/rl/eval.py --sensor lidar --course random \
    --episodes 40 --seed0 $((10000 + i*40)) --out shard_$i.csv &
done; wait
```

Each run prints the share of episodes that cleared, collided, left the arena,
timed out, or failed to localise. Record the numbers in the lab notebook before
any real runs.

`--course heldout` uses unseen cone layouts. The robot is given this course's
map, so it is expected to fail there; it is a stress test only.

## Check the build geometry

```bash
python hardware/build_stl.py --plate-top 45.0   # render the parts from hardware/cad/sensorbot.scad
python hardware/verify_fit.py                   # fit, clearance, and sim-vs-CAD checks -> hardware/FIT_REPORT.md
```

`--plate-top` is the measured height of the chassis kit's acrylic plate (floor to
top face, 40-52 mm); it changes the turret shim. `build_stl.py` needs OpenSCAD
2025 or later on the PATH (or set `OPENSCAD`); `verify_fit.py` needs
`pip install trimesh manifold3d shapely`. Every check must pass before printing,
and after any change to `sensorbot.scad` or `params.py`.

## Watch simulated runs

```bash
python sim/rl/view_web.py --sensor lidar --episodes 20
```

Writes `sim/rl/viewer.html`, a self-contained playback page showing the sensor
sweep, wall/cone classification, the cone map, and localisation confidence.
`--course` and `--seed` work as in `eval.py`.

## Run the tests

```bash
python -m unittest discover -s tests
```

The suite needs only what the simulator needs (plus pandas and scipy for the
analysis tests, which skip without them). `pip install -r requirements-dev.txt`
adds hypothesis for the property tests; `HYP_N=2000` runs them harder.
It covers the LD19 driver against a fake serial port, the sim/robot timing and
sensor-delivery match, sensor angle conventions and calibration maths, the
analysis and run-log format, and the command-line argument checks.

## Robot setup (on the Pi, once)

```bash
pip install -r src/robot/requirements-pi.txt
python -m src.robot.calibrate
```

`calibrate` walks through each step and prints the constants to paste into
`odometry.py`, `motors.py`, `sensors.py`, and `hardware/params.py`. Steps can be
run on their own: `python -m src.robot.calibrate odometry` (also `motors`,
`lidar`, `sonar-dir`, `spin`, `sonar-offset`; run the three sonar steps in that
order).

## Test the robot

```bash
# the full pipeline with no hardware attached; confirms the loop holds about 50 Hz
python -m src.robot.policy_runner fake

# one sensor at a time, wheels off the ground
python -m src.robot.sensors --selftest lidar
python -m src.robot.sensors --selftest ultrasonic

# a practice run (session 0 is discarded)
python -m src.robot.run_trial --sensor lidar --controller policy --session 0 --run 00
```

## Real run

```bash
python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN
```

Place the robot by the rule in [`procedure.md`](procedure.md). The run appends
one row to `data/runs.csv`; `collision`, `min_clearance_cm`, and
`reaction_dist_cm` are scored later from the video.

## Gazebo cross-check (not yet current)

The Gazebo package's controller node still targets a retired controller and
needs updating before use ([`simulation.md`](simulation.md#gazebo-cross-check-not-yet-current)).

```bash
python sim/gen_arena_sdf.py
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 gz_extra:='-s --headless-rendering '
python analysis/analyze.py sim/results/sim_runs.csv
```
