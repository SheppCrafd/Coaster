# Command reference

Every command you need, in order. Detail lives in `docs/training.md`,
`docs/rl.md`, `docs/procedure.md`.

---

## Laptop setup (once)

```bash
cd C:\Users\mwall\lidar-vs-ultrasonic
python -m venv .venv-rl
.venv-rl\Scripts\activate
pip install -r sim/rl/requirements-rl.txt
```

## Train — same recipe for both sensors

```bash
python sim/rl/train.py --sensor lidar      --steps 4000000 --tb runs/tb --view
python sim/rl/train.py --sensor ultrasonic --steps 4000000 --tb runs/tb --view
```

- Defaults are the recipe (hidden 256, 32 envs, seed 0, 1.5M curriculum). Don't override.
- Run the two **in parallel**, or drop `--view` — sequential + `--view` overruns ~5 h.
- ~575–750 steps/s → **~1.9 h per policy**. Watch: `tensorboard --logdir runs/tb`.
- Output: `sim/rl/checkpoints/policy_<sensor>.pt` + `.onnx` (best), `..._final.pt`.

## Watch a policy

```bash
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar.pt        # pygame, live
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar.pt --follow   # reload as it retrains
python sim/rl/view_web.py --policy sim/rl/checkpoints/policy_lidar.pt --episodes 4   # bakes sim/rl/viewer.html
```

## Evaluate — writes `sim/results/rl_eval.csv`

```bash
# pre-registered prediction (built hero course)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300

# perfect-sim baseline (all randomisation off)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 100 --pinned
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 100 --pinned

# generalisation (unseen generated seeds)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300 --course heldout
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300 --course heldout

python analysis/analyze.py sim/results/rl_eval.csv
```

Paste the printed `cleared / collision / oob / timeout` rates into your lab notebook — that
is the pre-registration. Then `git tag pilot-frozen` and never retrain.

## (Optional) Gazebo cross-check — on Ubuntu, runs the same `.onnx`

```bash
python sim/gen_arena_sdf.py
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 \
    policy:=$PWD/sim/rl/checkpoints/policy_lidar.onnx gz_extra:='-s --headless-rendering '
python3 analysis/analyze.py sim/results/sim_runs.csv
```

---

## Robot setup

```bash
# on the Pi, once
pip install -r src/robot/requirements-pi.txt

# copy the frozen policies over (from the laptop)
scp sim/rl/checkpoints/policy_lidar.onnx sim/rl/checkpoints/policy_ultrasonic.onnx \
    pi@robot.local:~/robot/sim/rl/checkpoints/

# calibrate the drivetrain + sensor offsets, then FREEZE the printed values
python -m src.robot.calibrate
```

## Test the robot

```bash
# no hardware — confirms the ONNX loads, the 84-number obs builds, the loop holds ~50 Hz
python -m src.robot.policy_runner sim/rl/checkpoints/policy_lidar.onnx fake

# real sensor, wheels off the ground first
python -m src.robot.sensors --selftest lidar
python -m src.robot.sensors --selftest ultrasonic

# bench run (session 0 = throwaway)
python -m src.robot.run_trial --sensor lidar --controller policy \
  --policy sim/rl/checkpoints/policy_lidar.onnx --spawn 1.35,3.28,0 --session 0 --run 00
```

## Real run

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> --controller policy \
  --policy sim/rl/checkpoints/policy_<sensor>.onnx \
  --spawn X,Y,HEADING_DEG \        # off the run-order sheet, course frame (m, deg)
  --session N --run NN
```

Appends one row to `data/runs.csv`. `collision` / `min_clearance_cm` /
`reaction_dist_cm` are scored later from the overhead video, blind.
