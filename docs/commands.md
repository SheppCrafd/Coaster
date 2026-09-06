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
python sim/rl/train.py --sensor lidar      --pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000 --tb runs/tb
python sim/rl/train.py --sensor ultrasonic --pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000 --tb runs/tb
```

- Defaults are most of the recipe (hidden 384, 48 envs, seed 0). Don't override
  those; do pass `--pretrain-loc`/`--curriculum-steps` explicitly as shown —
  the current recipe is two-phase (see `docs/rl.md`).
- Run the two **in parallel**.
- Throughput is hardware/load-dependent (this project has seen ~100-360
  steps/s on the same laptop) — watch the log, don't plan around a fixed ETA.
- Output: `sim/rl/checkpoints/policy_<sensor>.pt` + `.onnx` (best),
  `..._final.pt`, and a rolling `..._live.pt` (resume a killed run with
  `--resume`).

## Watch a policy

```bash
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar.pt        # pygame, live
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar.pt --follow   # reload as it retrains
python sim/rl/view_web.py --policy sim/rl/checkpoints/policy_lidar.pt --episodes 4   # bakes sim/rl/viewer.html
python sim/rl/trainctl.py                                                  # control panel for a running trainer
```

## Evaluate — writes `sim/results/rl_eval.csv`

```bash
# pre-registered prediction (built hero course)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300

# generalisation (unseen generated seeds) -- target 85%+ on BOTH hero and heldout
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300 --course heldout
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300 --course heldout

# perfect-sim baseline (all randomisation off)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 100 --pinned
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 100 --pinned

python analysis/analyze.py sim/results/rl_eval.csv
```

Paste the printed `cleared / collision / oob / timeout` rates into your lab
notebook — that is the pre-registration. Then `git tag pilot-frozen` and never
retrain.

## (Optional) Gazebo cross-check — on Ubuntu

> **Not currently usable as-is.** `avoider_node.py` builds an older, smaller
> observation array than the current `policy_<sensor>.onnx` expects — it needs
> rework before this will run against the current policy. Left here for when
> that's fixed.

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
# no hardware — confirms the ONNX loads, the 235-number obs builds, the loop holds ~50 Hz
python -m src.robot.policy_runner sim/rl/checkpoints/policy_lidar.onnx fake

# real sensor, wheels off the ground first
python -m src.robot.sensors --selftest lidar
python -m src.robot.sensors --selftest ultrasonic

# bench run (session 0 = throwaway) -- no --spawn needed, deploy is blind
python -m src.robot.run_trial --sensor lidar --controller policy \
  --policy sim/rl/checkpoints/policy_lidar.onnx --session 0 --run 00
```

## Real run

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> --controller policy \
  --policy sim/rl/checkpoints/policy_<sensor>.onnx \
  --session N --run NN
```

Plop the robot anywhere in the arena, any rotation — no marked spawn point.
Appends one row to `data/runs.csv`. `collision` / `min_clearance_cm` /
`reaction_dist_cm` are scored later from the overhead video, blind.
