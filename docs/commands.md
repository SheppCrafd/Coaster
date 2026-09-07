# Command reference

Every command you need, in order. Detail lives in `docs/training.md`,
`docs/rl.md`, `docs/procedure.md`. Plain-language overview: `docs/how-it-works.md`.

> **2026-09-06 — the controller is a hybrid.** End-to-end PPO never converged
> (0–5%). You now train only a small **localisation net** by behaviour cloning
> (`bc_pretrain.py`, ~40 min/sensor); the drift-correcting scan-match tracker +
> A* navigator are plain code. Train with:
> `python sim/rl/bc_pretrain.py --sensor <lidar|ultrasonic> --rounds 700 --workers 8 --out sim/rl/checkpoints/policy_<sensor>_bc.pt`
> (only `--sensor` differs; converged once `locP`<0.15 and `locH`<0.15, ~round 100).
> Evaluate the full hybrid with `--pose-source loc --fast` (see below). The
> `train.py` PPO block below is kept for the record — it never cleared >46%.

---

## Laptop setup (once)

```bash
cd C:\Users\mwall\lidar-vs-ultrasonic
python -m venv .venv-rl
.venv-rl\Scripts\activate
pip install -r sim/rl/requirements-rl.txt
```

## Train the localisation net — same recipe for both sensors

```bash
python sim/rl/bc_pretrain.py --sensor lidar      --rounds 700 --workers 8 --out sim/rl/checkpoints/policy_lidar_bc.pt
python sim/rl/bc_pretrain.py --sensor ultrasonic --rounds 700 --workers 8 --out sim/rl/checkpoints/policy_ultrasonic_bc.pt
```

- Only `--sensor` differs. Behaviour-clones a privileged A* expert; trains the
  `loc` head (pose + fore/aft sign). ~35–50 min each.
- A checkpoint saves every 40 rounds; it is **converged once `locP` < 0.15 and
  `locH` < 0.15** (usually by round ~100 — safe to stop early with Ctrl-C).
- Run the two **in parallel** (`--workers 4` each if you do).
- Output: `sim/rl/checkpoints/policy_<sensor>_bc.pt`. Then export and evaluate
  the full hybrid — see below.

<details><summary><b>Superseded:</b> the old end-to-end PPO recipe (do NOT use — never cleared &gt;46%)</summary>

```bash
python sim/rl/train.py --sensor lidar      --pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000 --tb runs/tb
python sim/rl/train.py --sensor ultrasonic --pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000 --tb runs/tb
```

Nine of these (R25–R33) plus behaviour cloning all plateaued 0–5% at full
difficulty — sparse-reward obstacle nav is a known-hard RL problem. The net is
now a **localisation front end only**; the driving is classical code. Every
approach tried, with results: [`ITERATION_HISTORY.md`](ITERATION_HISTORY.md).
Session narratives: `sim/rl/NIGHT_REPORT.md`.
</details>

## Watch a policy

```bash
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar_bc.pt        # pygame, live -- the REAL pipeline
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar_bc.pt --follow   # reload as it retrains
python sim/rl/view2d.py --policy sim/rl/checkpoints/policy_lidar_bc.pt --raw       # the IGNORED net-drives path (~5%)
python sim/rl/view_web.py --policy sim/rl/checkpoints/policy_lidar_bc.pt --episodes 4   # bakes sim/rl/viewer.html
```

The viewers now run the full deploy pipeline by default (net `loc` → sign flip →
`TrackingLocalizer` → A* navigator + governor) — the same thing `eval.py
--pose-source loc` scores. Best way to *see* the robot localise and thread the
cones with no hardware. `--raw` falls back to the net's ignored `action` head.

## Evaluate — writes `sim/results/rl_eval.csv`

```bash
# pre-registered prediction (built hero course) -- expect ~100% both sensors
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt      --course hero   --episodes 200 --pose-source loc --fast
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic_bc.pt --course hero   --episodes 100 --pose-source loc --fast

# deploy conditions: plopped anywhere / any rotation -- expect lidar ~86% / ultrasonic ~93%
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt      --course random --episodes 200 --pose-source loc --fast
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic_bc.pt --course random --episodes 100 --pose-source loc --fast

# (--course heldout is a DIFFERENT cone layout, ~5%, NOT a deploy condition)
# perfect-sim baseline: add --pinned

python analysis/analyze.py sim/results/rl_eval.csv
```

**Shard a big eval across cores** (`eval.py` runs episodes serially on ~1 core):
run N copies with staggered `--seed0` and separate `--out`, then sum the
cleared counts. e.g. 6× 30 episodes = 180, full CPU, ~4 min for lidar:

```bash
for i in 0 1 2 3 4 5; do
  python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt --course random \
    --episodes 30 --pose-source loc --fast --seed0 $((10000 + i*30)) --out /tmp/shard_$i.csv &
done; wait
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
# no hardware — confirms the ONNX loads, the 238-number obs builds, the loop holds ~50 Hz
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
