# Command reference

Every command you need, in order. Detail lives in `docs/simulation.md`,
`docs/algorithm.md`, `docs/procedure.md`. Plain-language overview: `docs/how-it-works.md`.

> **The controller is fully classical — no neural network, no training step.**
> Perception (wall/cone classification) → localization (startup scan-match
> against the known room + cone map, incl. the 180° sign) → planning (A*,
> replanned every step) → steering. There is nothing to train; evaluate
> directly (see below). End-to-end learned navigation, and later a
> self-generated-motion fix for the 180° sign, were both tried and abandoned
> — the second proved mathematically impossible, not just measured to fail.
> Full story: [`iteration-history.md`](iteration-history.md).

---

## Laptop setup (once)

```bash
cd path/to/lidar-vs-ultrasonic
python -m venv .venv-rl
.venv-rl\Scripts\activate
pip install -r sim/rl/requirements-rl.txt
```

## Evaluate — writes `sim/results/rl_eval.csv`

```bash
# pre-registered prediction (built hero course) -- expect 100% both sensors
python sim/rl/eval.py --sensor lidar      --course hero --episodes 60
python sim/rl/eval.py --sensor ultrasonic --course hero --episodes 60

# deploy conditions: plopped anywhere / any rotation
python sim/rl/eval.py --sensor lidar      --course random --episodes 200
python sim/rl/eval.py --sensor ultrasonic --course random --episodes 200

# (--course heldout is a DIFFERENT cone layout, a generalization probe, NOT a deploy condition)

python analysis/analyze.py sim/results/rl_eval.csv
```

**Shard a big eval across cores** (`eval.py` runs episodes serially on ~1 core):
run N copies with staggered `--seed0` and separate `--out`, then sum the
cleared counts:

```bash
for i in 0 1 2 3 4 5; do
  python sim/rl/eval.py --sensor lidar --course random \
    --episodes 30 --seed0 $((10000 + i*30)) --out /tmp/shard_$i.csv &
done; wait
```

Paste the printed `cleared / collision / out-of-bounds / timeout /
localization_failed` rates into your lab notebook — that is the
pre-registration. Then `git tag pilot-frozen` and don't touch the pipeline
again.

## Watch it run — `sim/rl/view_web.py`

Bakes a handful of episodes into a single self-contained HTML page (the
"Range" scope): live sensor sweep, wall/cone classification, the cone map's
confidence building per-detection, localization confidence, and playback
controls. Useful for sanity-checking a build or a change before trusting the
numbers from a full `eval.py` batch.

```bash
python sim/rl/view_web.py --sensor lidar --episodes 20
# writes sim/rl/viewer.html (gitignored, regenerate any time) -- open it in a browser
```

`--course random|heldout` and `--seed` work the same as `eval.py`.

## (Optional) Gazebo cross-check — on Ubuntu

> **Not currently usable as-is.** `avoider_node.py` still targets the retired
> ONNX policy — it needs rework to call `perception.py` / `localize.py` /
> `navigator.py` directly, the same way `sim/rl/eval.py` does. Left here for
> when that's fixed.

```bash
python sim/gen_arena_sdf.py
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 \
    gz_extra:='-s --headless-rendering '
python3 analysis/analyze.py sim/results/sim_runs.csv
```

---

## Robot setup

```bash
# on the Pi, once
pip install -r src/robot/requirements-pi.txt

# no model file to copy -- the pipeline is plain code, copy the repo (or just src/)

# calibrate the drivetrain + sensor offsets, then FREEZE the printed values
python -m src.robot.calibrate
```

## Test the robot

```bash
# no hardware -- confirms the loop holds ~50 Hz with no model to load
python -m src.robot.policy_runner fake

# real sensor, wheels off the ground first
python -m src.robot.sensors --selftest lidar
python -m src.robot.sensors --selftest ultrasonic

# bench run (session 0 = throwaway) -- no --spawn needed, deploy is blind
python -m src.robot.run_trial --sensor lidar --controller policy --session 0 --run 00
```

## Real run

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> --controller policy \
  --session N --run NN
```

Plop the robot anywhere in the arena, any rotation — no marked spawn point.
Appends one row to `data/runs.csv`. `collision` / `min_clearance_cm` /
`reaction_dist_cm` are scored later from the overhead video, blind.
