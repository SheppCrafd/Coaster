# Training the two policies for real

Do this on the laptop (Miryam), CPU only, one policy at a time. Background:
`docs/rl.md` (what the policy is) and `docs/course.md` (what it's trained on).

---

## 0. One-time setup

```bash
cd C:\Users\mwall\lidar-vs-ultrasonic
python -m venv .venv-rl
.venv-rl\Scripts\activate
pip install -r sim/rl/requirements-rl.txt
```

## 1. Train — identical hyperparameters + seed for both

The experiment compares **sensors**, not training luck, so the only thing that
differs between these two commands is `--sensor` (`docs/experiment-design.md` §9).

```bash
# LiDAR   (~30-60 min on the i7-1355U)
python sim/rl/train.py --sensor lidar --steps 1000000 --seed 0 --envs 8 --tb runs/tb

# then ultrasonic  (slower: wider beam, lower control rate -- budget ~1-2 h)
python sim/rl/train.py --sensor ultrasonic --steps 1000000 --seed 0 --envs 8 --tb runs/tb
```

Each writes `sim/rl/checkpoints/policy_<sensor>.pt` **and** `policy_<sensor>.onnx`.

- Run them **sequentially** — 8 envs already saturates the CPU.
- The script saves **only at the end** (no mid-run checkpoint). Leave the terminal
  open; if it dies, restart the command.
- Rough timing: `steps/s x wall-seconds = --steps`. The console prints `steps/s`
  every rollout; expect ~300-600, so 1M steps ≈ 30-60 min for LiDAR, longer for
  ultrasonic.

### Watch it

Separate terminal:

```bash
tensorboard --logdir runs/tb        # -> http://localhost:6006
```

- `ep_ret` climbs out of the negatives and keeps rising.
- `success_rate` reaches **~0.8+** and plateaus — that's the stop signal.
- The console also prints `ep_ret / success / steps/s` every rollout.

### If success plateaus low

- More steps: `--steps 2000000`.
- Bigger net: `--hidden 256` (still CPU-fine, ~2x slower).
- Keep `--seed`, `--hidden`, `--steps` **identical** between the two sensors.

## 2. Evaluate — writes `sim/results/rl_eval.csv` (runs.csv schema)

```bash
# on the built hero course -- this is the pre-registered prediction for the 60 real runs
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300

# perfect-sim baseline (all noise off) -- the real-to-sim gap is measured against this
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 100 --pinned
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 100 --pinned

# generalisation -- unseen course seeds
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300 --course heldout
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300 --course heldout

python analysis/analyze.py sim/results/rl_eval.csv
```

Each run prints `cleared / collision / out-of-bounds / timeout` rates. **Paste
those into `LOG.md` before any real runs** — that is the pre-registration.

## 3. Run it on the robot

### Get the policies onto the Pi

```bash
# from the laptop, repo root
scp sim/rl/checkpoints/policy_lidar.onnx sim/rl/checkpoints/policy_ultrasonic.onnx \
    pi@robot.local:~/robot/sim/rl/checkpoints/
```

`policy_runner` needs `onnxruntime` + `numpy` on the Pi
(`pip install -r src/robot/requirements-pi.txt`).

### One run

Per `docs/procedure.md`, but the policy-specific parts:

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> \
  --controller policy \
  --policy sim/rl/checkpoints/policy_<sensor>.onnx \
  --spawn X,Y,HEADING_DEG \        # this run's spawn point, course frame, metres + degrees
  --session N --run NN
```

- **`--spawn`** comes off the run-order sheet — set the robot on that taped mark
  with the heading jig first. If omitted it uses `src/robot/course.EXAMPLE_SPAWN`.
- The robot runs the policy at **50 Hz**: read one `(bearing, range)` from the
  spinning sensor → dead-reckon its pose from the `(v, ω)` it commands (no wheel
  encoders — same open-loop odometry the sim trains on) → 12-number obs → ONNX →
  `(v, ω)` → motors.
- It stops itself on **held goal disc** (`cleared`), **off the taped footprint**
  (`out_of_bounds`), or the **30 s timeout**; cone contact is scored from video.
  It prints the outcome, the odometry end-pose, and the distance to the goal, then
  appends one row to `data/runs.csv`. `collision` / `min_clearance_cm` /
  `reaction_dist_cm` stay blank — scored later from the overhead video, blind.

### Quick bench check before the first real run

```bash
python -m src.robot.run_trial --sensor lidar --controller policy \
  --policy sim/rl/checkpoints/policy_lidar.onnx --spawn 1.35,3.28,0 --session 0 --run 00
```

Confirm it prints **~50 Hz** and the wheels respond smoothly. `--sensor fake`
runs the whole loop with no hardware.

## 4. Freeze

Once both policies eval well and dry-run on the robot at ~50 Hz:

```bash
git add -A && git commit -m "pilot frozen" && git tag pilot-frozen
```

Do **not** retrain either `.onnx` after this. Any retrain = restart data collection.
