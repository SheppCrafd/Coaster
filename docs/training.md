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

**Goal: the strongest policy this laptop can produce** — one that clears the
14-cone hero course most of the time but *will still clip a cone now and then*.
That residual crash rate is not a failure; it is the quantity the experiment
measures. Don't chase a perfect policy — chase the best one you can get in an
overnight run, on **the same recipe for both sensors** (the experiment compares
sensors, not training luck — `docs/experiment-design.md` §9).

```bash
# LiDAR   (~2-4 h on the i7-1355U)
python sim/rl/train.py --sensor lidar \
  --steps 4000000 --hidden 256 --envs 16 --seed 0 --tb runs/tb

# then ultrasonic  -- SAME flags, only --sensor changes  (~3-6 h: wider beam, lower control rate)
python sim/rl/train.py --sensor ultrasonic \
  --steps 4000000 --hidden 256 --envs 16 --seed 0 --tb runs/tb
```

Why these numbers:

| flag | value | effect |
|---|---|---|
| `--steps 4000000` | the big lever | 1M barely learns this course; 3-5M is where success settles. Overnight = free. |
| `--hidden 256` | ~600k params | more GRU capacity to hold the swept scene. Still < 1 ms inference on a Pi. ~2× slower to train. |
| `--envs 16` | wider batch | the sims run **sequentially** (no speed-up), but 16 parallel episodes give a steadier gradient on a hard, sparse-success course. |
| `--seed 0` | fixed | so the two sensors get the same start. |

- Run the two **sequentially** — the CPU is already saturated.
- The script saves **only at the end** (no mid-run checkpoint). If it dies,
  restart — or run smaller first (`--steps 1000000`) to get *a* policy in the
  bank, then the long run.
- Rough timing: `steps/s × wall-seconds = --steps`. Console prints `steps/s`
  every rollout; at `--hidden 256` expect ~150-350, so 4M ≈ 3-7 h.

### Watch it

```bash
tensorboard --logdir runs/tb        # -> http://localhost:6006
```

- `ep_ret` climbs out of the negatives and keeps rising.
- `success_rate` should reach **~0.85-0.95** on this course and flatten. That
  flat top is your stop point — a policy that clears ~9 runs in 10 in sim is
  "really good"; the last few percent is diminishing returns and partly just the
  course being genuinely hard.

### Want it even stronger (only if success plateaus below ~0.8 after 4M steps)

Best-of-3 seeds — train `--seed 0/1/2` for **each** sensor, then pick the one
with the highest `--course heldout` success (below). Reliable, but 3× the time.

Or add a **difficulty curriculum** (code change, mirrors the original task's
`anneal_course_difficulty`): in `sim/rl/env.py._configure`, start episodes with
~5 cones / a shorter footprint and ramp to the full 14 / full size over the first
~1M steps. This attacks the real blocker — early on, a fresh random 14-cone
course almost never yields a success for the policy to learn from. Do this for
both sensors identically or the comparison breaks.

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
