# Training the two policies for real

Do this on the laptop (Miryam), CPU only. Background: `docs/rl.md` (what the
policy is) and `docs/course.md` (what it's trained on). Every command in one
place: **[`docs/commands.md`](commands.md)**.

> This page tracks the code, not a frozen recipe. `sim/rl/ladder_log.md` is the
> full run-by-run history of what was tried and why — read it if a run isn't
> behaving the way this page describes.

---

## 0. One-time setup

```bash
cd C:\Users\mwall\lidar-vs-ultrasonic
python -m venv .venv-rl
.venv-rl\Scripts\activate
pip install -r sim/rl/requirements-rl.txt
```

## 1. Train — identical recipe + seed for both

**Goal: the strongest policy this laptop can produce** — one that clears the
14-cone hero course **85–95%** of the time but *will still clip a cone now and
then*. That residual crash rate is not a failure; it is the quantity the
experiment measures. Same recipe for both sensors (the experiment compares
sensors, not training luck — `docs/experiment-design.md` §9).

```bash
python sim/rl/train.py --sensor lidar      --pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000 --tb runs/tb
python sim/rl/train.py --sensor ultrasonic --pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000 --tb runs/tb
```

The defaults ARE most of the recipe: `--hidden 384` (2-layer GRU), `--envs 48`,
`--seed 0`, γ 0.997. `--pretrain-loc` and `--curriculum-steps` are passed
explicitly above because the current recipe is a **two-phase** schedule (see
`docs/rl.md`): the first `--pretrain-loc` steps train the localisation-adjacent
aux losses only (plus a small policy signal), then full PPO takes over;
`--curriculum-steps` ramps spawn-position band + cone size to full difficulty.
Don't change these unless you're deliberately changing the recipe.

- **Throughput is hardware- and system-load-dependent.** This project has
  observed anywhere from ~100 to ~360 steps/s on the same laptop depending on
  what else is running. Don't plan around a specific ETA — watch the log.
- **Run them in parallel** (two processes). Training continues fine if you
  close any viewer window.
- **The course is always the hero course** — the exact 14 hero cone positions,
  the hero footprint (6.096 × 3.658 m), the hero goal. Per-episode course
  variation is one **cone size**, uniform across all 14, and the **spawn
  pose**. Spawn *heading* is fully random every episode, at every curriculum
  stage.
- **Difficulty curriculum** rides on `--curriculum-steps`, deterministic in
  step count, identical for both sensors, console `cur 0.00 → 1.00`. It widens
  the spawn *position* band — a goal-hugging patch at `cur 0` that grows
  linearly to the whole footprint by `cur 1.0` — together with cone size. At
  `cur 1.0` spawn position is fully random over the footprint (== eval/deploy).
- **Checkpointing:** once `cur` hits 1.0 the script rewrites `policy_<sensor>.pt`
  every time the 200-episode success rate hits a new high, so a run that dies
  late still leaves the strongest policy on disk. `policy_<sensor>_final.pt` is
  the final weights (comparison only); `.onnx` is exported from the best `.pt`.
  A rolling `policy_<sensor>_live.pt` is also written periodically — resume a
  killed run from it with `--resume`.

### Watch it

```bash
tensorboard --logdir runs/tb        # -> http://localhost:6006
```

What "learning" looks like: `collision` rate falls, `success` climbs toward
**0.85–0.95** as `cur` approaches 1.0, `ep_ret` climbs out of the negatives.
During the localisation pre-train phase, watch the `locP`/`locH`/`locS`/`locW`
columns instead — they track how well the network can currently recover its
own position/heading/heading-sign/wall-vs-cone read, before the full reward
signal is even active.

Offline viewers: `python sim/rl/view2d.py` (pygame desktop, `--follow` reloads
the `.pt` as it's rewritten) or `python sim/rl/view_web.py` (bakes episodes
into a shareable `sim/rl/viewer.html`). `python sim/rl/trainctl.py` is a small
control panel (pause/checkpoint/export/stop hotkeys) for a running trainer.

### If success plateaus well below 85% after the full step budget

This project's own `sim/rl/ladder_log.md` is the record of exactly this
happening, repeatedly, and what fixed it each time — read it before assuming
your run is broken in a new way. In short: localisation (position AND heading)
from a blind spawn in a near-rectangular room is the hard part; if `locP`
converges but `success` doesn't follow, the bottleneck has moved downstream of
perception, not upstream of it.

## 2. Evaluate — writes `sim/results/rl_eval.csv` (runs.csv schema)

```bash
# built hero course -- the pre-registered prediction for the 60 real runs
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300

# generalisation -- unseen generated course seeds. Target for BOTH: 85%+ hold-rate
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300 --course heldout
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300 --course heldout

# perfect-sim baseline (all DR off) -- the real-to-sim gap is measured against this
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 100 --pinned
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 100 --pinned

python analysis/analyze.py sim/results/rl_eval.csv
```

Each run prints `cleared / collision / out-of-bounds / timeout` rates. **Paste
those into your lab notebook before any real runs** — that is the
pre-registration. The bar for calling a policy done: ~85%+ `cleared` on
**both** `--course hero` and `--course heldout`.

## 3. Run it on the robot

### Get the policies onto the Pi

```bash
scp sim/rl/checkpoints/policy_lidar.onnx sim/rl/checkpoints/policy_ultrasonic.onnx \
    pi@robot.local:~/robot/sim/rl/checkpoints/
```

`policy_runner` needs `onnxruntime` + `numpy` on the Pi
(`pip install -r src/robot/requirements-pi.txt`).

### Calibrate first (once, on the built robot)

```bash
python -m src.robot.calibrate         # DRIVE_SPEED / trims (1 m in ~4 s straight); sensor forward-offset
```

Freeze the values it prints into `motors.py` / `sensors.py`.

### One run — deploy is BLIND, no spawn mark needed

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> --controller policy \
  --policy sim/rl/checkpoints/policy_<sensor>.onnx \
  --session N --run NN
```

- Plop the robot **anywhere** in the arena, any rotation — there is no marked
  spawn point or heading jig for the RL policy any more. `policy_runner`
  dead-reckons its odometry from a fixed power-on reference `(0,0,0)` and the
  policy localises itself from the scan against the known cone map.
  `--spawn X,Y,HEADING_DEG` still exists as an optional override if you want
  to seed the odometry reference at something other than `(0,0,0)`, but the
  normal procedure omits it.
- The robot runs the policy at ~50 Hz: read one `(bearing, range)` → dead-reckon
  its pose from the `(v, ω)` it commands (no encoders) → 235-number obs → ONNX →
  `(v, ω)` → motors.
- It stops on **held goal** (`cleared`), **off the taped footprint**
  (`out_of_bounds`), or **30 s** timeout; cone contact is scored from video. It
  appends one row to `data/runs.csv`; `collision` / `min_clearance_cm` /
  `reaction_dist_cm` stay blank — scored later from the overhead video, blind.

### Bench check before the first real run

```bash
python -m src.robot.policy_runner sim/rl/checkpoints/policy_lidar.onnx fake     # no hardware
python -m src.robot.run_trial --sensor lidar --controller policy \
  --policy sim/rl/checkpoints/policy_lidar.onnx --session 0 --run 00
```

Confirm it prints **~50 Hz** and the wheels respond smoothly.

## 4. Freeze

Once both policies eval well (85%+ hero and heldout) and dry-run at ~50 Hz:

```bash
git add -A && git commit -m "pilot frozen" && git tag pilot-frozen
```

Do **not** retrain either `.onnx` after this. Any retrain = restart data
collection.
