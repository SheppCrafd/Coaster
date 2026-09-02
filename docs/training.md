# Training the two policies for real

Do this on the laptop (Miryam), CPU only. Background: `docs/rl.md` (what the
policy is) and `docs/course.md` (what it's trained on). Every command in one
place: **[`docs/commands.md`](commands.md)**.

> **2026-09-02 — any policy trained before this date is stale; retrain both.**
> The observation is now 84 numbers (adds a persistent obstacle map — see
> `docs/rl.md`). The sim and `policy_runner` integrate at the same real measured
> `dt` (fixed an odometry/control-rate desync that made ultrasonic unlearnable).
> The arena is a sealed coroplast box (no clutter, no wall openings). Sonar
> specular-dropout on cones and the freeze glitch were removed. LiDAR beam widened
> to the real ±4° sample window.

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
python sim/rl/train.py --sensor lidar      --steps 4000000 --tb runs/tb --view
python sim/rl/train.py --sensor ultrasonic --steps 4000000 --tb runs/tb --view
```

The defaults ARE the recipe: `--hidden 256` (2-layer GRU), `--envs 32`,
`--seed 0`, γ 0.997, a 1.5M-step cone-size curriculum, LR + entropy annealed to
10%. Don't pass those unless you're deliberately changing them.

- **Throughput** is ~575–750 steps/s on the i7-1355U → **4M ≈ 1.9 h per policy**.
  With `--view` open on a single run, expect ~10–20% less.
- **Run them in parallel** (two processes) *or* drop `--view` for the sequential
  runs — sequential *with* `--view` overruns ~5 h. Training continues fine if you
  close the `--view` tab.
- **The course is always the hero course** — the exact 14 hero cone positions, the
  hero footprint (6.096 × 3.658 m), the hero goal. The only per-episode course
  variation is one **cone size**, uniform across all 14 (robustness to which cones
  you actually buy). Spawn `(x, y, heading)` is fully random every episode.
- **Difficulty curriculum** rides on that one lever: cones start small (~0.30–0.55×
  the hero cone → wide gaps), widening to ~0.55–1.60× by `--curriculum-steps`
  (default 1.5M). Deterministic in step count, identical for both sensors. Console
  prints `cur 0.00 → 1.00`. Expect a wobble in the numbers around step 1.5M when
  full-size cones arrive, then a recovery.
- **Checkpointing:** once `cur` hits 1.0 the script rewrites `policy_<sensor>.pt`
  every time the 200-episode success rate hits a new high, so a run that dies late
  still leaves the strongest policy on disk. `policy_<sensor>_final.pt` is the
  final weights (comparison only); `.onnx` is exported from the best `.pt`.

### Watch it

`--view` opens a live web dashboard ("Range") — a contact sheet of all 32 envs
plus a big scope, the training curve, and the odometry-vs-truth drift readout.
Poll-based, cannot freeze training, close the tab any time.

```bash
tensorboard --logdir runs/tb        # -> http://localhost:6006
```

What "learning" looks like: `collision` rate falls, `success` climbs out of 0 and
heads for **0.85–0.95**, `ep_ret` climbs out of the negatives. The leading
indicator in the first ~100k steps is the **collision rate dropping**.

Offline viewers: `python sim/rl/view2d.py` (pygame desktop, `--follow` reloads the
`.pt` as it's rewritten) or `python sim/rl/view_web.py` (bakes episodes into a
shareable `sim/rl/viewer.html`).

### If success plateaus below ~0.8 after 4M steps

- **Longer curriculum:** `--curriculum-steps 2000000`, and/or `--steps 6000000`.
- **Best-of-3 seeds:** train `--seed 0/1/2` for **each** sensor, pick the highest
  `--course heldout` success. 3× the time.

## 2. Evaluate — writes `sim/results/rl_eval.csv` (runs.csv schema)

```bash
# built hero course -- the pre-registered prediction for the 60 real runs
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300

# perfect-sim baseline (all DR off) -- the real-to-sim gap is measured against this
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 100 --pinned
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 100 --pinned

# generalisation -- unseen generated course seeds
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300 --course heldout
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300 --course heldout

python analysis/analyze.py sim/results/rl_eval.csv
```

Each run prints `cleared / collision / out-of-bounds / timeout` rates. **Paste
those into your lab notebook before any real runs** — that is the pre-registration.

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

### One run

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> --controller policy \
  --policy sim/rl/checkpoints/policy_<sensor>.onnx \
  --spawn X,Y,HEADING_DEG \        # this run's spawn mark, course frame (m, deg)
  --session N --run NN
```

- **`--spawn`** comes off the run-order sheet — set the robot on that taped mark
  with the heading jig. Omitted → `src/robot/course.EXAMPLE_SPAWN`.
- The robot runs the policy at ~50 Hz: read one `(bearing, range)` → dead-reckon
  its pose from the `(v, ω)` it commands (no encoders) → 84-number obs → ONNX →
  `(v, ω)` → motors.
- It stops on **held goal** (`cleared`), **off the taped footprint**
  (`out_of_bounds`), or **30 s** timeout; cone contact is scored from video. It
  appends one row to `data/runs.csv`; `collision` / `min_clearance_cm` /
  `reaction_dist_cm` stay blank — scored later from the overhead video, blind.

### Bench check before the first real run

```bash
python -m src.robot.policy_runner sim/rl/checkpoints/policy_lidar.onnx fake     # no hardware
python -m src.robot.run_trial --sensor lidar --controller policy \
  --policy sim/rl/checkpoints/policy_lidar.onnx --spawn 1.35,3.28,0 --session 0 --run 00
```

Confirm it prints **~50 Hz** and the wheels respond smoothly.

## 4. Freeze

Once both policies eval well and dry-run at ~50 Hz:

```bash
git add -A && git commit -m "pilot frozen" && git tag pilot-frozen
```

Do **not** retrain either `.onnx` after this. Any retrain = restart data
collection.
