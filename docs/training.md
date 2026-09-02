# Training the two policies for real

Do this on the laptop (Miryam), CPU only, one policy at a time. Background:
`docs/rl.md` (what the policy is) and `docs/course.md` (what it's trained on).

> **2026-09-02 — sim↔robot fidelity pass. Any policy trained before this is stale; retrain both.**
> The observation the net sees is now the **onboard dead-reckoned pose**, not ground
> truth — it drifts run-to-run exactly like `src/robot/policy_runner` (no encoders).
> The drivetrain now applies the real **differential wheel-duty clip** from
> `src/robot/motors` (`V_REF` 0.25 m/s, so `v` above ~0.25 is a dead zone that also
> kills turn authority — consider `V_MAX = V_REF` or a faster `V_REF` calibration).
> The taped footprint is **no longer a wall** — physical walls are a per-venue DR
> draw (`venue_wall_prob`), often absent. LiDAR miss/ghost rates retuned to a real
> LD19 (~4% miss on a cone, was ~35%). See `docs/experiment-design.md` if present.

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
- **The course is always the hero course.** Every training episode uses the exact
  14 hero cone positions, the hero footprint (6.096 × 3.658 m) and the hero goal.
  The *only* per-episode course variation is one **cone size**, uniform across all
  14 cones (the real build is 14 identical cones — this is robustness to which
  cones you actually buy). Spawn pose stays fully randomised. Each draw is
  re-validated for a clear path; unsolvable ones fall back to canonical hero.
- **Difficulty curriculum** rides on that one lever: cones start small (radius
  ~0.62–0.90× the 18″ hero cone → wider gaps), the size range widens to
  ~0.62–1.55× by `curriculum_steps` (500k). Deterministic in step count, identical
  for both sensors. Console prints `cur 0.00 -> 1.00`. Eval (`--course hero`) is
  always the canonical 0.127 m cones; `--course random`/`heldout` still use the
  generator and are now a pure generalisation probe the policy never trained on.
- **Checkpointing:** once `cur` hits 1.0 the script writes `policy_<sensor>.pt`
  every time the 200-episode success rate hits a new high, so a run that dies
  late still leaves the strongest policy on disk. The final weights are also
  saved next to it as `policy_<sensor>_final.pt` (for comparison only — `.onnx`
  is exported from the best `.pt`). Running smaller first (`--steps 1000000`) to
  bank *a* policy is still fine.
- **LR and entropy bonus anneal** linearly to 10% of their start value by the end
  (`lr_final_frac` / `ent_final_frac`) — damps the late-training oscillation the
  first run showed.
- Rough timing: `steps/s × wall-seconds = --steps`. Console prints `steps/s`
  every rollout; at `--hidden 256` expect ~150-350, so 4M ≈ 3-7 h.

### Watch it

Add `--view` to `train.py` for a live pygame window on env 0 (the current policy,
mid-training — stochastic, so you see exploration). Costs ~10% throughput; close
the window any time and training continues. Offline: `python sim/rl/view2d.py`
(desktop, `--follow` reloads the .pt as it's rewritten) or
`python sim/rl/view_web.py` (bakes a few episodes into a shareable `viewer.html`).

```bash
tensorboard --logdir runs/tb        # -> http://localhost:6006
```

- `ep_ret` climbs out of the negatives and keeps rising.
- `success_rate` should reach **~0.85-0.95** on this course and flatten. That
  flat top is your stop point — a policy that clears ~9 runs in 10 in sim is
  "really good"; the last few percent is diminishing returns and partly just the
  course being genuinely hard.

### History — why the curriculum exists

The first real attempt (`--sensor lidar --steps 4000000 --hidden 256 --envs 16
--seed 0`, no curriculum) never converged: success climbed to a ~9% ceiling by
~1.7M steps then sat in a limit cycle between ~1% and ~9% for the rest of the run,
finishing at ~5%, and the old "save only at the end" logic kept that final
downswing. Root cause: on a fresh random 14-cone course a fresh policy almost
never lands an early success, so the reward signal is too sparse to climb out of.
The curriculum, the anneals and best-so-far checkpointing above are the fix.

### Want it even stronger (only if success plateaus below ~0.8 after 4M steps)

- **Longer / slower curriculum:** `curriculum_steps` (500k) was never tuned against
  a real curve — bump it toward 1–1.5M, and/or push `--steps` to 6–8M.
- **Bias the spawn heading early** — `_hero_sized_layout` draws a fully random
  spawn heading, so the robot often starts facing away from the goal; narrowing
  that range at `cur≈0` and opening it to full by `cur==1` is the next big lever.
  Keep it identical for both sensors.
- **Best-of-3 seeds** — train `--seed 0/1/2` for **each** sensor, then pick the
  one with the highest `--course heldout` success (below). Reliable, 3× the time.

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
