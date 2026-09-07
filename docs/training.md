# Training + deploying the controller

Do this on the laptop (Miryam), CPU only. Background: `docs/rl.md` (what the net
is and does), `docs/how-it-works.md` (the whole pipeline in plain words),
`docs/course.md` (the course). Every command in one place:
**[`docs/commands.md`](commands.md)**.

> **The controller is a hybrid** (2026-09-06). A neural net estimates pose and
> resolves the room's 180° fore/aft flip; a classical navigator drives (startup
> geometric self-locate → continuous scan-match drift correction → A* on the
> known 14 cones → pure-pursuit). **You train only the net's `loc` head**, by
> behaviour cloning. End-to-end PPO (`sim/rl/train.py`, `ppo.py`) never converged
> — 9 runs, all 0–5% — and is kept only as history
> ([`ITERATION_HISTORY.md`](ITERATION_HISTORY.md), `sim/rl/NIGHT_REPORT.md`,
> `sim/rl/ladder_log.md`).

---

## 0. One-time setup

```bash
cd C:\Users\mwall\lidar-vs-ultrasonic
python -m venv .venv-rl
.venv-rl\Scripts\activate
pip install -r sim/rl/requirements-rl.txt
```

## 1. Train the `loc` net — identical recipe for both sensors

```bash
python sim/rl/bc_pretrain.py --sensor lidar      --rounds 700 --workers 8 --out sim/rl/checkpoints/policy_lidar_bc.pt
python sim/rl/bc_pretrain.py --sensor ultrasonic --rounds 700 --workers 8 --out sim/rl/checkpoints/policy_ultrasonic_bc.pt
```

- **Only `--sensor` differs** — the experiment compares sensors, not training
  luck (`docs/experiment-design.md` §9).
- What it does: rolls a privileged A* + pure-pursuit expert (`sim/rl/expert.py`
  — true pose, training only, never exported) across `--workers` parallel sims
  and regresses the net's `action` mean onto the expert *plus* the
  `loc` / wall-classifier / fore-aft-sign losses against the sim's ground truth.
  The `action` clone just keeps the GRU seeing sensible trajectories; it is not
  used at deploy.
- **~35–50 min each on the laptop CPU.** Run the two in parallel (`--workers 4`
  each if you do). Throughput is load-dependent — watch the log, not a clock.
- **Checkpointing:** a checkpoint saves to `--out` every 40 rounds. It is
  **converged once `locP` < 0.15 and `locH` < 0.15** hold (usually ~round 100).
  Safe to Ctrl-C once they do.
- The course is always the hero course — the 14 hero cone positions, the hero
  footprint, the hero goal. Per-episode variation is one cone size (uniform)
  and the spawn pose (position + fully random heading).

### Watch it

The log line is `[bc <sensor>] round R/700  act_mse ...  locP ...  locH ...`.
`locP` = position-estimate error (room-normalised RMSE), `locH` = heading error
(mod-π), `act_mse` = imitation error. All three should fall and flatten within
~50–100 rounds. `greedy-clear` is a raw-net-drives probe — it stays near 0 and
that is expected (the net does not drive at deploy).

## 2. Evaluate the full hybrid — writes `sim/results/rl_eval.csv`

`--pose-source loc` = the deploy path (net flip + odom + `TrackingLocalizer` +
governor). `--fast` runs the net every 3rd sim step to speed eval only (no
deploy effect). `eval.py` runs episodes serially on ~1 core — **shard a big run
across cores** with staggered `--seed0` + separate `--out`, then sum:

```bash
for i in 0 1 2 3 4 5; do
  python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt --course random \
    --episodes 30 --pose-source loc --fast --seed0 $((10000+i*30)) --out /tmp/shard_$i.csv &
done; wait   # 180 episodes, full CPU, ~4 min
```

```bash
# built hero course -- the pre-registered prediction for the 60 real runs. Expect ~100% both.
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt      --course hero   --episodes 300 --pose-source loc --fast
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic_bc.pt --course hero   --episodes 300 --pose-source loc --fast

# deploy conditions: plopped anywhere / any rotation. Expect lidar ~86% / ultrasonic ~93%.
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt      --course random --episodes 300 --pose-source loc --fast
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic_bc.pt --course random --episodes 300 --pose-source loc --fast

# perfect-sim baseline (all DR off) -- the real-to-sim gap is measured against this
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar_bc.pt      --course random --episodes 100 --pose-source loc --pinned

python analysis/analyze.py sim/results/rl_eval.csv
```

- `--course heldout` is a **different** cone layout (~5%) and is **not** a
  deploy condition — the navigator + tracker use the known 14-cone map by design.
- Each run prints `cleared / collision / out-of-bounds / timeout`. **Paste those
  into your lab notebook before any real runs** — that is the pre-registration.
- The bar: `hero` ≥ 83% and `random` ≥ 83%, **both sensors**. (Measured, 6×
  sharded: hero 100% / 100%, random 85.6% / 93.3%.)

### RTSG gate — all must pass before the freeze

```bash
python sim/rl/check_obs_parity.py     # env obs == standalone build_obs, both sensors, 1e-6
python sim/rl/check_reward.py          # reward non-farmable, spawn band monotone
python sim/rl/check_nav_parity.py      # shared navigator/tracker/governor byte-identical eval<->robot
python hardware/verify_fit.py          # 37/37
```

## 3. Export + get onto the Pi

```bash
python sim/rl/export_onnx.py sim/rl/checkpoints/policy_lidar_bc.pt      sim/rl/checkpoints/policy_lidar.onnx
python sim/rl/export_onnx.py sim/rl/checkpoints/policy_ultrasonic_bc.pt sim/rl/checkpoints/policy_ultrasonic.onnx
# io must be {obs, h_in} -> {action, h_out, loc}, zero privileged tensors

scp sim/rl/checkpoints/policy_lidar.onnx sim/rl/checkpoints/policy_ultrasonic.onnx \
    pi@robot.local:~/robot/sim/rl/checkpoints/
```

`policy_runner` needs `onnxruntime` + `numpy` + `pigpio` on the Pi
(`pip install -r src/robot/requirements-pi.txt`).

## 4. Run it on the robot

### Calibrate first (once, on the built robot)

```bash
python -m src.robot.calibrate            # DRIVE_SPEED / trims; sensor forward-offset
python -m src.robot.odometry --selftest  # gyro bias null; push 1.00 m by hand -> reads 1.00 +/- 0.02
```

Freeze the printed values into `motors.py` / `sensors.py`; if the measured gyro
bias / wheel radius differ from the datasheet estimates, update
`sim/rl/env.py`'s `gyro_bias` / `enc_scale` and **re-run step 1** for the
affected sensor(s) (see `BUILD.md` §3.2).

### One run — deploy is BLIND, no spawn mark

```bash
python -m src.robot.run_trial \
  --sensor <lidar|ultrasonic> --controller policy \
  --policy sim/rl/checkpoints/policy_<sensor>.onnx \
  --session N --run NN
```

- Plop the robot **anywhere**, any rotation. On power-on it holds still ~1.6 s
  while the sensor sweeps, `SpinLocalizer` seeds the pose, then it drives.
- The loop at ~50 Hz: read one `(bearing, range)` → integrate the **measured**
  gyro + encoder motion → 238-number obs → ONNX (`action`, `h_out`, `loc`) →
  `loc[4]` flip → `TrackingLocalizer` drift correction → `navigator` A* +
  pure-pursuit → `(v, ω)` → motors.
- Stops on **held goal** (`cleared`), **off the taped footprint**
  (`out_of_bounds`), or **30 s** timeout; cone contact is scored from the
  overhead video, blind.

### Bench check before the first real run

```bash
python -m src.robot.policy_runner sim/rl/checkpoints/policy_lidar.onnx fake   # no hardware
```

Confirm it prints **~50 Hz** and the wheels respond smoothly.

## 5. Freeze

Once both eval well (`hero` and `random` ≥ 83%), the RTSG gate passes, and the
bench check runs at ~50 Hz:

```bash
git add -A && git commit -m "pilot frozen" && git tag pilot-frozen
```

Do **not** retrain either `.onnx` after this. Any retrain = restart data
collection.
