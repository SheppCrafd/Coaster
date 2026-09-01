# Reinforcement-learning policy

A recurrent neural-net policy is trained by RL to drive the robot through the
fixed course, on **two numbers per step** from whichever sensor is fitted. The
hand-coded reflex (`src/robot/avoidance.py`) stays as the **baseline** it's
measured against.

Everything trains on the laptop CPU — no GPU, no cloud. `sim/rl/`.

---

## The interface (identical for both sensors)

Every **1/50 s** the policy gets, and every **1/50 s** it emits:

| in  (`obs`, 5 numbers) | what |
|---|---|
| `bearing / 180` | current beam bearing, deg → [-1, 1] |
| `range / 350`   | its range, cm → [0, 1]  (1.0 = no echo) |
| `prev_v`, `prev_ω` | the policy's own last command (autoregressive; identical in sim & real, so it adds **no** sim-to-real gap) |
| `valid` | 1 if the beam returned something this step, else 0 |

| out (`action`, 2 numbers) | mapped to |
|---|---|
| `a₀ ∈ [-1, 1]` | forward speed `v = (a₀·0.5+0.5)·0.30 m/s` |
| `a₁ ∈ [-1, 1]` | turn rate `ω = a₁·2.2 rad/s` |

**Both sensors are single spinning beams:** the sonar's bearing is the real
AS5600 angle; the LiDAR is sampled at a *virtual* sweep bearing that advances
9°/step (`STREAM_SWEEP_DPS`), range = nearest LD19 point near that bearing. So the
two sensors are the same 2-number stream — the recurrent net has to integrate the
sweep over time into a sense of the scene. What still differs is pure transduction
physics (light vs. sound), which is the whole point.

---

## The network  (`sim/rl/net.py`)

```
obs(5) → MLP encoder [128,128] (LayerNorm+GELU) → GRU(128) → ┬─ policy head [128,128] → tanh → mean(2)  (+ learned log-std)
                                                             └─ value  head [128,128] → value(1)
```

~180k params at `--hidden 128` (bump to 256 → ~600k). The **GRU is the memory**
that turns a sweeping 1-beam stream into spatial awareness. <1 ms inference on a
Pi 4 → 50 Hz with margin. Trained → exported to a deterministic-actor **ONNX**
(`policy_<sensor>.onnx`, inputs `obs`,`h_in` → outputs `action`,`h_out`).

## The trainer  (`sim/rl/ppo.py`)

Recurrent **PPO** with truncated BPTT: 8 sequential 2-D sims, 256-step rollouts,
32-step BPTT chunks, GAE(0.95), clipped policy + value loss, entropy bonus. Pure
torch, no SB3. ~300 wall-steps/s on an i7-1355U → **500k steps ≈ 25 min**, 1M ≈
50 min, per policy.

## Reward  (`sim/rl/env.py`)

`+3·(progress toward the far edge)  −2·(0.15 − clearance)⁺  −0.01·(time)  −0.02·|ω|`,
then **−12 collision** (terminal) / **+12 cleared** (terminal). No wall-hugging
bonus, and `|ω|` is penalised, so the policy can't farm a sim-exploitable spin.

---

## Making the real-to-sim gap small

The 2-D sim (`sim/rl/world2d.py`) is deliberately transparent: every physical
number is explicit, so the gap is a question of *values*, not hidden engine
behaviour. The policy trains **across the whole spread** of these, resampled
every episode (from `sim/domain_randomization.py` + extra rolls), so it never
sees a "clean" world:

**Dynamics** — wheel-base ±6 %, motor gain, first-order motor lag, constant
heading veer (wheel-Ø mismatch), wheel-ground slip, control-rate 40–50 Hz with
±10 % per-step jitter, occasional 2–4× latency spike, battery sag drifting the
motor gain down over the episode.

**Course** — every obstacle: position jitter, yaw jitter, ±20 % size; **plus
4–14 random clutter boxes** scattered in the arena margins (sometimes one mean
one on the route) with random pose/size — so the policy must navigate off the
course geometry, not a memorised clean room.

**Sensor** — per-episode mount bias (bearing + range offset = assembly
tolerance); per-step: range noise, dropout, **speed-scaled angular jitter**
(vibration: small when still, large when moving), range quantisation (LD19
15 mm), a **"freeze" glitch** (repeat the last reading), a **phantom near
reading** (ringing/multipath); and by what the beam hits — extra dropout off a
dark board (LiDAR), specular loss off the tilted board and absorption in the foam
(sonar).

**Setup** — start pose ±3 cm / ±3°, residual build-to-build mass gap.

Plus: the **recurrent** policy does implicit online system-ID (adapts to whatever
dynamics it's in); the obs/action interface is byte-identical sim ↔ robot; and
the **Gazebo** world (an independent 3-D physics engine) is a held-out transfer
check before the real robot.

`--pinned` turns *all* of this off → the "perfect sim" the transfer is measured
against.

---

## Run it

```bash
# 0. deps (laptop, once)
python -m venv .venv-rl && .venv-rl\Scripts\activate           # Windows
pip install -r sim/rl/requirements-rl.txt

# 1. train one policy per sensor  (~25-50 min each, CPU)
python sim/rl/train.py --sensor lidar      --steps 1000000 --tb runs/tb
python sim/rl/train.py --sensor ultrasonic --steps 1000000 --tb runs/tb
#   -> sim/rl/checkpoints/policy_lidar.pt + .onnx  (and ultrasonic)
#   watch:  tensorboard --logdir runs/tb

# 2. evaluate in sim  (writes sim/results/rl_eval.csv in the runs.csv schema)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300
python sim/rl/eval.py --policy ...policy_lidar.pt --pinned --episodes 100   # perfect-sim baseline
python analysis/analyze.py sim/results/rl_eval.csv

# 3. (optional) cross-check in Gazebo -- port the 50 Hz loop into avoider_node.py

# 4. deploy: copy policy_<sensor>.onnx to the Pi, then
python -m src.robot.run_trial --sensor lidar --controller policy \
    --policy sim/rl/checkpoints/policy_lidar.onnx --session 1 --run 01
```

## The experiment with RL

**Still one independent variable: sensor type.** The RL policy is the *fixed
controller* for the graded experiment — 30 runs LiDAR-RL + 30 runs sonar-RL, the
same 60-run design in `docs/experiment-design.md`, only with `--controller
policy` instead of the reflex. The trained `policy_lidar.onnx` and
`policy_ultrasonic.onnx` are frozen at the same moment the reflex is (`git tag
pilot-frozen`) and never retrained after.

- Headline: **LiDAR-RL vs. sonar-RL** collision rate / clearance — can a learned
  policy on a $25 spinning sonar match one on a $99 LiDAR after real-to-sim
  transfer?
- Report the **real-to-sim gap** per sensor: real result vs. the randomised-sim
  distribution (`rl_eval.csv`) vs. the `--pinned` baseline, and name the one
  randomised factor that most closes it.
- **Optional, out-of-competition:** a handful of reflex runs per sensor as a
  sanity reference ("does the learned policy actually beat three `if`
  statements?"). Not part of the 60 graded runs; keep it clearly separate in
  `LOG.md` so the one-variable design stays clean.
