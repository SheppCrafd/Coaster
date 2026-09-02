# Reinforcement-learning policy

A recurrent neural-net policy is trained by RL to drive the robot down the
**hero cone course** (`docs/course.md`) — the *same* course, reward, success/fail
rules and randomised spawn as the original `lekiwi_isaacsim` cone-nav task, with
whichever sensor is fitted feeding a 2-number beam stream. The hand-coded reflex
(`src/robot/avoidance.py`) stays as an out-of-competition sanity reference.

Everything trains on the laptop CPU — no GPU, no cloud. `sim/rl/`.

---

## The interface

Every **1/50 s** the policy gets `obs` (12 numbers) and emits `action` (2). It's
the original's obs — sensor **plus wheel odometry** — nothing privileged:

| in  (`obs`) | what |
|---|---|
| `bearing / 180`, `range / 350` | the spinning beam: current bearing (deg) and range (cm); range 1.0 = no echo |
| `valid` | 1 if the beam returned something this step, else 0 |
| `x`, `y` | robot position in the course frame, m — wheel odometry (integrated `(v,ω)`; the robot has no encoders, same as the sim) |
| `cos θ`, `sin θ` | robot heading |
| `vx`, `vy`, `ω` | body velocity (`vy ≡ 0`, unicycle) |
| `prev_v`, `prev_ω` | the policy's own last command (autoregressive) |

| out (`action`, 2 numbers) | mapped to |
|---|---|
| `a₀ ∈ [-1, 1]` | forward speed `v = (a₀·0.5+0.5)·0.30 m/s` |
| `a₁ ∈ [-1, 1]` | turn rate `ω = a₁·2.2 rad/s` |

The goal disc is **always** at the fixed far `+x` end of the course, so with its
own pose the policy learns "head down-course, around the cones" without ever
being told where the goal is. **Both sensors are single spinning beams:** the
sonar's bearing is the real AS5600 angle; the LiDAR is sampled at a *virtual*
sweep bearing (`STREAM_SWEEP_DPS ≈ 450°/s`) from a rolling LD19 cloud. Same
2-number stream — the recurrent net integrates the sweep over time; what differs
is transduction physics (light vs. sound), which is the whole point.

---

## The network  (`sim/rl/net.py`)

```
obs(12) → MLP encoder [128,128] (LayerNorm+GELU) → GRU(128) → ┬─ policy head [128,128] → tanh → mean(2)  (+ learned log-std)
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

## Reward + success/fail  (`sim/rl/env.py`) — the original's, term for term

| term | value | weight |
|---|---|--:|
| approach | `prev_dist_to_goal − dist_to_goal` (potential shaping, telescopes — no camping magnet) | 1.0 |
| success | one-shot, the step the whole footprint has been inside the goal disc **0.5 s** | 100.0 |
| cone contact | −1 per step in contact | 5.0 |
| action smoothness | `−Σ(Δaction)²` | 0.01 |

**Terminations:** cone contact = fail · robot centre leaves the 6.10 × 3.66 m
footprint (+0.1 m) = fail · footprint inside the 0.457 m goal disc held 0.5 s =
success · 30 s = timeout. No time cost, no clearance shaping, no yaw penalty —
exactly the four terms above.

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

**Course** — a **fresh course seed every episode** over the training space
`[0, 900k)` (`--course heldout` = `[900k, 1M)`, `--course hero` = the built
layout): footprint, 14 cone positions, spawn and heading all re-rolled and
flood-fill-validated as solvable. Plus a per-episode cone-position jitter
("didn't put it back exactly") and **6–16 clutter boxes** around the footprint.
So the policy navigates off geometry it has never seen, not a memorised room.

**Sensor (both)** — per-episode mount bias (bearing + range offset = assembly
tolerance); per-step: range noise, dropout, **speed-scaled angular jitter**
(vibration — small when still, large when moving; a fast in-place spin counts as
motion), a **"freeze" glitch** (repeat the last reading).

**LiDAR** — LD19 15 mm quantisation, a **multipath misread** (a valid return
reads falsely *close*, 0.1–0.6× true range), faint dropout off a cone.

**Ultrasonic** — beam half-angle re-rolled per episode (11–18°); **specular
dropout on every cone hit** (the whole course is specular-hostile for sonar);
multipath that either fakes a near reading on a miss or makes a real one read
*long*; a **ringing dead-zone** that drops sub-3–6 cm reads; **CR-servo spin-rate
+ rev-to-rev wobble**; **AS5600 angle-read error**; speed-of-sound range scaling
with room temperature.

**Setup** — start pose ±3 cm / ±3°, residual build-to-build mass gap.

Plus: the **recurrent** policy does implicit online system-ID (adapts to whatever
dynamics it's in); the obs/action interface is byte-identical sim ↔ robot; and
the **Gazebo** world (an independent 3-D physics engine) is a held-out transfer
check before the real robot.

`--pinned` turns *all* of this off → the "perfect sim" the transfer is measured
against.

---

## Run it

Full step-by-step (train → evaluate → run on the robot → freeze) is in
**[`docs/training.md`](training.md)**. Short version:

```bash
# 0. deps (laptop, once)
python -m venv .venv-rl && .venv-rl\Scripts\activate           # Windows
pip install -r sim/rl/requirements-rl.txt

# 1. train one policy per sensor  (~25-50 min each, CPU)
python sim/rl/train.py --sensor lidar      --steps 1000000 --tb runs/tb
python sim/rl/train.py --sensor ultrasonic --steps 1000000 --tb runs/tb
#   -> sim/rl/checkpoints/policy_lidar.pt + .onnx  (and ultrasonic)
#   watch:  tensorboard --logdir runs/tb

# 2. evaluate in sim  (default --course hero = the built layout; writes rl_eval.csv)
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_lidar.pt      --episodes 300
python sim/rl/eval.py --policy sim/rl/checkpoints/policy_ultrasonic.pt --episodes 300
python sim/rl/eval.py --policy ...policy_lidar.pt --pinned --episodes 100        # perfect-sim baseline
python sim/rl/eval.py --policy ...policy_lidar.pt --course heldout --episodes 300 # generalisation
python analysis/analyze.py sim/results/rl_eval.csv

# 3. (optional) cross-check in Gazebo Harmonic on Ubuntu -- runs the SAME .onnx
#    on the 14-cone hero world (python sim/gen_arena_sdf.py first; needs onnxruntime):
#    ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 \
#        policy:=$PWD/sim/rl/checkpoints/policy_lidar.onnx gz_extra:='-s --headless-rendering '

# 4. deploy: copy policy_<sensor>.onnx to the Pi, then (spawn from the run sheet)
python -m src.robot.run_trial --sensor lidar --controller policy \
    --policy sim/rl/checkpoints/policy_lidar.onnx --spawn 1.35,3.28,0 --session 1 --run 01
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
