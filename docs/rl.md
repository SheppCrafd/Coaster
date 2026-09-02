# Reinforcement-learning policy

A recurrent neural-net policy is trained by RL to drive the robot down the
**hero cone course** (`docs/course.md`) with whichever sensor is fitted feeding a
single spinning `(bearing, range)` beam. The hand-coded reflex
(`src/robot/avoidance.py`) stays as an out-of-competition sanity reference.

Everything trains on the laptop CPU — no GPU, no cloud. `sim/rl/`.

Quick command reference: **[`docs/commands.md`](commands.md)**. Full runbook:
**[`docs/training.md`](training.md)**.

---

## The interface

Every control-loop tick (~50 Hz nominal) the policy gets `obs` (**84 numbers**)
and emits `action` (2). The obs is sensor + proprioception + a rolling map —
nothing privileged, no goal vector.

| in (`obs`) | count | what |
|---|--:|---|
| `bearing / 180`, `range / 1200`, `valid` | 3 | the current spinning-beam sample: bearing (deg), range (cm, ceiling 12 m), and 1 if it returned something |
| `x`, `y`, `cos θ`, `sin θ` | 4 | robot pose — **onboard dead-reckoned odometry** (integrated from the commanded `(v, ω)`; the robot has no wheel encoders), *not* ground truth. Drifts over a run. |
| `vx`, `vy`, `ω` | 3 | body velocity estimate (`vy ≡ 0`, unicycle) |
| `prev_v`, `prev_ω` | 2 | the policy's own last command (autoregressive) |
| obstacle map: `(x_body, y_body, present) × 24` | 72 | the **24 map points nearest the robot**, in the current body frame, from a map that keeps *every* point the beam has measured this episode (see below) |

| out (`action`, 2 numbers) | mapped to |
|---|---|
| `a₀ ∈ [-1, 1]` | forward speed `v = (a₀·0.5 + 0.5)·0.30 m/s` |
| `a₁ ∈ [-1, 1]` | turn rate `ω = a₁·2.2 rad/s` |

The goal disc is **always** at the fixed far `+x` end of the course; with its own
pose + the walls it maps, the policy learns "head down-course, around the cones"
without ever being told where the goal is.

### The persistent obstacle map (`src/robot/obs_spec.py`)

The beam is a single sweeping ray. Instead of feeding the net only the last few
hits, every valid `(bearing, range)` is projected to a world point (in the
dead-reckoning frame) and dropped into `ObstacleMap` — which **keeps every point
for the whole episode**, from reset to reset. A new hit within 12 cm of a known
point merges into it (a re-measurement) rather than adding a duplicate. The 24
obs slots hold the points nearest the robot right now — a local window on the
full map. So the policy can still "see" a wall it drove past ten seconds ago.

`obs_spec.py` — including `build_obs` and `ObstacleMap` — is imported by **both**
the training env (`sim/rl/env.py`) and the on-robot runner
(`src/robot/policy_runner.py`), so the 84 numbers are built by the exact same
code in sim and on hardware.

**Both sensors are single spinning beams.** The sonar's bearing is the real
AS5600 rotor angle; the LiDAR is sampled at a *virtual* sweep bearing
(`STREAM_SWEEP_DPS = 450°/s`) from a rolling LD19 cloud, taking the nearest
return within ±4° (matching `lidar_ld19.sample()`). Same 2-number stream — the
recurrent net integrates the sweep over time; what differs is transduction
physics (light vs. sound), which is the whole point.

---

## The network (`sim/rl/net.py`)

```
obs(84) → MLP encoder [256,256] (LayerNorm+GELU) → GRU(256, 2 layers) → LayerNorm → ┬─ policy head [256,256] → tanh → mean(2)  (+ learned log-std)
                                                                                     └─ value  head [256,256] → value(1)
```

~2.4M params at `--hidden 256`. The **GRU is the memory** that turns a sweeping
1-beam stream into spatial awareness. A few ms of inference on a Pi 4 → holds
50 Hz. Trained → exported to a deterministic-actor **ONNX**
(`policy_<sensor>.onnx`, inputs `obs`, `h_in` → outputs `action`, `h_out`).

## The trainer (`sim/rl/ppo.py`)

Recurrent **PPO** with truncated BPTT: 32 sequential 2-D sims, 256-step rollouts,
32-step BPTT chunks (the GRU state carries the whole episode at inference and is
reset only at real episode boundaries), GAE(0.95), γ 0.997, clipped policy +
value loss, annealed entropy bonus. Pure torch, no SB3. `torch.set_num_threads(1)`
— this net is dispatch-bound, so one thread trains fastest on the i7-1355U.
Sustained ~575–750 steps/s → **4M steps ≈ 1.9 h per policy**.

## Reward + success/fail (`sim/rl/env.py`) — three rules, nothing else

The policy never receives reward, in sim or on the robot; this only steers
training.

| rule | value |
|---|---|
| **closer** | `W_APPROACH · (prev_dist_to_goal − dist_to_goal)` — potential-based, telescopes, so circling nets ~0 and can't be farmed |
| **goal** | one-shot `+100` the step the whole chassis footprint has been inside the 0.457 m goal disc and **held 0.5 s** → episode is a SUCCESS, restarts |
| **contact** | touching a cone *or* leaving the taped area (into a wall) → episode is a FAILURE, restarts. No explicit penalty — forfeiting the future approach reward and the `+100` is cost enough. |

Plus a tiny `−0.01·Σ(Δaction)²` action-smoothness regulariser so the real motors
don't thrash. Timeout at 30 s.

---

## Making the real-to-sim gap ZERO

The 2-D sim (`sim/rl/world2d.py`) is deliberately transparent: every physical
number is explicit, so the gap is a question of *values*, not hidden engine
behaviour. The rule (`docs/experiment-design.md`): model **everything** a
correctly-built cheap robot really does; model **nothing** a broken one does, and
nothing that only exists as a sim artifact.

- **No privileged localisation.** The obs pose is the onboard dead-reckoned
  odometry, integrated byte-for-byte like `policy_runner` (raw command, fixed
  `motor_tau = 0.12`, no gain/veer/slip/wheel-clip). It drifts from truth exactly
  as the real robot's will.
- **One clock.** The sim steps true physics *and* odometry *and* the virtual
  LiDAR sweep by the **same real elapsed `dt`**; `policy_runner` measures its loop
  time with `perf_counter` and does the same. There is no fixed-rate assumption to
  desync (an earlier bug where the sim ran odometry at a hardcoded 50 Hz while
  physics ran at the jittered control rate is fixed — it was the reason ultrasonic
  wouldn't learn).
- **Real drivetrain.** `motors.Drive.velocity`'s differential wheel-duty clip is
  ported verbatim (`V_REF = 0.25`, `WHEEL_BASE_M = 0.15`) — flooring forward costs
  turn authority in sim exactly as it will on the robot. Plus motor deadband,
  skid-steer turn stiction and turn scrub.
- **The arena is a sealed 12×20 ft coroplast box** — a wall on all four sides at
  the taped boundary, no openings, nothing inside but the 14 cones.
- **Per-episode DR** (`sim/domain_randomization.py`, `--schema` prints the table):
  motor gain, motor lag, residual heading veer, friction/slip, control-rate
  40–50 Hz + jitter + latency spikes, battery sag; sensor mount bias, range noise,
  dropout, speed-scaled angular jitter, quantisation; LiDAR multipath-short +
  faint cone grazing loss; sonar wide-beam min-of-cone (±11–18°), multipath-long,
  transducer ring dead-zone, CR-servo spin-rate + wobble, AS5600 angle error,
  speed-of-sound vs temperature; setup pose ±3 cm/±3°.
- **Removed as over-pessimistic:** sonar specular-dropout on cones (a curved cone
  echoes off *some* facet at any angle) and the sonar "freeze glitch" (the encoder
  is read fresh every loop — only the range can be stale, which gpiozero models
  naturally).

The **course** is always the hero layout; the only per-episode variation is one
uniform cone size (all 14 equal), widened by the curriculum. Spawn `(x, y,
heading)` is fully random every episode.

`--pinned` turns all DR off → the "perfect sim" the transfer is measured against.

---

## The experiment with RL

**One independent variable: sensor type.** The RL policy is the fixed controller —
30 runs LiDAR-RL + 30 runs sonar-RL, the 60-run design in
`docs/experiment-design.md`, with `--controller policy`. `policy_lidar.onnx` and
`policy_ultrasonic.onnx` are frozen at the same moment (`git tag pilot-frozen`)
and never retrained.

- Headline: **LiDAR-RL vs. sonar-RL** collision rate / clearance — can a learned
  policy on a $25 spinning sonar match one on a $99 LiDAR after transfer?
- Report the **real-to-sim gap** per sensor: real result vs. the randomised-sim
  distribution (`rl_eval.csv`) vs. the `--pinned` baseline.
- Optional, clearly separate in your lab notebook: a few reflex runs per sensor — does the
  learned policy actually beat three `if` statements?
