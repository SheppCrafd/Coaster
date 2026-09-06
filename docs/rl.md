# Reinforcement-learning policy

A recurrent neural-net policy is trained by RL to drive the robot to the fixed
goal disc on the **hero cone course** (`docs/course.md`), from a **blind plop
anywhere in the arena, any rotation, no known start pose**, with whichever
sensor is fitted feeding a single spinning `(bearing, range)` beam. It has to
localise itself from geometry alone. The hand-coded reflex
(`src/robot/avoidance.py`) stays as an out-of-competition sanity reference.

Everything trains on the laptop CPU — no GPU, no cloud. `sim/rl/`.

Quick command reference: **[`docs/commands.md`](commands.md)**. Full runbook:
**[`docs/training.md`](training.md)**.

> **This doc tracks the code, not a fixed spec.** The obs layout, network, and
> reward numbers below are pulled from `src/robot/obs_spec.py` / `sim/rl/net.py`
> / `sim/rl/env.py` as they stand; the full history of *why* each piece is
> shaped this way is `sim/rl/ladder_log.md`. If a run changes one of these
> files, re-check this page before trusting it.

---

## The interface

Every control-loop tick (~50 Hz nominal) the policy gets `obs` (**235 numbers**,
`OBS_DIM` in `src/robot/obs_spec.py`) and emits `action` (2). Nothing
privileged reaches the obs — no true pose, no goal-relative bearing computed
for it; just the sensor stream, its own dead-reckoned odometry, and the fixed,
known course geometry (goal + 14 cones), same as a human reading a floor plan.

| in (`obs`) | slots | what |
|---|--:|---|
| current beam sample | 3 | `bearing/180`, `range/BEAM_MAX_M`, `valid` (1.0 = echo) |
| turn since power-on | 2 | `cos(dyaw)`, `sin(dyaw)` |
| dead-reckoned pose | 4 | `ox/COURSE_LEN_X`, `oy/COURSE_WID_Y`, `cos(oyaw)`, `sin(oyaw)` — **onboard odometry**, integrated from the commanded `(v, ω)` (no wheel encoders); seeded `(0,0,0)` at power-on, drifts over a run, *not* ground truth |
| body velocity | 2 | `v_est`, `omega_est` |
| own last command | 2 | `prev_v`, `prev_omega` |
| goal, room frame | 2 | fixed known constant (`GOAL_XY`, normalised) |
| 14 cones, room frame | 28 | fixed known constants (`CONES_XY`, normalised) — the map the policy matches its scan against |
| the range scan | `3 × N_BINS = 192` | `N_BINS = 64` odom-world bearing bins, each `[range/BEAM_MAX_M, age/AGE_CAP, edge_score]` — a **persistent, un-throttled** scan (every step's live sample lands in its own bin; a bin ages toward "stale" until refreshed). `edge_score` is a deterministic per-bin "how isolated is this hit" cue (0 = smooth/wall-like, 1 = sharply isolated/cone-like), computed from range values already in the scan — no privilege, identical on sim and hardware |

`15 + 28 + 3×64 = 235 = OBS_DIM`.

| out (`action`, 2 numbers) | mapped to |
|---|---|
| `a₀ ∈ [-1, 1]` | forward speed `v = (a₀·0.5 + 0.5)·0.30 m/s` |
| `a₁ ∈ [-1, 1]` | turn rate `ω = a₁·2.2 rad/s` |

**Both sensors are single spinning beams**, and the scan-binning is the exact
same function for both (`obs_spec.build_obs`) — the sonar's bearing is the real
AS5600 rotor angle; the LiDAR is sampled at a *virtual* sweep bearing
(`LIDAR_STREAM_SWEEP_DPS = 450°/s`) from a rolling LD19 cloud, taking the
nearest return within ±4° (matching `lidar_ld19.sample()`). What differs is
transduction physics (light vs. sound) and how fast a full sweep actually
refreshes every bin — which is the whole point of the comparison.

`obs_spec.py` — `build_obs`, `new_scan` — is imported by **both** the training
env (`sim/rl/env.py`) and the on-robot runner (`src/robot/policy_runner.py`),
so the 235 numbers are built by the exact same code in sim and on hardware.
There is no separate obstacle-point-cloud slot any more — the binned scan
carries that information directly.

---

## The network (`sim/rl/net.py`)

```
obs(235) --split--> proprio[0:43] --> MLP[128,96] ---------------------------+
                     scan[43:235]  --> ScanEncoder (3x circular Conv1d)      |
                                        |-> pooled(96) ----------------------+
                                        |-> per-token conv features           |
                                        |-> wall/cone classifier (LEARNED,   |
                                        |   real perception, exported)        |
                                        v                                     |
                                    LandmarkAttn (cross-attention: scan       |
                                    tokens query cone+goal+corner+wall map,   |
                                    weighted by range/edge/cone-probability)  |
                                        |-> lm(64) ----------------------------+
                                                                               v
                                                                     fuse[H,H] -> z
z -> 2-layer GRU(H) + residual skip -> LayerNorm -> ┬─ policy head [H,H] -> tanh -> mean(2) (+ learned log-std)
                                                     ├─ value  head [H,H] -> value(1)
                                                     └─ aux head [H,H,H] -> room<->odom transform (5)
                                                        [PRIVILEGED, TRAINING ONLY -- never in ActorOnnx]
```

Default `hidden = 384` → **~2.78M params**. The GRU is the memory that fuses
the sweeping beam + the scan-matching signal into spatial awareness over time.
A few ms of inference on a Pi 4 → holds 50 Hz. Trained → exported to a
deterministic-actor **ONNX** (`policy_<sensor>.onnx`, inputs `obs`, `h_in` →
outputs `action`, `h_out`).

**Two things live in the encoder that are worth calling out:**
- The **wall/cone classifier** (a small linear head on the scan-encoder's
  per-token features) is trained with a privileged loss (ground truth from the
  simulator's own beam-cast: did this ray hit a cone or a wall) but its
  *computation* only ever touches the scan — so unlike the aux head, it runs
  in the exported policy at inference too. It's real perception trained with
  labels, not a training-only crutch.
- The **aux head** predicts the room↔odom transform (translation + heading
  mod-π + a forward-sign bit) from privileged ground truth, purely to shape
  the shared encoder during training. It is never in `ActorOnnx`, never
  exported — the real-to-sim gap from this head is exactly zero because it
  simply isn't part of the deployed graph.

## The trainer (`sim/rl/ppo.py`)

Recurrent **PPO** with truncated BPTT: `num_envs = 48` sequential 2-D sims,
`GAE(λ=0.92)`, `γ = 0.997`, clipped policy + value loss, annealed entropy
bonus (`ent_coef = 0.02`). Pure torch, no SB3. `torch.set_num_threads(1)` —
this net is dispatch-bound, so one thread trains fastest on a CPU-only laptop.

**Two-phase schedule**, controlled by `--pretrain-loc N`: the first `N`
absolute steps train the aux/wall-classifier losses only (plus a small
`0.25×` policy/value/entropy signal so the acting-but-untrained policy still
gives the scan diverse room coverage to learn from); after that, the full PPO
loss takes over. `--curriculum-steps` ramps spawn-position band + cone size
from goal-hugging to the whole footprint over that many steps (default
`1,200,000`); spawn heading is fully random at every stage.

Throughput is **hardware- and system-load-dependent** (observed anywhere from
~100 to ~360 steps/s across this project's own runs on the same laptop) — do
not treat any single steps/s number as a promise; watch the live log instead.

## Reward + success/fail (`sim/rl/env.py`)

The policy never receives reward, in sim or on the robot; this only steers
training. Built so **no non-success trajectory can net a positive return** —
approach shaping is a potential function, kept in full on every ending (no
refund), so it always telescopes to bounded net progress toward the goal.

| term | value | when |
|---|--:|---|
| `W_APPROACH` | 6.0 | every step: `prev_dist_to_goal − dist_to_goal` (potential shaping). Telescopes over an episode to `W_APPROACH·(gd₀−gd_T)` = net goalward progress: a closed loop nets ~0, a stall-timeout nets negative, dominated by a real success |
| `W_SUCCESS` | 100.0 | one-shot, the step the whole chassis footprint has been inside the goal disc **held 0.5 s** |
| `W_COLLIDE` | 10.0 | one-shot at episode end — chassis rectangle touches a cone **or** a perimeter wall |
| `W_TIME` | 0.002 | every step (a 30 s timeout ≈ −0.06 from this term alone — small; the timeout's real cost is the *unrecovered* approach shaping) |
| `W_IDLE` | 0.06 | every step the robot is nearly stopped and **not** in the goal disc — makes freezing the worst outcome. (Every early recipe collapsed into a "freeze for 30 s" basin; this is the fix.) |
| `W_INGOAL` | 0.40 | ratchet: paid only when the consecutive in-disc hold count hits a **new episode max** (caps at `hold_req × W_INGOAL`) |
| `W_ENTER` | 12.0 | one-shot, the first step the footprint is inside the goal disc this episode |
| `W_HOLD` | 0.15 | every step the **whole footprint** is in the goal disc: `W_HOLD·(1 − dist_to_centre/goal_r)` — dense "centre up and stay" signal, and what makes "plopped already inside the goal" net-positive from step 1 |
| `W_SMOOTH` | 0.01 | `−Σ(Δaction)²`, skipped on step 1 (no prior command yet) |

`sim/rl/check_reward.py` is the executable spec for all of the above — it
asserts every one of these non-farmability properties and the spawn-band
curriculum, and is the thing to run (not this table) if you need certainty.

---

## Making the real-to-sim gap ZERO

The 2-D sim (`sim/rl/world2d.py`) is deliberately transparent: every physical
number is explicit, so the gap is a question of *values*, not hidden engine
behaviour.

- **No privileged localisation in the obs.** The pose slots are the onboard
  dead-reckoned odometry, integrated byte-for-byte like `policy_runner`
  (same `motor_tau`, same unicycle model). It drifts from truth exactly as the
  real robot's will — the network has to recover its own position (and,
  per the aux head's mod-π target, an axis of heading) from the scan-to-map
  match, not from a shortcut.
- **One clock.** The sim steps true physics *and* odometry *and* the virtual
  sweep by the same real elapsed `dt`; `policy_runner` measures its loop time
  with `perf_counter` and does the same.
- **Real drivetrain.** `motors.Drive.velocity`'s differential wheel-duty clip
  is ported verbatim (`V_REF = 0.25`, `WHEEL_BASE = 0.15`), plus motor
  deadband, skid-steer turn stiction and turn scrub.
- **The arena is a sealed 12×20 ft coroplast box** — a wall on all four sides
  at the taped boundary, no openings, nothing inside but the 14 cones.
  `out_of_bounds` is the chassis **rectangle** touching a wall plane, scored
  exactly like a cone contact.
- **Per-episode DR** (`sim/domain_randomization.py`, `--schema` prints the
  live table): motor gain/lag/veer, friction/slip, control-rate jitter +
  latency spikes, battery sag; sensor mount bias, range noise, dropout,
  angular jitter, quantisation; LiDAR multipath-short + faint cone grazing
  loss; sonar wide-beam min-of-cone, multipath-long, transducer ring
  dead-zone, CR-servo spin-rate + wobble, AS5600 angle error,
  speed-of-sound-vs-temperature; setup pose tolerances.

`--pinned` turns all DR off → the "perfect sim" the transfer is measured
against.

**Deploy is blind by design.** `policy_runner.run_policy(...)` defaults to
`spawn=(0.0, 0.0, 0.0)` — no known start pose, any position, any rotation. The
robot dead-reckons its odometry from that fixed reference and the policy has
to recover where it actually is from the scan-to-cone-map match, exactly as
trained. There is no run-order-sheet spawn mark or heading jig for the RL
policy any more — see `docs/course.md`.

---

## The experiment with RL

**One independent variable: sensor type.** The RL policy is the fixed
controller — `policy_lidar.onnx` and `policy_ultrasonic.onnx`, frozen at the
same moment (`git tag pilot-frozen`) and never retrained, run the graded
runs with `--controller policy` (no `--spawn` needed).

- Headline: **LiDAR-RL vs. sonar-RL** collision rate / clearance — can a
  learned policy on a $25 spinning sonar match one on a $99 LiDAR after
  transfer?
- Report the **real-to-sim gap** per sensor: real result vs. the
  randomised-sim distribution (`rl_eval.csv`) vs. the `--pinned` baseline.
- Optional, clearly separate in your lab notebook: a few reflex runs per
  sensor — does the learned policy actually beat three `if` statements?
