# Reinforcement-learning policy

> ## Current deployment pipeline — read first
>
> End-to-end learned navigation **does not converge here** (nine PPO runs plus
> behaviour cloning and fine-tunes, every full-difficulty evaluation 0–5%). The
> deployed system is a **hybrid**, and most of it is not learned. Plain-language
> walkthrough: [`how-it-works.md`](how-it-works.md). Every approach tried, with
> results and what survived: [iteration history](iteration-history.md).
>
> | stage | where | learned? |
> |---|---|---|
> | build the obs from the raw beam | `src/robot/obs_spec.py` | no |
> | startup spin → coarse global self-localise | `src/robot/localize.py` `SpinLocalizer` | no (Monte-Carlo scan match vs the known map) |
> | resolve the room's 180° front/back **sign** | the net's `loc[4]` output | **yes** — this is the only learned thing in the loop |
> | continuous bounded local correction (kills the ~0.3 m traverse drift) | `src/robot/localize.py` `TrackingLocalizer` + `track_step` | no (small local scan match, ±0.25 m / ±3°) |
> | A* path-plan on the known 14-cone map + pure-pursuit follow | `src/robot/navigator.py` | no |
> | last-resort beam-reactive contact guard | `src/robot/navigator.py` | no |
> | localisation-health speed governor (gentle: real-hardware safety, sim no-op) | `localize.speed_cap_from_conf` → `Navigator.action(speed_cap=)` | no (reads the tracker's scan-match inlier fraction) |
> | onboard motion estimate (IMU turn-rate + wheel encoders) | `src/robot/odometry.py` (Change 35) | no |
>
> The net's `action` (steering) output is exported but **ignored** at deploy. The
> net is a localisation front end only. (An agreement-gated `loc[0:2]` position
> prior is coded in `track_step` but **off** — measured neutral, 85.6 vs 86 on
> `--course random`.)
>
> **Results** (`eval.py --pose-source loc --fast`, deterministic, full DR),
> retrained 2026-09-11 on the **2WD + front-caster** chassis (the skid-steer
> table below is now history — see the drivetrain-swap decision):
>
> | course | lidar (700/700 rounds) | ultrasonic (80/700 rounds) |
> |---|---|---|
> | `hero` (fixed physical build — predicts the 60 real runs) | **100.0%** (150 ep) | **100.0%** (150 ep) |
> | `random` (plopped anywhere / any rotation — deploy conditions) | **83.3%** (150 ep) | **94.0%** (150 ep) |
>
> **The `random` gap did not close on retrain, or on a bigger network.**
> Lidar's BC training uses a *fixed* env-seed base (`bc_pretrain.py`
> `base = 1234`) and a deterministic expert — two full independent 700-round
> retrains at `hidden=384` (different network init, same recipe) landed on
> the **identical** result to the decimal (83.3% / 2.7% collision / 4.7% oob
> / 9.3% timeout, both times; pooled with a 300-ep recheck at a different
> seed: 374/450 = 83.1%). To test whether the net was simply too small to
> represent the harder `random`-course generalisation, a third run at
> `hidden=512` (33% more GRU capacity, otherwise identical recipe, full 700
> rounds) landed on the **exact same number again** — 83.3%, 2.7%/4.7%/9.3%,
> matching to the decimal a third time. That rules out both an unlucky draw
> and undercapacity — under this recipe, lidar's `random` ceiling is a real,
> reproducible ~83%, and the bottleneck is somewhere other than network size.
> Ultrasonic reaches 94.0% from an *early, partial* checkpoint (stopped
> at round 80/700 once it had already cleared 93% — training it further only
> risks overshooting, not a fairer comparison). **Per the identical-recipe
> law, this asymmetry is reported as the finding, not tuned away**: sonar's
> localisation problem is markedly easier for this net to solve than lidar's
> on `random`, and solves it in a small fraction of the training budget.
> `heldout` (a *different* cone layout — NOT a deploy condition) was not
> re-measured post-retrain; expect ~5% as before, it's a generalisation
> probe, not a deploy number.
>
> RTSG checks: `check_obs_parity` PASS (1e-6, both sensors), `check_reward` PASS,
> **`check_nav_parity` PASS** (shared driver byte-identical eval↔robot),
> `hardware/verify_fit` all-pass, both `.onnx` (`{obs,h_in}→{action,h_out,loc}`).
>
> **Watch it with no hardware:** `python sim/rl/view2d.py --policy
> sim/rl/checkpoints/policy_lidar_bc.pt` runs the real pipeline live (`--raw` =
> the ignored net-drives path).
>
> Everything below this box describes the **network and its training**, which are
> still accurate for what they cover — but the network is now one component, not
> the whole controller.

---

A recurrent neural-net policy is trained by RL. In the current pipeline it is a
**localisation front end**: from the spinning `(bearing, range)` beam + the known
room/cone map it estimates the robot's pose, and specifically the front/back sign
(`loc[4]`) that geometric scan-matching cannot resolve on a near-rectangular
room. A classical navigator (`src/robot/navigator.py`) drives. The hand-coded
reflex (`src/robot/avoidance.py`) stays as a reference controller, scored
separately.

Everything trains on the laptop CPU — no GPU, no cloud. `sim/rl/`.

Quick command reference: **[`docs/commands.md`](commands.md)**. Full runbook:
**[`docs/training.md`](training.md)**.

> **This doc tracks the code, not a fixed spec.** The observation layout,
> network, and reward numbers below are pulled from `src/robot/obs_spec.py` /
> `sim/rl/net.py` / `sim/rl/env.py` as they stand; the full history of *why* each
> piece is shaped this way is [`docs/iteration-history.md`](iteration-history.md).
> If a run changes one of these files, re-check this page before trusting it.

---

## The interface

Every control-loop tick (~50 Hz nominal) the net gets `obs` (**238 numbers**,
`OBS_DIM` in `src/robot/obs_spec.py`) and emits `action` (2) + `loc` (5).
**`action` is ignored at deploy** — the classical navigator drives. `loc` is what
the deploy pipeline consumes (`loc[4]` = the front/back sign). Nothing privileged
reaches the obs — just the sensor stream, its own onboard odometry, and the
fixed, known course geometry, same as a human reading a floor plan.

| in (`obs`) | slots | what |
|---|--:|---|
| current beam sample | 3 | `bearing/180`, `range/BEAM_MAX_M`, `valid` (1.0 = echo) |
| turn since power-on | 2 | `cos(dyaw)`, `sin(dyaw)` (`dyaw` = onboard heading estimate; slots `[3,4]` == `[7,8]`, kept for obs-shape stability) |
| onboard pose | 4 | `ox/COURSE_LEN_X`, `oy/COURSE_WID_Y`, `cos(oyaw)`, `sin(oyaw)`. **Onboard odometry** — as of Change 35 it integrates the **measured IMU turn-rate + wheel-encoder speed** (`src/robot/odometry.py`), not the commanded `(v, ω)`. Seeded by the startup `SpinLocalizer`, then drift-corrected every step by `TrackingLocalizer`. Not ground truth. |
| body velocity | 2 | `v_est`, `omega_est` — measured (encoder speed + gyro rate) |
| own last command | 2 | `prev_v`, `prev_omega` |
| goal, room frame | 2 | fixed known constant (`GOAL_XY`, normalised) |
| 14 cones, room frame | 28 | fixed known constants (`CONES_XY`, normalised) — the map the scan is matched against |
| egocentric polar goal | 3 | `goal_dist/diag`, `cos`/`sin` of the bearing-to-goal in the body frame (Change 33) |
| the range scan | `3 × N_BINS = 192` | `N_BINS = 64` odom-world bearing bins, each `[range/BEAM_MAX_M, age/AGE_CAP, edge_score]` — a **persistent, un-throttled** scan (every step's live sample lands in its own bin; a bin ages toward "stale" until refreshed). `edge_score` is a deterministic per-bin "how isolated is this hit" cue (0 = wall-like, 1 = cone-like), computed from range values already in the scan — no privilege, identical on sim and hardware |

`15 + 28 + 3 + 3×64 = 238 = OBS_DIM`.

| out | slots | mapped to / used for |
|---|--:|---|
| `action` | 2 | `a₀→` speed `v = (a₀·0.5 + 0.5)·0.30 m/s`, `a₁→` turn `ω = a₁·2.2 rad/s`. **Exported but ignored at deploy.** |
| `loc` | 5 | room↔odom transform estimate; `loc[4]` is the front/back **sign logit** (`< 0` ⇒ flipped ⇒ `pose_for_nav` rotates the odom frame 180° about the room centre). This is the one net output the deploy pipeline uses. |

**Both sensors are single spinning beams**, and the scan-binning is the exact
same function for both (`obs_spec.build_obs`) — the sonar's bearing is the real
AS5600 rotor angle; the LiDAR is sampled at a *virtual* sweep bearing
(`LIDAR_STREAM_SWEEP_DPS = 450°/s`) from a rolling LD19 cloud, taking the
nearest return within ±4° (matching `lidar_ld19.sample()`). What differs is
transduction physics (light vs. sound) and how fast a full sweep actually
refreshes every bin — which is the whole point of the comparison.

**Self-occlusion.** Each sensor sees a little of its own structure once per
turn: the sonar's AS5600 post casts a **~7.5° shadow dead astern**
(`SONAR_BLIND_HALF_DEG`, the CAD value `hardware/verify_fit.py` measures), the
LD19 its own ribbon sector (~0–3°). `sim/rl/world2d.py` and `src/robot/sensors.py`
null the beam inside that arc by the identical rule, so the stream just carries a
no-echo there — `OBS_DIM` is unchanged, and the real-to-sim gap for the
occlusion is zero.

`obs_spec.py` — `build_obs`, `new_scan` — is imported by **both** the training
env (`sim/rl/env.py`) and the on-robot runner (`src/robot/policy_runner.py`),
so the 238 numbers are built by the exact same code in sim and on hardware.
There is no separate obstacle-point-cloud slot any more — the binned scan
carries that information directly.

---

## The network (`sim/rl/net.py`)

```
obs(238) --split--> proprio[0:46] --> MLP[128,96] ---------------------------+
                     scan[46:238]  --> ScanEncoder (3x circular Conv1d)      |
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
z -> 2-layer GRU(H) + residual skip -> LayerNorm -> ┬─ policy head [H,H] -> tanh -> mean(2) (+ learned log-std)  [exported, IGNORED at deploy]
                                                     ├─ value  head [H,H] -> value(1)                             [training only]
                                                     └─ loc head [H,H,H] -> room<->odom transform (5)             [EXPORTED -- loc[4] is the deploy signal]
```

Default `hidden = 384` → **~2.78M params**. A few ms of inference on a Pi 4;
on the **Pi Zero 2 W** (the current BOM board — quad-core Cortex-A53 @ 1 GHz,
512 MB, no USB-A) the 50 Hz budget is tighter than on the Pi 3A+ this project
used earlier — confirm it with the `BUILD.md` Phase 4B dry-run before the
freeze, and drop `hidden` if it can't hold. Exported to a deterministic **ONNX**
(`policy_<sensor>.onnx`, inputs `obs`, `h_in` → outputs `action`, `h_out`, `loc`).

**The two heads that survive into the export:**
- The **wall/cone classifier** (a small linear head on the scan-encoder's
  per-token features) — trained with a privileged label (did this ray hit a
  cone or a wall, from the sim's own beam-cast) but its *computation* only
  touches the scan, so it runs in the exported graph. Real perception trained
  with labels.
- The **`loc` head** predicts the room↔odom transform (translation + heading
  mod-π + a forward-sign bit). Originally an internal training-only diagnostic
  ("aux head"); since Change 27 it feeds back into the latent and is part of
  `ActorOnnx`. **The privileged part is only the training loss target** — the
  computation reads solely the obs, so the real-to-sim gap is zero. `loc[4]`
  (the sign logit) is the single net output the deploy pipeline consumes.

## Training the `loc` head (`sim/rl/bc_pretrain.py`)

**The net is trained by behaviour cloning, not RL.** `bc_pretrain.py` rolls a
privileged A* + pure-pursuit expert (`sim/rl/expert.py` — true pose, training
only, never exported) across `--workers` parallel sims and regresses the net's
`action` mean onto the expert's action **plus** the `loc` / wall-classifier /
sign losses against the sim's ground truth. `--sensor` is the only flag that
differs between the two runs. ~35–50 min each on the laptop CPU; a checkpoint
saves every 40 rounds; converged once `locP` < 0.15 and `locH` < 0.15 (usually
~round 100). The `action` clone is along for the ride — it makes the GRU see
sensible trajectories while the `loc` head learns — but it is not used at
deploy.

> **`sim/rl/ppo.py` (recurrent PPO with truncated BPTT, GAE, curriculum) still
> exists** and is what nine end-to-end runs (R25–R33) used. Every full-difficulty
> evaluation was 0–5%. It is not the current path. History:
> [`docs/iteration-history.md`](iteration-history.md).

## Reward + success/fail (`sim/rl/env.py`)

> The current trainer (`bc_pretrain.py`) uses a supervised loss, **not** this
> reward — the reward below is what the abandoned end-to-end PPO runs used. It is
> retained because `env.py` still computes it, `check_reward.py` still asserts its
> non-farmability, and `--course` success/fail (`cleared` / `collision` /
> `out_of_bounds` / `timeout`) is exactly the same for `eval.py`.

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
  odometry — as of Change 35, `sim/rl/world2d.py` integrates the **measured**
  IMU gyro yaw-rate + wheel-encoder speed with the byte-identical recurrence
  `src/robot/odometry.py` runs on the Pi (gyro noise/bias + encoder scale/noise
  are per-episode DR). It is seeded by `SpinLocalizer` at reset and
  drift-corrected each step by `TrackingLocalizer` — the *same shared code* both
  sides. It still drifts between corrections exactly as the real robot's will.
- **One clock.** The sim steps true physics *and* odometry *and* the virtual
  sweep by the same real elapsed `dt`; `policy_runner` measures its loop time
  with `perf_counter` and does the same.
- **One navigator.** `src/robot/navigator.py` (A* on the known 14-cone map +
  pure-pursuit + beam-reactive guard) and `src/robot/localize.py`
  (`SpinLocalizer`, `TrackingLocalizer`, `apply_T`, `track_step`) are imported
  and called identically by `sim/rl/eval.py` and `src/robot/policy_runner.py` —
  the `(v, ω)` the robot computes == the `(v, ω)` the sim scores.
- **Real drivetrain.** `motors.Drive.velocity`'s differential wheel-duty clip
  is ported verbatim (`V_REF = 0.25`, `WHEEL_BASE = 0.15`), plus motor
  deadband. No skid-steer scrub terms -- 2WD + free front caster.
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
`spawn=(0.0, 0.0, 0.0)` — no known start pose, any position, any rotation. On
power-on the robot holds still ~1.6 s while the sensor sweeps; `SpinLocalizer`
scan-matches that stream against the known room + cone map to seed the odom
pose; the net's `loc[4]` resolves the front/back flip; `TrackingLocalizer` keeps
the estimate honest for the rest of the run. No spawn mark, no heading jig —
see `docs/course.md`, `docs/how-it-works.md`.

---

## The experiment with RL

**One independent variable: sensor type.** The controller is fixed —
`policy_lidar.onnx` and `policy_ultrasonic.onnx` (the localisation front end) +
the shared classical navigator, frozen at the same moment (`git tag
pilot-frozen`) and never retrained, run the scored runs with `--controller
policy` (no `--spawn` needed).

- Headline: **LiDAR against ultrasonic**, collision rate and clearance — can the
  same controller on a ~$25 spinning sonar match one on a ~$99 LiDAR after
  transfer? Sim prediction (2WD + caster retrain): `hero` 100% for both;
  `random` (placed anywhere) LiDAR 83.3% / ultrasonic 94.0% — a wider,
  reproducible split than the pre-retrain skid-steer numbers (85.6% / 93.3%).
- Report the **real-to-sim gap** per sensor: the real result against the
  randomised-sim distribution (`rl_eval.csv`) and against the `--pinned`
  baseline.
- Optional, kept clearly separate in the lab notebook: a few reflex runs per
  sensor — does the controller actually beat three `if` statements?
