# Iteration History — `lidar-vs-ultrasonic`

Every iteration of this repo, oldest → newest. Each one as **Problems → Changes →
New problems**. "Changes" = what was actually edited; where a change was later
reverted or kept-permanently, that's noted inline. Compiled from `git log`,
`sim/rl/ladder_log.md` (3.7k lines), `sim/rl/NIGHT_REPORT.md`, and the vault daily
logs 2026-08-31 → 2026-09-06.

Notation: `R##` = a training run; `Change ##` / `Tweak #` = a code change; `cur` =
curriculum progress 0→1; `SR`/`success` = in-training rollout clear-rate (always
far above the real `eval.py` number); `locP`/`locH` = the aux head's position /
heading estimate error; `clr·col·oob·to` = cleared / collision / out-of-bounds /
timeout %.

The through-line: **months of reward, curriculum, observation, and network
iteration never got a policy above ~1.7% real `eval.py` clear-rate.** Session 2
(9/6) *did* solve the thing that had blocked everything since ~9/3 — blind global
heading self-localisation — with an explicit geometric localiser, but then hit a
fresh wall (learned cone-field navigation) that also went unsolved by the 09:00
deadline. Final `eval.py`: **hero 0.7% / heldout 0.7% / plop-anywhere 4.3%.**

---

## Part 0 — Project bring-up (git history, 2026-08-31 → 09-02, pre-RL)

### 0.1 — Scaffold (`738af98`, 8/31)
- **Problems:** nothing existed; needed a science-fair project comparing LiDAR vs
  ultrasonic obstacle avoidance.
- **Changes:** scaffolded the repo — docs, BoM, a 3-obstacle course, URDF/USD/
  Webots sim. Added `.gitignore`, dropped committed `__pycache__` (`6a6aaf2`).
- **New problems:** the initial design had several confounded variables.

### 0.2 — Single-variable redesign (`796f577`, `a75fd63`, 8/31)
- **Problems:** confounded variables; an FOV-matching instinct that would hide the
  very mechanism being studied.
- **Changes:** collapsed to **one independent variable = sensor type** — one
  chassis, one Pi, one frozen controller, one course, alternated every run; FOV
  deliberately **not** matched (it *is* the mechanism); pre-registered stats.
  Added printable STLs (fit-verified) + URDF/USD. **Kept — still the experiment's
  spine.**
- **New problems:** none immediate.

### 0.3 — Simulator choice + domain randomisation (`8457b4b`, `9562bd1`, `cd94fdf`, 8/31)
- **Problems:** which simulator; how faithful must the sim be.
- **Changes:** committed to **Gazebo Harmonic + ROS 2**; built `lekiwi_sim`;
  expanded DR to **29 real-hardware factors** on a shared physics layer; renamed
  the metric "sim-to-real" → **"real-to-sim gap" (RTSG)** — the sim matches the
  robot, not vice-versa. **Kept — RTSG-zero is the hard invariant for the rest of
  the project.**
- **New problems:** none.

### 0.4 — Ultrasonic → 360° spinning turret (`e575901`, 9/1)
- **Problems:** a swept-servo ultrasonic isn't architecturally comparable to a
  360° LiDAR.
- **Changes:** made it a real **360° spinning turret** — FS90R continuous servo +
  AS5600 magnetic encoder + slip ring, mirroring the LD19; 6 printable STLs,
  `verify_fit.py` 31/31.
- **New problems:** `SONAR_SPIN_VALUE = 0.35` on the FS90R is still an unmeasured
  guess (open to this day).

### 0.5 — Reflex controller → trained RL policy (`5f2aef3`, 9/1)
- **Problems:** mid-session the user cut the hand-coded 3-comparison reflex —
  *"BRO were testing reinforcement learning ML!!!"*
- **Changes:** a **recurrent PPO policy** (GRU-128, laptop CPU, pure torch, ONNX
  on the Pi) reading the 2-number `(bearing, range)` sensor stream. `sim/rl/`.
  **Kept — every subsequent iteration is a modification of this policy.**
- **New problems:** the reflex (`src/robot/avoidance.py`) survives only as an
  out-of-competition baseline.

### 0.6 — Adopt the LeKiwi cone course verbatim (`4996e43`, 9/1)
- **Problems:** the bespoke 3-obstacle course was thin; needed a real nav task.
- **Changes:** ported [[LeKiwi]]'s cone course, reward (approach 1.0 / goal 100 /
  cone-contact −5 / smoothness 0.01), success/fail, and random-spawn wholesale;
  obs 5 → 12 numbers (odometry added) to keep RTSG minimal.
- **New problems:** none immediate.

### 0.7 — Trainer 2× faster + sim==robot fidelity pass (`f238247`, 9/2)
- **Problems:** the first real 4M-step LiDAR run was a **limit-cycle failure**
  (~5–9% SR, never converging).
- **Changes:** best-so-far checkpointing, LR/entropy anneal, a difficulty
  curriculum; the policy's observed pose is now the **onboard dead-reckoned
  odometry** (drifts, no encoders); the drivetrain applies the real
  **differential wheel-duty clip**; the taped footprint is **no longer a wall**
  (optional per-venue DR draw; 31 → 33 DR factors); LiDAR cone-miss retuned ~35%
  → ~4%. **Kept — odometry-as-obs and the wheel-duty clip are permanent.**
- **New problems:** the odometry drift the policy now sees becomes, months later,
  the thing it can't localise against.

### 0.8 — Course frozen to the hero layout (`2c18285`, `08aecda`, 9/2)
- **Problems:** a fresh generated course every episode made "learn *this* room"
  impossible.
- **Changes:** **every training episode is now the exact hero layout** (14 fixed
  cones, fixed 3 ft goal disc); only per-episode course variation is one uniform
  cone size, curriculum-ramped. `--course random`/`heldout` still hit the
  generator = a generalisation probe the policy never trains on. **Kept.**
- **New problems:** the policy has no reason to generalise → `--course heldout`
  eval (unseen layout) is zero-shot for the rest of the project.

### 0.9 — Sim-to-real gap driven to zero + persistent map + PPO bugs (`e14bd26` … `a9124e0`, 9/2 evening)
- **Problems:** a ~20% sonar time-base desync from fixed-`dt` odometry; optional-
  wall DR vs the real sealed arena; sonar specular-dropout/freeze glitches; the
  obs used a 24-point rolling cloud that forgot everything older; two PPO
  correctness bugs (clamped-action log-prob mismatch; GRU hidden state leaking
  across episode boundaries mid-chunk).
- **Changes:** measured-`dt` odometry; a **sealed 12×20 ft coroplast arena**
  replacing the optional-wall DR; sonar pessimism rolled back; **one shared
  `src/robot/obs_spec.build_obs`** for sim + robot; a **persistent per-episode
  obstacle map** (`ObstacleMap`); the two PPO bugs fixed; private GitHub remote
  added. **Kept — RTSG-zero, the shared `build_obs`, and the persistent map are
  load-bearing for everything after.**
- **New problems:** training under the corrected code climbed faster (collision
  70% → 43% in 74k steps) but still nothing trained to completion.

---

## Part 1 — Reward / curriculum ladder (2026-09-02 overnight, `ladder_log.md` Phases 0–2, Tweaks #1–6)

### 1.0 — Phase 0: ONNX export crash
- **Problems:** torch 2.14 `torch.onnx.export` needs `onnxscript` (absent); then a
  cp1252 console `UnicodeEncodeError` on the exporter's ✅ prints.
- **Changes:** `pip install onnxscript`; `export_onnx.py` forces UTF-8 stdout and
  `dynamo=True, external_data=False` (one self-contained `.onnx`); `train.py`
  wraps `export()` in try/except → a finished run can't be lost to an export
  error. **Kept.**
- **New problems:** none.

### 1.1 — Phase 1: spawn curriculum + non-farmable reward + solid perimeter wall
- **Problems:** the policy could farm the reward by "dive at the goal, ram a cone,
  bank +20 approach shaping with no downside"; `out_of_bounds` was a centre-point
  check, not the chassis rectangle.
- **Changes:** **A** — a goal-centred spawn band widening linearly to the full
  footprint by `cur=1`. **B** — potential-based shaping `W_APPROACH·(prev_gd −
  γ·gd)`, banked in `_shape_sum`, **refunded in full** on any non-success end;
  `+W_SUCCESS` on a clear; `−W_COLLIDE=10` one-shot on contact. **C** —
  `out_of_bounds()` = chassis rectangle vs the four wall planes. **The spawn-band
  curriculum and the solid wall are permanent; the refund is not (see 1.2/1.5).**
- **New problems:** `check_reward.py` proved the reward non-farmable *exactly as
  designed* — which turned out to remove the learning signal.

### 1.2 — Phase 2 R1/R2 + Tweak #1 (keep shaping on timeout, γ=1)
- **Problems:** R2 — both sensors *regress*, timeout explodes to 71%, SR → 0%. The
  refund on a non-success end makes stalling for the 30 s clock (return ≈ 0) the
  policy's best move vs pushing for a goal it rarely reaches (−10 on the way).
- **Changes (Tweak #1):** refund on **collision / wall only**; timeout **keeps**
  the banked shaping. Shaping made **γ=1** (the γ<1 form had a "stay alive far
  away" farm worth ~+54/orbit). `check_reward.py` updated. **γ=1 telescoping
  shaping is permanent.**
- **New problems:** R2 attempt 2 still regresses — a policy that spawns near the
  goal and stalls still nets ~0, beating −10 for trying.

### 1.3 — Tweak #2: per-step time penalty
- **Problems:** stalling still pays ~0.
- **Changes:** `W_TIME = 0.01` every step → a full 30 s timeout ≈ −15, worse than
  a clean crash. **`W_TIME` is permanent (value later 0.002).**
- **New problems:** fixed lidar *transiently* (SR 4.5 → 7.5% @300k), but by 600k
  **both sensors collapse** — SR 0%, timeout 92% — they learn near-perfect
  avoidance then **refuse to enter + hold the goal**; no dense signal toward the
  25-step hold, just the sparse +100.

### 1.4 — Tweak #3: stronger time penalty + in-goal ratchet
- **Problems:** "won't finish" — approaches, fails to close, idles the clock.
- **Changes:** `W_TIME` 0.01 → 0.02; **new `W_INGOAL = 0.20`** — a ratchet paying
  `+W_INGOAL` for every step `hold_steps` reaches a new episode max; caps at
  `hold_req·0.20`; oscillating in/out earns nothing. **The `W_INGOAL` ratchet is
  permanent (value later 0.40).**
- **New problems:** `W_TIME=0.02` made it *worse* — the harsh time penalty pushed
  "commit & crash"; sonar collision stayed ~50%.

### 1.5 — Tweak #4 → R4a → Tweak #5 (REMOVE the refund entirely)
- **Problems:** 4 tweaks + both sensors, SR peaks at cur ~0.4–0.8 then decays.
  R4a (curriculum 2M) collapsed at cur **0.07** — not a curriculum-width problem.
  **Root cause: the shaping refund on collision/wall.** GAE propagates the
  `−_shape_sum − W_COLLIDE` terminal spike *back onto the approach steps* → the
  policy learns **approaching the goal is dangerous** and stops moving toward it.
- **Changes (Tweak #4):** `W_TIME` back to 0.01; curriculum 1.5M → 2.0M.
  **(Tweak #5):** **remove the shaping refund entirely** — shaping is always kept;
  "dive at goal then crash" nets `~progress − 10 − time ≈ +10`, bounded, un-
  repeatable, so no crash incentive, and the approach gradient is clean.
  **No-refund is permanent.**
- **New problems:** a `t5` diagnostic (500k, no refund) was **less catastrophic**
  (50% timeout vs R4a's 94%) but still no sustained climb. **Confound found:** the
  lr/entropy anneal is over `total_steps`, so a 300–500k diagnostic anneals
  exploration/lr to ~55% by full difficulty while a real 4M run is at ~97% — the
  short rungs are strictly harder and don't predict 4M behaviour.

### 1.6 — R4b / R4d / R4e + Tweak #6
- **Problems:** R4b recovered after the trough (a first!) but "**HUNG**" at step
  491,520 — later found to be **stdout block-buffering, not a hang** (3 healthy 4M
  runs killed for nothing); fix: `python -u`. R4d (unbuffered, 4M) then
  **collapsed identically** to R4a — peak SR ~14% → timeout 95–98% by ~700k.
- **Changes (Tweak #6):** **new `W_ENTER = 5.0`** — one-shot the first step the
  footprint touches the goal disc (a breadcrumb); curriculum 1.5M → 2.5M.
  **`W_ENTER` is permanent (value later 12.0).**
- **New problems:** R4e **delayed** lidar's collapse (~885k vs ~700k) but did not
  prevent it. **Reward-tweak direction declared EXHAUSTED** (6 tweaks, 5 collapsed
  4M runs). Diagnosis: **the goal is not in the observation** — the policy must
  dead-reckon to a constant `_GOAL_ROOM` from a drifting odometry estimate; from a
  random far spawn that's not learnable with any reward shaping.

---

## Part 2 — Observation rework (2026-09-03, `ladder_log.md` Changes 7–17)

### 2.1 — Change 7: goal vector in the obs (OBS_DIM 84 → 86)
- **Problems:** the policy had no goal signal — it got raw unnormalised
  dead-reckoned `x,y` and had to *learn* the fixed goal as a weight constant.
- **Changes:** obs `[3,4]` normalised; **new `[12,13]` = `goal_fwd, goal_left`** —
  offset to the fixed `GOAL_XY` rotated into the body frame (pure arithmetic on
  the odom pose + a constant → RTSG-safe). **Superseded by Change 8 hours later.**
- **New problems:** R5 still showed the widen-then-collapse pattern.

### 2.2 — Change 8: minimal RTSG-safe obs + privileged self-localisation aux head (OBS_DIM 86 → 11)
- **Problems:** user spec — *"the ONLY info it gets is sensor + the goal's
  location in the ROOM. It figures out where it is, then navigates. No obstacle
  map."*
- **Changes:** stripped the obs to **11 numbers** (beam·3, cos/sin turn-since-
  power-on, dead-reckoned v/ω, last command, goal-in-room constant·2). Dropped the
  72-number map, absolute pose, goal-relative vector. **New privileged self-
  localisation aux head** (`net.aux`) — 2-out MLP off the GRU predicting true
  room-frame `(x,y)`; MSE in the PPO loss; **training-only, never exported** →
  RTSG zero. New `loc` print. **The aux head stays for the rest of the project
  (grows to 4-, then 5-dim; re-purposed twice).**
- **New problems:** **over-cut.** R6/R7 collapsed to a **total freeze** (SR 0% /
  100% timeout, flat for 2.5M steps — the policy learned to not move at all);
  `loc` regressed 0.12 → 0.28. The monitoring loop also died silently (detached
  `nohup` fires no completion notification).

### 2.3 — Change 9: lore-accurate robot footprint
- **Problems:** the sim footprint was "a goofy rectangle," not the real robot.
- **Changes:** `ROBOT_RECTS` = 5 body-frame rects (deck + 4 wheels = an I-beam);
  `_dists()` clearance = min over all 5; `src/robot/course.py` synced. Sim
  footprint == robot footprint, asserted → RTSG *decreases*. **Kept.**
- **New problems:** none.

### 2.4 — Change 11: break the freeze basin
- **Problems:** the R6/R7 freeze is a **death spiral** — flat `W_TIME` makes
  "freeze → timeout" (~−15) safer than "move → maybe crash"; once frozen, the beam
  sweep stops producing the motion parallax localisation needs → `loc` regresses →
  can't navigate → stays frozen.
- **Changes:** `W_TIME` 0.01 → **0.002**; **new `W_IDLE = 0.03`/step** while
  `|v| < 0.15·V_MAX` and not in the goal (a full freeze ≈ −45); `ent_coef` 0.01 →
  0.03, `ent_final_frac` 0.1 → **0.5** (keep exploring the whole run); `aux_coef`
  1.0 → 3.0. **`W_IDLE`, `W_TIME=0.002` are permanent. `ent_final_frac=0.5` is
  later found to be a bug (Change 26).**
- **New problems:** none immediate — R8 showed the policy MOVING again (col 75%,
  not 100% timeout). Budget raised to 7.5M/run.

### 2.5 — Change 12: allow "plopped IN the goal" training spawns
- **Problems:** `validate_layout` rejected every spawn within ~0.66 m of the goal
  centre, so the policy never saw "you start in the goal" — but the deploy spec
  requires park-on-spawn there.
- **Changes:** `_hero_sized_layout` (training-only) also accepts a candidate that
  fails validation *only* with reason "spawn overlaps goal area". ~2.4% of `cur=1`
  spawns now land in the disc. `regcap` baseline regenerated. **Kept.**
- **New problems:** none.

### 2.6 — R9 → Change 13 → R10 (tighten localisation, force the commit)
- **Problems:** R9 — SR fades cur 0.26 → 0.44; `loc` stuck ~0.17 (~0.9 m error —
  too loose to park in a 0.457 m disc).
- **Changes (Change 13):** aux head **2 → 4 outputs** — now predicts
  `(x, y, cos yaw, sin yaw)`; `aux_coef` 3 → 5; `W_ENTER` 5 → **12**, `W_INGOAL`
  0.20 → **0.40**. **`W_ENTER=12`, `W_INGOAL=0.40` are permanent.**
- **New problems:** R10 — **same failure** (lidar SR 32 → 5%, timeout 76%). The
  aux 2→4 change also broke the `loc` diagnostic → split into `locP`/`locH` in
  Change 14.

### 2.7 — Root-cause call (after 10 runs / 13 changes) + Change 14
- **Problems:** this is an **information / capacity** problem, not reward shape.
  `_GOAL_ROOM` in the obs is a *constant* → zero information unless the GRU
  already holds a good pose+heading estimate, and the policy can't localise from
  **one instantaneous beam sample** through a GRU-256 in budget.
- **Changes:** hidden **256 → 384** (~5M params); `aux_coef` 5 → 8;
  `curriculum_steps` 1.5M → 3.0M; `W_APPROACH` 4.0 → **6.0**; `loc` print split
  into `locP` / `locH`. **hidden=384 and `W_APPROACH=6.0` are permanent
  (`W_APPROACH` later proven maxed-out — see 4.4).**
- **New problems:** R11 — `locP` flat ~0.16–0.19, `locH` **stuck ~0.70**. Sonar
  consistently ahead of lidar early, both fade.

### 2.8 — Change 15: restore the rolling body-frame beam cloud (OBS_DIM 39 → 111)
- **Problems:** Change 8 over-cut the obstacle map; the GRU could not localise
  from one beam sample (`locP` stuck ~0.17 through R7–R11).
- **Changes:** restored `ObstacleMap` + the 24-point body-frame cloud
  **byte-for-byte from HEAD**, kept *on* the current obs (goal-in-room + cone map
  + dyaw, no absolute pose). Also this pass: rolling `_live.pt` checkpoints +
  `--resume`; a `trainctl.py` keyboard panel; a pygame viewer deep-clean — none
  change the recipe. **The persistent scan concept survives; the 24-point cloud is
  replaced by a binned scan in PLAN v2.**
- **New problems:** R12/R12d — the cloud got `locP` to ~0.15 **and no further**;
  `locH` **DEAD at ~0.70** both runs (the user watched the policy circle in the
  viewer).

### 2.9 — Change 16: weight the heading aux term 4×
- **Problems:** `locH` never moves off 0.70.
- **Changes:** aux loss split into position (`aux_coef=8`) and **heading
  (`aux_head_coef=32`, 4×)**. **The pos/heading split stays; the 4× weight does
  nothing.**
- **New problems:** **MISS** — `locH` flat at 0.70 through 250k steps. The heading
  weight is not the lever; the GRU can't infer absolute heading from a body-frame
  spinning-beam cloud in a near-rectangle. **Confirmed the robot has no IMU.**

### 2.10 — Change 17 (three versions): a network built for implicit SLAM
- **Problems:** *"make it figure things out for itself — REALLY good at SLAM and
  mazes, ONLY editing net.py."*
- **Changes (v3, final):** **SetEncoder** (DeepSets/PointNet, permutation-
  invariant) on the cloud; **landmark attention** — a rolling window of the last
  MEM_LEN=64 encoder latents in the recurrent state, queried by the post-GRU
  latent; 2-layer GRU + residual skip. 2.67M params (*smaller* than Change 14).
  Recurrent state = `(gru_h, mem)` tuple; ActorOnnx streams both. RTSG seq-with-
  reset == streamed ActorOnnx to 5e-7. **Reverted in PLAN v2 (too slow; didn't
  help). ("Change 17" was later re-used for the bearing-preserving ScanEncoder —
  see 3.3.)**
- **New problems:** R14 — an 8k smoke showed `locH` 0.81 → 0.63 (it *moved*,
  which R11–R13 never did) but the real run showed the **same collapse**.

---

## Part 3 — PLAN v2: binned scan + odom anchor + 2-phase training (2026-09-03 night → 09-04)

### 3.1 — PLAN v2 (approved ~21:50 9/3)
- **Problems:** the 13-run ~25% plateau is because the task — **global self-
  localise from a 1-ray/step throttled sensor, blind plop, no known start** — is
  near-unsolvable; `locH` ~0.70 every run. Not reward, not DR, not the net.
- **Changes (8 coordinated, all RTSG-verified):**
  1. obs: a **binned RANGE SCAN** — `N_BINS=64 × [range, age]` in the odom-world
     frame, accumulated from the swept beam. Drop the 24-point cloud. OBS_DIM
     111 → 171.
  2. obs carries the raw dead-reckoned pose as a frame anchor; `world2d.reset`
     seeds odom at **fixed (0,0,0)** (matches the blind deploy; closes an old
     `yaw0` gap).
  3. aux head predicts the **room↔odom transform residual** (`true − odom`).
  4. heading curriculum: spawn heading ±30° (facing goal) → ±180° over the ramp.
  5. **new `W_HOLD = 0.15`** centring reward while the footprint is in the disc.
  6. net: revert Change 17's attention → **circular-Conv1d ScanEncoder** + 2-layer
     GRU + residual; single GRU-tensor state; ActorOnnx 2-in/2-out. 2.48M params.
  7. **two-phase training** — `--pretrain-loc N` runs the aux loss *only* first,
     then `--resume` full PPO.
  8. config: `curriculum_steps` 3M → 1.2M, `num_envs` 32 → **48**, `ent_coef` 0.03
     → 0.02, `aux_head_coef` 32 → 8, `gae_lambda` 0.95 → 0.92.
  **The binned scan, `W_HOLD`, `num_envs=48`, `--pretrain-loc` survive to the end.
  `check_obs_parity.py` is born here (a new standing check).**
- **New problems:** see 3.2–3.6.

### 3.2 — R15 Phase A: pretrain stalls
- **Problems:** `locP` plateaus ~0.20, `locH` ~0.65 under aux-*only* loss — the
  untrained policy head rams walls (col ~55%), episodes are 2–4 s, the scan never
  accumulates → localisation learns from impoverished data.
- **Changes:** keep a **small policy signal** in Phase A (`loss = 0.25·(pl + vl −
  ent) + aux`) so the policy learns "don't immediately crash". **Kept — this is
  how `--pretrain-loc` works thereafter.**
- **New problems:** R15b — the tweak *works* (col 55 → 27%, `locP` 0.20 → 0.12,
  `locH` 0.65 → 0.50) but the machine was **reaping detached python every
  2–25 min** all night → switched to `nohup … & disown`; and localisation then
  **degraded as `cur` → 1.0** (`locH` 0.34 @ cur 0.44 → 0.65 @ cur 0.9).

### 3.3 — Change 17 (re-used): bearing-preserving ScanEncoder
- **Problems:** the ScanEncoder was **global-pooling the bearing axis**
  (`x.mean(-1)`) → its output was *bearing-invariant* → "which wall is at which
  bearing" (= heading) was thrown away by the encoder before `locH` could
  converge.
- **Changes:** 3 circular Conv1d layers, stride-2 downsample 64 → 32 → 16 bins,
  then flatten → proj. **No global pool.** 2.59M params. **Kept — this ScanEncoder
  shape lasts to the end.**
- **New problems:** R15c/R16 — worked for lidar at low/mid cur (`locH` 0.34 @ cur
  0.44) but at **full difficulty `locH` collapses to ~0.63**. The heading
  curriculum (3.1 item 4) made true heading *correlated* with position → the net
  learned a **cheat** that breaks when heading goes independent at cur 1.0.

### 3.4 — R16 Phase B: `--resume-weights-only` + branch fix
- **Problems:** the first Phase B launch resumed at step 626k → curriculum
  instantly ~90% done.
- **Changes:** **new `--resume-weights-only`** (load weights, reset step → 0 →
  fresh curriculum + schedules). Branch fix: **DELETE the heading curriculum**
  (spawn heading fully random at all `p`); aux head deeper `_mlp([H,H,H,4])`;
  `aux_head_coef` 8 → **20**. **`--resume-weights-only`, random-heading spawn,
  `aux_head_coef=20` all survive to the end.**
- **New problems:** R16 Phase B **held to cur ~0.4** (2× further than any pre-plan
  run) then **collapsed** — `locH` 0.27 → 0.50.

### 3.5 — R17: combined pretrain+B + W_IDLE bump
- **Problems:** sonar stuck in the freeze basin during pretrain (col 7%, timeout
  80% — the turret barely moves so the scan gets no parallax).
- **Changes:** `W_IDLE` 0.03 → **0.06**, idle threshold `0.15·V_MAX` →
  `0.35·V_MAX`. **`W_IDLE=0.06` survives to Session 2 (then → 0.10).**
- **New problems:** the PC **force-restarted (Windows Update)** ~03:12; 7h lost;
  the autonomous loop died with the reboot.

### 3.6 — Crucible → Change 18 (cross-attention) → R18
- **Problems:** localisation degrades at full cur (`locH` ~0.35 @ cur 0.4 → ~0.6 @
  cur >0.7) across *every* recipe. From an open-area blind spawn the scan shows a
  near-rectangle = ~180° ambiguous; the only symmetry-breaker is the asymmetric
  cone layout, and an MLP that concatenates the 28-number cone map is far too weak
  a *matching* mechanism.
- **Changes (Change 18):** **LandmarkAttn cross-attention** — query = the scan's
  per-bearing conv tokens; keys/values = learned embeddings of the 14 cones +
  goal + 4 room corners (all from the obs → RTSG zero). All 5 checks green.
  **LandmarkAttn stays in the net through Session 2.**
- **New problems:** R18 — `locH` lidar ~0.54 / sonar ~0.66 past the full-PPO
  transition, success dropping. **Cross-attention did NOT break the ambiguity.**

---

## Part 4 — Escalating the network, then pivoting off heading (2026-09-04, Changes 19–25)

### 4.1 — Change 19: LandmarkAttn escalation (R18b)
- **Problems:** cross-attention (Change 18) didn't work.
- **Changes:** 2 attention heads; a per-token **observed-range** channel into the
  query; the **4 wall segments** added as landmarks (midpoint + inward normal);
  landmark count 19 → 23. 2.77M params. RTSG 6.3e-7. **The multi-head + wall-
  segment landmarks stay.**
- **New problems:** **6th identical failure** — `locH` tracked R18's collapse
  curve, if anything slightly worse. **Pattern across 6 architectures:** position
  always converges (~0.14), heading never gets below ~0.4.

### 4.2 — Change 20: THE PIVOT — aux predicts position only (R18c)
- **Problems:** absolute heading is not recoverable from a near-rectangle's scan +
  map. Stop escalating the net.
- **Changes:** aux head 4 → **2 outputs** (room→odom translation `dx,dy` only).
  Drop the heading target. `locH` prints 0.000 by design. **Superseded by Change
  21 (heading back as mod-π).**
- **New problems:** R18c — `locP` **held** (hypothesis half-worked) but **success
  declined further as cur → 1.0** (lidar 8% → 3.5%). Plain policy gradient over
  ~550k full-PPO steps never discovered the implicit room↔odom heading transform.

### 4.3 — Change 21: mod-π heading target (R18d)
- **Problems (Crucible):** the `locH` failure signature is an **antipodal (~180°)
  ambiguity**. Predicting heading *mod π* (`cos 2θ, sin 2θ`) is invariant to
  exactly that; the policy resolves the residual 2-way sign via ordinary PG.
- **Changes:** aux head back to 4 outputs `(dx, dy, cos 2dyaw, sin 2dyaw)`; same
  coefficients (8, 20). `locH` print now = the mod-π residual RMSE. **mod-π
  heading target survives to the end.**
- **New problems:** R18d — **first positive divergence** — lidar's `locH`
  genuinely *held* 0.40–0.55 past cur 0.5. **But success still converged to the
  same ~4–6% floor at cur 1.0.** The bottleneck moved *downstream* of
  localisation. Sonar's `locH` never moved (sensor-specific — slow turret sweep).

### 4.4 — W_APPROACH 6→12 (attempted, reverted)
- **Problems (Crucible):** aux can decode pose from the shared trunk → the info is
  available to the policy; success flat regardless = a reward / credit-assignment
  problem, not information.
- **Changes:** raised `W_APPROACH` 6.0 → 12.0 (a stronger dense goal gradient).
  **REVERTED** — it **failed `check_reward.py`'s non-farmability invariant**
  (crash-at-goal return 55.60, must be ≪ 25). The safe ceiling given
  `W_COLLIDE=10`/`W_SUCCESS=100` is only ~6.4 → **6.0 was already maxed out.**
- **New problems:** none — a clean dead end (this lever has no headroom).

### 4.5 — R18e: raise entropy (ent_coef 0.02 → 0.05)
- **Problems:** the policy looks stuck in a cautious/collision-averse local
  optimum.
- **Changes:** `ent_coef` 0.02 → 0.05, **resumed** from R18d's live checkpoints.
  **REVERTED after R18e.**
- **New problems:** entropy is **not the lever** — lidar success *monotonically
  declined* 7.0% → 1.5% over ~350k steps.

### 4.6 — Change 22: explicit forward-sign classifier (R18f)
- **Problems (Crucible):** mod-π resolves the heading *axis* but not *which of the
  2 axis-ends is forward* — a policy right about the axis but wrong ~half the time
  about the end drives exactly opposite the goal on those episodes.
- **Changes:** aux head 4 → **5 outputs** — adds `fwd_logit` (BCE against
  `cos(dyaw) ≥ 0`); `aux_sign_coef=10.0`; new `locS` print. **The sign classifier
  survives to the end.**
- **New problems:** **8th consecutive failure of the same shape.** `locS` held
  strong through cur 0.4–0.6 (0.72–0.84) then **degraded** as cur crossed 0.7–0.8
  (→ 0.60–0.63); success flat-low.

### 4.7 — Change 23: DEPLOY SPEC CHANGE — human compass sector at power-on (R18g)
- **Problems:** 8 straight architecture attempts failed to recover heading; no
  IMU; no software-only fix left in budget.
- **Changes:** OBS_DIM 171 → 173; **new slots `[13,14]` = `cos/sin` of a quantised
  (8-sector, 45°) room↔odom heading fix**, a human input at power-on, constant for
  the run. All 5 checks re-run green (OBS_DIM changed). **REVERTED entirely** on
  the user's return: *"don't use a human-supplied compass — build a network that
  tells wall points from cone points, matches them to the known map, and
  localises."*
- **New problems:** none (short-lived; ~30 min of training before the revert).

### 4.8 — Change 24: heuristic wall/cone edge-score (R19, superseded)
- **Problems:** the user wants explicit wall-vs-cone discrimination.
- **Changes:** each scan bin gains a **3rd channel — `edge_score`** = how much its
  range dips below its neighbours' (cones = sharp dip; walls ≈ 0). Deterministic,
  from range values already in the scan → no privilege, identical sim/robot.
  OBS_DIM 171 → **235**. Fed into the LandmarkAttn query. **The edge-score channel
  and OBS_DIM=235 survive to Session 2.**
- **New problems:** honestly assessed to the user — a cheap heuristic *sharpening*,
  not the *learned* classifier described; and sharper cone-matching targets
  **position**, which was never the failure. R19 killed before any signal.

### 4.9 — Change 25: LEARNED wall/cone classifier (R21's recipe)
- **Problems:** need a properly-supervised per-bin wall/cone classifier, paired
  with the sign classifier, not replacing it.
- **Changes:** `env.py` — a privileged per-episode `_cone_gt` read from
  `world2d._last_hit_name` (zero extra sim cost), exposed via `info["cone_gt"]`,
  **never in the obs**. `net.py` — **`ScanEncoder.conecls`**, a per-token wall/cone
  logit from scan features alone; **it runs on every forward pass including the
  exported ONNX** (the `conecls` precedent for Change 27). `ppo.py` — BCE loss,
  `aux_wall_coef=10`, new `locW` print. New standing check: **conecls tensors
  confirmed present in the ONNX graph.** **`conecls` survives to the end.**
- **New problems:** see R21.

---

## Part 5 — Session 1 deadline: R21–R24 (2026-09-04 17:17 → 09-05 20:35, target 83–87%)

### 5.1 — R21 (Change 25, blind, 4M steps)
- **Problems:** does the learned wall/cone classifier finally break the heading
  wall?
- **Changes:** ran Change 25's recipe to 4M, both sensors, identical flags. New
  standing rule from the user: fixed 4M budget first; extend to 7.5M only if the
  trajectory plausibly extrapolates into 85–95% *specifically*.
- **New problems:** `locS` was the best any heading-adjacent metric looked early
  (0.85–0.91) but `locH` stayed 0.52–0.69; in-training success 1–5%. **`eval.py`
  (300 ep, 8 checkpoint/course combos): 0.0–0.7% cleared.** The `eval.py`
  deterministic result on **hero = 0.0/0.0/0.0/100.0 timeout** — a *pure freeze*,
  even though live logs showed nonzero collision/oob. → a new failure class.

### 5.2 — R22 (Change 26: entropy-anneal fix, blind, 4M)
- **Problems (Crucible):** the deterministic policy MEAN has collapsed to a
  freeze/hedge; stochastic training-noise was masking it. Root cause:
  `net.log_std` is a single global learned param, and `ppo.ent_final_frac=0.5`
  (from Change 11) keeps entropy ≥50% strength through the *whole* run → actively
  discourages `log_std` from shrinking → the mean never had to commit.
- **Changes:** `ent_final_frac` **0.5 → 0.05** (ppo.py only, one line, no net/obs/
  env/deploy change). **Kept for the rest of the project.** The freeze-basin
  signature is **gone** — every R22 eval checkpoint shows a real mix of
  collision/oob/timeout; the mean policy moves and commits.
- **New problems:** **clear-rate still 0.0–1.7%.** A moving, committed policy that
  still can't self-localise (`locH` ~0.50 lidar / ~0.67 sonar) drives the wrong
  way. The entropy diagnosis was right but *incomplete*.

### 5.3 — R23 (Change 27: loc estimate → policy input, blind, 2.6M)
- **Problems (Crucible):** every architecture put the self-localisation head
  *outside* the policy — supervised, then discarded. The policy re-derives "where
  am I" implicitly every episode.
- **Changes (net.py only):** route `self.aux`'s own 5-dim output back into the
  policy latent within the same timestep (`z3 = ln2(z2 + loc_proj(tanh(loc)))`).
  `loc` is still supervised by the privileged target, but its *computation* is
  100% non-privileged → **it is now kept in the exported ONNX**, on the `conecls`
  precedent. Flagged as a **hard-rule reinterpretation** (`self.aux` goes from
  "never exported" to "real exported non-privileged component; privileged *target*
  only"). `verify_ch27.py` born as a standing check (RTSG seq==streamed 5.07e-07;
  loc head present; no privileged-target tensor). **The routing and check
  survive.**
- **New problems:** **`eval.py` 0.0–0.3% cleared, hero = pure freeze again.**
  Feeding a *noisy* (still un-converged) heading estimate into the policy is no
  better than making it infer the noisy estimate implicitly.

### 5.4 — R24 (Change 28: human absolute heading at power-on — DEPLOY SPEC CHANGE, 3M)
- **Problems:** blind heading is exhausted (R21–R23 + 8 earlier archs). The one
  remaining lever changes the deploy contract.
- **Changes:** the operator supplies the robot's **absolute heading** at power-on
  (`policy_runner` `yaw0_deg`); position stays fully blind. One line in
  `world2d.reset()` (odom yaw seeded to the true spawn heading, no extra RNG →
  `regcap` byte-identical); `obs_spec` slots `[7,8]` now carry a real absolute
  heading; `check_obs_parity` seeds `yaw` from it. All 5 checks green. **REVERTED
  at the start of Session 2 on the user's veto** (*"I AM NOT TELLING IT WHERE IT
  IS"*).
- **New problems:** it **proved the diagnosis** — for the first time all project,
  `locH` *moved* (lidar ~0.33, sonar ~0.49–0.55, below the ~0.50–0.70 floor). But
  the policy collapsed into a **TOTAL FREEZE** — standing still every episode,
  ~2–4% in-training success, 94–98% timeout, `ep_ret` −82 to −88, `eval.py`
  **0.0/0.0/0.0/100.0 on all 4 sensor×course combos.** Handing the policy a good
  heading made "don't move" *strictly dominant* (no wrong-direction commit;
  timeout penalty < collision/oob penalty). **Problem split:** localisation
  solvable, navigation is a policy/reward freeze basin. **Deadline 20:35 9/5
  reached — target NOT met** (best real `eval.py` across R21–R24: 1.7%).

---

## Part 6 — Session 2 deadline: R25–R33 + behaviour cloning (2026-09-05 21:47 → 09-06 09:00, target 85%)

### 6.1 — Change 29: `W_FAR` — non-telescoping far-from-goal bleed (R25, still blind, 600k)
- **Problems:** from the R24 curve — the policy *can* drive (24% cleared at cur
  0.00) but progressively **freezes** as curriculum ramps. `shape =
  W_APPROACH·(prev_gd − gd)` **telescopes exactly to zero on a freeze**, so
  standing still costs only `Σ(W_TIME + W_IDLE) ≈ −86/episode` — which beats
  risking a −10 collision from a hard spawn.
- **Changes:** **new `W_FAR = 0.03`** — every step the footprint is *not* in the
  goal disc: `r −= W_FAR·min(1, gd/6)`. Does **not** telescope → a freeze far from
  the goal is no longer "safe". `W_IDLE` 0.06 → **0.10**. `check_reward.py` gets
  new tests. **Kept — `W_FAR` broke the R24 freeze basin** (R25 at cur 1.0:
  timeout 49% / collision 35% / cleared ~4–8%, vs R24's 96% freeze).
- **New problems:** the un-frozen *blind* policy is a **flailing driver** — `locH`
  still ~0.63, so it drives around crashing (~1.5% cleared). It needs to *know
  where the goal is*.

### 6.2 — `src/robot/localize.py` — startup-spin geometric localiser (NEW)
- **Problems:** Change 28's human heading was **reverted**. Need blind self-
  localisation without learned SLAM (8+ archs failed) and without a human input.
- **Changes (the user's own design):** on power-on the robot holds **completely
  still** ~1.6 s while the sensor head sweeps; the sparse `(bearing, range)`
  stream is accumulated, then a **Monte-Carlo scan match** against the known room
  + 14-cone map recovers `(x, y, yaw)` + confidence — a coarse hypothesis grid
  (0.40 m / 7.5° over 360°, precomputed) + 2 local refines; **short returns
  weighted 3×** in the score (breaks the ~180° antipodal flip). **Not a chassis
  spin** — no encoders, so open-loop odom drifts 10–30° over a turn and smears the
  cloud; stationary keeps the frame offset = the constant spawn yaw. Integrated
  into `env._startup_localize()` + `policy_runner`'s power-on routine (byte-
  identical) → **RTSG stays zero** (`check_obs_parity` 1e-6; `regcap` 400/400 —
  the spin runs *after* the spawn draw). **Kept — blind global self-localisation
  is SOLVED** (lidar ~85% of plops resolve <5° / <10 cm; `locH` → ~0.42, `locP` →
  ~0.08 in training).
- **New problems:** (a) **sonar was ~random** (p50 92° error) — the 30°-wide
  HC-SR04 cone reports the *nearest* surface in ±15° but the matcher cast a pencil
  ray → **fixed:** predict range as `min` over a **9-ray fan** + widen σ to 0.26 →
  **sonar ~84% resolve <10°** (fan/σ auto-derive from `beam_half_deg`). (b) the
  spin adds ~0.4 s per env reset → throughput dropped; mitigated with a float32 /
  cone-loop / coarser-grid speed pass + a `localize_on_reset=False` flag for the
  `check_reward` spawn tests.

### 6.3 — R26 (localiser + `W_FAR`, blind)
- **Problems:** does a localiser-seeded pose let the policy navigate?
- **Changes:** R25's recipe + the localiser seeding odom.
- **New problems:** `locH` fell 0.66 → 0.46–0.50 and out-of-bounds fell 25% → 6%
  (the policy *did* learn the room boundary), but **success declined 25% → 13% and
  collision rose to 55%** as curriculum ramped — *worse* than blind R25. With the
  goal direction now known, the policy **beelines straight through the cone
  field**. The reward has *no* cone-avoidance gradient — only −10 on contact.

### 6.4 — Change 30: reference-nav dense terms (R27)
- **Problems:** R26 beelines and crashes.
- **Changes (from `reiniscimurs/DRL-robot-navigation` + IPAPRec):** three
  privileged per-step terms under a `_REF_TERMS` master switch — **`K_FWD = 0.05`**
  (reward speed *toward the goal*, gated by heading so orbiting earns nothing),
  **`K_SPIN = 0.02`** (anti-pirouette), **`K_PROX = 0.05`** (penalty within
  `PROX_D = 0.45 m` of a cone — the missing "ease off" gradient). `check_reward`
  gets `test_ref_terms`. **The terms and the switch survive.**
- **New problems:** helped briefly (collision 30% at cur 0.10) then **reverted to
  50–62%** as spawns spread. The K_PROX gradient was 7× weaker than the −10
  collision it prevents and too narrow to steer a 0.3 m/s approach.

### 6.5 — Change 31: stronger collision + proximity (R28)
- **Problems:** K_PROX too weak.
- **Changes:** `W_COLLIDE` **10 → 25** (a mid-field crash must net clearly
  negative — "dive, bank ~+25 shape, crash −10 = +15" was reinforcing the dive);
  `K_PROX` 0.05 → 0.18; `PROX_D` 0.45 → 0.75 m.
- **New problems:** over-suppressed — collision dropped to **24%** but the policy
  **balks** (timeout 55%+ and climbing, success declining to 12%). R25–R28 now
  **bracket** it: weak → crash, strong → freeze, the middle (R26/R27) → ~20%.

### 6.6 — Change 32: free the final approach + non-telescoping closing pull (R29, R30)
- **Problems:** the goal disc is ringed by 5 cones (x 4.55–5.33; goal x 5.84); a
  proximity penalty *there* made R28 balk at the final gauntlet.
- **Changes:** `W_COLLIDE` 25 → **14**; `K_PROX` 0.18 → 0.09, `PROX_D` 0.75 →
  0.55 m, **gated OFF when `gd ≤ NEAR_D = 1.5 m`**; **new `K_NEAR = 0.06`** —
  `+K_NEAR·(1.5 − gd)/1.5` every step within 1.5 m and not-in-goal — `W_FAR`'s
  non-telescoping mirror, a pull *through* the final stretch. `test_ref_terms`
  extended. **The terms survive.**
- **New problems:** R29 (moderate) → back to a **beeliner** (collision 55%,
  timeout 6%). R30 (+ `ent_coef 0.045` + fast 400k curriculum) → same **~15–17%
  plateau**. Entropy sweeps (0.02–0.045) and curriculum-speed sweeps (250k–1.1M)
  do nothing.

### 6.7 — Change 33: egocentric polar goal in the obs (R31)
- **Problems (from research):** LeRobot has *zero* learned SLAM; the canonical
  DRL-nav stack feeds a **~24-number obs — ~20 raw body-frame laser bins +
  `[goal_dist, goal_bearing_rel_heading, prev_v, prev_w]`** — an *egocentric polar
  goal* + a body-frame instantaneous scan + a simple dense reward. We built a
  learned-SLAM system; the polar goal is the ingredient we lack.
- **Changes (`obs_spec.py` only):** append **3 slots** — `min(goal_dist/diag, 1)`,
  `cos(gbear)`, `sin(gbear)` where `gbear = wrap(atan2(GY−y, GX−x) − yaw)` from the
  localiser-seeded pose. **OBS_DIM 235 → 238**; `net.py`'s `PROP_DIM` auto-widens
  43 → 46, no net edit. RTSG re-verified at 238-dim (all checks green). **The
  polar goal is kept.**
- **New problems:** R31 plateaued/declined to ~13% through cur 0.5. And R31's
  checkpoint (killed at cur 0.49) **collapsed on `eval.py` hero — 0% cleared / 98%
  out-of-bounds** (the deterministic mean is "drive forward"; it never trained
  through cur 1.0 → never learned to stay in bounds). **Killing runs before cur
  1.0 was a mistake all session.**

### 6.8 — Behaviour cloning: `expert.py` + `bc_pretrain.py` (NEW)
- **Problems:** 7 PPO configs, ~20% ceiling — PPO isn't discovering the weave. The
  LeRobot/HIL-SERL pattern: warm-start from an expert, then RL.
- **Changes:** **`sim/rl/expert.py`** — a *privileged* A* planner on a coarse
  occupancy grid of the known static cone map + pure-pursuit. TRAINING-ONLY (reads
  true pose; never imported by `policy_runner`; never exported). A first
  potential-field version **timed out 82%** (local-minimum trapping); the tuned A*
  version clears **64% / 0% collision** standalone. **`sim/rl/bc_pretrain.py`** —
  roll the expert through the VecEnv at cur 1.0, recurrent `MSE(policy_mean,
  expert_action)`, save a checkpoint `train.py --resume --resume-weights-only` can
  pick up. **Both files are in the repo as the documented path forward.**
- **New problems:** BC MSE converged 0.05 → 0.011 but the closed-loop policy
  **still cleared 0–5%** (random 4.7% / hero 0%). The imitation is on the
  *localiser-seeded* obs, not the expert's privileged true pose (~20% of episodes
  the localiser flip makes the polar goal point backward → drives OOB), and there
  was no time to drive MSE < 0.003 and then PPO-finetune. Abandoned ~02:41.

### 6.9 — R32 → R33 (final uninterrupted runs)
- **Problems:** every deterministic *and stochastic* eval at full difficulty (R31,
  R32-live 1%/1%, the BC checkpoint) clears **0–5%** — navigation genuinely isn't
  learned, not a mean/noise artifact.
- **Changes:** R32 (ent 0.02, curriculum 800k, uninterrupted) — trains through cur
  1.0 so the eval isn't a killed-mid-curriculum artifact. Then R33 (ent **0.035**
  — R32's ent 0.02 *degraded* it to 6% success / 42% OOB by cur 0.67). R33 reached
  cur 1.0 at **~3.5% in-training success**; killed at step ~880k.
- **New problems / final state:** `policy_lidar.pt` (R33 best-at-cur-1.0, 238-dim),
  `eval.py` 300 ep, deterministic:

  | course | cleared | collision | out-of-bounds | timeout |
  |---|---|---|---|---|
  | hero | **0.7%** | 69.3% | 30.0% | 0.0% |
  | heldout | **0.7%** | 28.7% | 70.7% | 0.0% |
  | random (plop-anywhere) | **4.3%** | 46.0% | 49.7% | 0.0% |
  | random (STOCHASTIC sampling) | 2% | 57% | 41% | 1% |

  **Target missed (0.7% vs 85%).** Failure mode at full difficulty: **collision +
  out-of-bounds ≈ 95–99%, timeout ~0%** — the policy drives decisively at the goal
  and into a cone or the wall. **No sonar policy was trained** (CPU budget spent
  on the localiser + 9 lidar runs + BC).

---

## The wall, three ways forward (from `NIGHT_REPORT.md` SESSION 2)

1. **Much more compute** — 5 M+ steps with a 1.5 M+ curriculum, not 2.6 M / 800 k.
   Every run was CPU-bound at ~125 steps/s on Miryam (i7-1355U, 48 envs, no GPU).
2. **A body-frame instantaneous scan** — the current scan is odom-world-frame and
   *accumulated* (a deliberate PLAN-v2 choice, made *for* localisation). Now that
   the localiser is an external geometric front-end, the in-episode scan could
   revert to a robot-frame scan — the reference-nav input. Needs a `net.py` change
   + full RTSG re-verify.
3. **The demonstration bootstrap done properly** — tune the A* expert
   (`expert.py`) to ~90%, drive BC (`bc_pretrain.py`) to MSE < 0.003, then a full
   PPO finetune. ~6 clear hours.

## What is invariant across every iteration above

- **RTSG stayed exactly zero.** `check_obs_parity` (1e-6), `regcap` (byte-
  identical spawn), `verify_ch27` (seq==streamed ActorOnnx 5.07e-7 + ONNX io
  `{obs,h_in,action,h_out}` + no privileged target), `check_reward` — re-run green
  after every net / obs / env / reward change, for the whole project.
- **`V_MAX`, `W_MAX`, `HOLD_S`, `EP_LEN_S`, `DT`, the sensor model, the wheelbase**
  — never touched.
- **Position localisation always converged** (`locP` ~0.08–0.25). **Absolute
  heading never did** from geometry alone — solved only by the Session-2 explicit
  geometric localiser (spin + scan-match).
- **In-training success% was never a safe proxy** for the real `eval.py` bar — it
  ran 2–25% on the favourable curriculum-ramp spawn distribution while the true
  fixed-course number was 0–5% the entire project.
