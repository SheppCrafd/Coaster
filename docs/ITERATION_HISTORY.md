# Iteration history — the whole controller arc

Every approach tried for the RL controller, chronological, with the result and
whether it survived into the final product. The blow-by-blow with timestamps and
step counts is `sim/rl/ladder_log.md`; the session narratives are
`sim/rl/NIGHT_REPORT.md`. This page is the scannable index.

**Bar:** ≥83–87% cleared on `--course hero` AND deploy-conditions (`--course
random` = plopped anywhere / any rotation), BOTH sensors, real-to-sim gap (RTSG)
exactly zero, identical recipe (only `--sensor` differs).

**Final result (2026-09-06, met):** lidar hero 100% / random 85.6%,
sonar hero 100% / random 93.3%. RTSG zero.

---

## Session 1 — 2026-09-05 — end-to-end PPO, blind self-localisation is the wall

Goal: one recurrent PPO policy per sensor that drives end-to-end from the beam +
odom + known map. `sim/rl/{train,ppo,env,net}.py`.

| run(s) | what changed | result | verdict |
|---|---|---|---|
| R1–R4 | reward rework (non-farmable shaping, spawn-band curriculum, solid perimeter walls), 4M-step pairs | collapse / hang at ~490k every time; success fades as curriculum → 1.0 | recipe kept, but nav not learned |
| R5–R14 | obs redesign (binned range scan + odom anchor, Changes 7–17), GRU-256→384, heading-weight sweeps, `--view` dashboard | `success` peaks ~20–25% mid-curriculum, always fades to ~1–8% at cur 1.0 | in-training % is curriculum-ramp noise, not real |
| R15–R17 | **two-phase schedule**: a localisation pre-train (`--pretrain-loc`) then full PPO; `locP` / `locH` / `locS` aux losses | `locP` (position) converges ~0.15–0.22; **`locH` (heading mod-π) never below ~0.50 lidar / ~0.67 sonar** | position learnable, heading is not |
| R18 / R18b–g (Change 19) | landmark cross-attention (scan tokens query the cone/goal/wall map), multi-head; entropy sweeps 0.02–0.045; curriculum 250k–1.1M | 6+ architectures, `locH` stuck in the same band every time | **structural finding: blind global heading self-localisation from one throttled beam sample per step in a near-rectangular room is an information problem, not a tuning one** |
| R21 (Change 25) | learned per-token wall/cone classifier (privileged label, non-privileged compute — kept in the export) + a forward-sign head | eval 0.0–0.7%; deterministic policy *freezes* on hero | freeze was a real secondary bug → R22 |
| R22 (Change 26) | `ent_final_frac` 0.5→0.05 so the entropy anneal actually drives `log_std` down | freeze gone, policy commits — **but clear-rate still 0–1.7%** (commits to the wrong heading) | confirmed: the deterministic mean policy, not sampling noise, is what fails |
| R23 (Change 27) | feed the `aux` pose/heading estimate back into the policy latent (same timestep); it now reads only the obs → part of the exported graph | eval 0.0–0.3% — an explicit wrong heading is no better than an implicit one | **RTSG rule reinterpreted**: `aux`/`loc` head is an *exported non-privileged component*, privileged *loss target* only. Carries forward. |
| R24 (Change 28) | **deploy-spec change**: operator types the absolute start heading at power-on | first time `locH` moved (→ ~0.33 lidar) — so heading ambiguity *was* the blocker; but the policy then collapsed to a total freeze (standing still is safe under the reward) | **user vetoed** ("I am not telling it where it is"). Reverted in Session 2. |

**Session 1 outcome:** target missed. Finding filed:
`docs/…Blind Heading Self-Localisation Is the Structural Wall.md`.

---

## Session 2 — 2026-09-06 (early) — localisation SOLVED, navigation is the new wall

Change 28 reverted — deploy is fully blind again. Localisation solved with an
explicit geometric front end instead of more learned SLAM.

| change | what | result | verdict |
|---|---|---|---|
| **`src/robot/localize.py` `SpinLocalizer` (NEW)** | robot holds still ~1.6 s, sensor sweeps; Monte-Carlo scan-match of the sparse `(bearing,range)` stream vs the known room + 14 cones (coarse grid + 2 local refines); short returns weighted 3× to break the ~180° flip; confidence = inlier-frac × margin | **lidar ~85% of plops resolve <5° / <10 cm; sonar ~84%** after a cone-fan fix (predict range as `min` over a 9-ray fan, σ 0.26 — the wide HC-SR04 cone reports the nearest surface in ±15°). `locH` → ~0.42, `locP` → ~0.08 in training. | **KEPT — blind global self-localisation is solved.** Shared sim + robot → RTSG zero. Not a chassis spin (no encoders → open-loop heading smears the cloud); the sensor head sweeps on its own. |
| R25 (Change 29) `W_FAR` | non-telescoping far-from-goal bleed — broke R24's freeze basin | freeze gone (cur 1.0: 49% timeout vs 96% freeze); blind flailing driver ~2% cleared | reward change kept, nav still not learned |
| R26 | localiser + `W_FAR` | policy knows where the goal is, **beelines through the cone field** — collision 55%+ | has "go to goal", lacks "avoid" |
| R27 (Change 30) | reference-nav dense terms `K_FWD` / `K_SPIN` / `K_PROX` (from `reiniscimurs/DRL-robot-navigation` + IPAPRec) | brief help (collision 30% at cur 0.10) → 52–62% as spawns spread | — |
| R28 (Change 31) | `W_COLLIDE` 10→25, `K_PROX` up | over-suppressed: collision 24% but the policy *balks*, timeout 55%+ | R25–R28 bracket it: weak penalty → crash, strong → freeze, middle → ~20% |
| R29–R30 (Change 32) | `W_COLLIDE`→14, `K_NEAR` closing pull, `K_PROX` gated off in the final approach; entropy + curriculum-speed sweeps | same ~15–25% plateau | — |
| R31 (Change 33) | egocentric polar goal added to the obs (`goal_dist`, `cos/sin` bearing-to-goal in body frame), `OBS_DIM` 235→238 | ~15% and declining through cur 0.5 | the reference-nav ingredient we lacked; didn't move it |
| R32 / R33 | final uninterrupted runs, ent 0.02 / 0.035, full curriculum | R33 reached cur 1.0 at ~3.5% in-training; **hero 0.7% / heldout 0.7% / random 4.3%** deterministic | — |
| **BC attempt** | `sim/rl/expert.py` (privileged A* + pure-pursuit, 64% clear standalone) + `sim/rl/bc_pretrain.py` (recurrent MSE clone) | MSE 0.05 → 0.011, **closed loop still 0–5%** (imitation on the localiser-seeded obs, not the expert's true pose; ~20% of eps the flip makes the polar goal point backward); no time to finetune | — |

**Session 2 outcome:** target missed again, but **end-to-end learned navigation
is a known-hard sparse-reward problem and is abandoned.** Nine PPO runs + BC,
every full-difficulty eval ≤5%.

---

## Session 3 — 2026-09-06 — the hybrid pipeline — BAR MET

Stop asking the net to drive. It does **one** learned thing (the fore/aft sign);
everything else is classical, and the pose estimate is kept honest.

| change | what | result | verdict |
|---|---|---|---|
| **Change 35 — IMU + wheel encoders** | `src/robot/odometry.py` (MPU-6050 gyro I²C 0x68 + dual Hall quadrature encoders BCM 16/20/21/26); heading from measured yaw-rate, position from measured encoder speed. `world2d.Dynamics` gains `gyro_scale/bias/noise` + `enc_scale/noise` (per-episode DR); `imu_bracket` CAD, `verify_fit` 37/37. | cuts heading drift ~25°→~2°, position ~0.7 m→~0.1–0.4 m over an 18 s run | **KEPT.** Replaces the open-loop command-model dead-reckon. |
| Odom noise model → BOM datasheet | `gyro_bias` σ 0.0020→0.0010, `gyro_noise` 0.005→0.0035, `enc_scale` ±1.5%→±0.8%, `enc_noise` 0.004→0.003 | halves between-refine drift | **KEPT**, flagged as datasheet-derived pending real measurement (`BUILD.md` §3.2) |
| **`src/robot/navigator.py` (NEW)** | A* on `course.CONES_XY` + `_WALL_MARGIN` band + pure-pursuit + a narrow last-resort beam-reactive guard | **100% on the TRUE pose** (40/40 hero); ~37% on the drifted odom pose | KEPT. Wall margin 0.30 / 0.15 m were measured — worse (squeezed the corridor, raised collisions); settled 0.11 m. Beam guard retuned narrow (30° / 0.26 / 0.13 m) — a wide 55° / 0.40 m co-pilot over-braked on every cone (96% timeout). |
| Goal-region re-localise | a stationary `SpinLocalizer.solve()` partway down the course | **catastrophic** — partial sweep matches the wrong room end ~3/4 of the time (`odom_err` >5 m, robot into a wall) | **REMOVED** (`Navigator.want_relocalize` kept as an inert always-False attr) |
| **`src/robot/localize.py` `TrackingLocalizer` (NEW)** | continuous **bounded** local scan-match: every ~14 steps, `_predict` over a ±0.25 m / ±3° box around the running odom→room correction `T`, rolling ~1.6 s beam window, low-pass blended | **plain hybrid 37% → 100% / 86%** on hero / random | **KEPT — the unlock.** Bounded box can't reach the flipped room end, so it only corrects drift. `apply_T` + `track_step` shared byte-identically eval ↔ robot. |
| Sonar checkpoint | `bc_pretrain.py --sensor ultrasonic` (identical flags), stopped ~round 120/700 (converged: `act_mse` 0.01, `locP` 0.03, `locH` 0.10) | sonar hero 100% / random 93% | KEPT |
| **Localisation-health governor** | `TrackingLocalizer.conf` (rolling scan-match quality) → `speed_cap_from_conf` → `Navigator.action(speed_cap=)`. Strong version: 0.55 speed floor. | 0.55 floor cost ~3% extra timeouts on `--course random` for **no cleared-rate gain** | **KEPT GENTLE** — retuned so `conf ≥ 0.55` (normal sim range) → no effect; only a real collapse (`conf ≤ 0.35`) eases to a 0.85 floor. Sim no-op (confirmed 100 / 85.6 / 100 / 93.3), real-hardware safety margin. Monotone-safe; `check_nav_parity` asserts `speed_cap ≤ 1.0`. |
| **`loc[0:2]` tracker prior** | fold the net's position estimate into the scan-match refine, agreement-gated (only when it agrees within 0.30 m, then 25% weight) | **85.6% vs 86% on `--course random`** (180 ep sharded) — no help | **REVERTED** (`_LOC_PRIOR_ON = False`; plumbing + agreement gate kept). The net's position estimate isn't accurate enough to beat the bounded scan-match. |

### Session 3 tooling (pure wins, kept)

- **Hybrid viewer** — `sim/rl/view2d.py` / `view_web.py` run the real deploy
  pipeline by default (`rollout.HybridDriver` / `step_frame_hybrid`); `--raw` =
  the ignored net-drives path. Watch the robot localise + thread the cones, no
  hardware.
- **`sim/rl/check_nav_parity.py` (NEW)** — replays one fixed `(odom, loc, beam)`
  sequence through the shared pipeline twice, asserts byte-identical `(v, w)` +
  tracker `T` + bounded governor.
- **`sim/rl/eval.py --seed0`** — shard a big eval across cores (N copies,
  staggered seed, sum the counts).

---

## What's in the final product

| component | learned? | file |
|---|---|---|
| obs builder | no | `src/robot/obs_spec.py` |
| startup global self-localise | no (Monte-Carlo scan-match) | `localize.SpinLocalizer` |
| **fore/aft 180° sign** | **YES — the only learned thing in the deploy loop** | net `loc[4]` → `navigator.pose_for_nav` |
| continuous bounded drift correction | no (local scan-match) | `localize.TrackingLocalizer` + `track_step` |
| A* path-plan + pure-pursuit + beam guard | no | `src/robot/navigator.py` |
| localisation-health speed governor (gentle) | no | `localize.speed_cap_from_conf` |
| onboard odometry (IMU + encoders) | no | `src/robot/odometry.py` |

The net's `action` (steering) head is exported but **ignored** at deploy.

## Tried and cut

| idea | why cut |
|---|---|
| end-to-end learned navigation (9 PPO runs, BC, DAgger) | known-hard sparse-reward obstacle nav; every full-difficulty eval ≤5% |
| operator-supplied start heading (Change 28) | user veto — deploy must be fully blind |
| goal-region `SpinLocalizer` re-solve | catastrophic — wrong room end ~3/4 of the time |
| strong localisation-health governor (0.55 floor) | +3% timeouts, no cleared-rate gain |
| `loc[0:2]` position prior into the tracker | 85.6 vs 86 — net position estimate not accurate enough |
| wide beam-reactive guard (55° / 0.40 m) | over-braked on every cone — 96% timeout |
| A* grid wall margin 0.30 / 0.15 m | squeezed the cone corridor, raised collisions net |

## Remaining headroom (not attempted — needs a retrain)

- Learned per-bearing **obstacle-risk field** feeding the beam guard (react
  earlier / smoother). Monotone-safe. Needs a `net.py` head + `bc_pretrain.py`
  label term + full RTSG re-verify.
- Learned **"stuck" flag** → navigator backs up and replans. Monotone-safe.
  Same cost.
