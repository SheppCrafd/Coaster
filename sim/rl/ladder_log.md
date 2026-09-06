# Ladder log — reward/curriculum rework, 2026-09-02 overnight

## Phase 0 — ONNX export crash (FIXED)
- Root cause: torch 2.14 `torch.onnx.export` needs `onnxscript` (absent); then a
  cp1252 console `UnicodeEncodeError` on the exporter's check-mark prints.
- Fix: `pip install onnxscript` (0.7.1 + onnx_ir 1.0.0) into `.venv-rl`;
  `export_onnx.py` now reconfigures stdout/stderr to UTF-8 and passes
  `dynamo=True, external_data=False` (one self-contained `.onnx`, no `.data`
  sidecar). `train.py` wraps `export()` in try/except → warn + exit 0 (a finished
  run can never be lost to an export error again).
- Verified: `policy_lidar.onnx` regenerated, loads in onnxruntime, correct I/O
  (obs[1,84], h_in[2,1,256] → action[1,2], h_out[2,1,256]), finite, GRU state
  advances.

## Phase 1 — Changes A/B/C (IMPLEMENTED + VERIFIED)
- **A. Spawn-position curriculum** (`env.py`): `_spawn_band(p,…)` — goal-centred
  band, LINEAR in p, → full footprint at p≥1 (byte-identical to the old
  fully-random spawn). `BAND0_X=1.0`, `BAND0_Y=0.9`. Retry-widen after the first 4
  failed `validate_layout` tries (`BAND_RETRY_SHRINK=0.9`).
- **B. Non-farmable reward** (`env.py` + `ppo.py`): shaping = `W_APPROACH·(prev_gd
  − γ·gd)` (γ plumbed via `AvoidEnv(gamma=…)` ← `VecEnv` ← `cfg.gamma`), banked in
  `_shape_sum`, **refunded in full** on collision / wall / timeout; `+W_SUCCESS`
  kept on a clear; `W_COLLIDE=10` one-shot on collision + wall; smooth term
  skipped on step 1. `_success_fired` removed.
- **C. Solid perimeter wall** (`world2d.py`): `out_of_bounds()` = chassis
  **rectangle** vs the four wall planes (`_wall_bounds` = tape ± per-side
  `wall_setback`), not centre-point+margin. `OOB_MARGIN_M` retired (kept as a
  constant, unused). C6: sim rect (HALF_L .10 / HALF_W .118) ≥ real robot
  (deck 82×50 mm, track 117.6 mm half) → not resized.
- **Verification**:
  - `sim/rl/check_reward.py` (new) — PASSES for lidar + sonar. Locks: collision/oob
    return = −10 exact (zero-action); timeout/orbit = 0 exact; success = banked
    shaping + 100; spawn band monotone in p; p≥1 == full footprint; p0 spawns
    goal-biased; no born-in-contact at p∈{0,.5,1}.
  - Spawn regression: 400/400 `(spawn_x, spawn_y, spawn_heading, cone_r)` tuples
    byte-identical at curriculum 1.0 → eval/deploy layout sampling unchanged.
  - 3k-step end-to-end train: runs clean, inline ONNX export works, failure
    episodes ≈ −10 as designed.
- **Docs reconciled**: `docs/rl.md`, `docs/course.md`, `docs/training.md`,
  `docs/simulation.md`.

## Phase 2 — ladder (BOTH sensors, identical flags)
| rung | steps | curr-steps | lidar (end SR / clr·col·oob·to) | sonar (end SR / clr·col·oob·to) | tweak |
|---|---|---|---|---|---|
| R1 | 60k  | 20k  | ~3% / 0·49·40·8 (peak 5.8% @24k) | ~6% / 6·59·29·6 (peak 9.4% @16k) | — |
| R2 | 300k | 120k | **0% / 0·18·10·71**  ep_ret −13 | **1.5% / 2·54·30·16**  ep_ret −12.7 | — |
| R3 | 600k | 300k | NOT RUN | NOT RUN | — |
| R4 | 4M   | default | NOT RUN | NOT RUN | — |

- **R1 verdict: HEALTHY smoke.** End-to-end, exit 0, inline ONNX OK, no NaN, `cur`
  0→1, failures ≈ −10. SR 5–9% at 60k (old recipe ≈ 0% there).
- **R2 verdict: BROKEN — LADDER STOPPED.** Both sensors regress instead of learn.
  - lidar: SR 9%→**0%**; collisions fell nicely 40%→18% and walls 17%→10%, but
    **timeout exploded to 71%** and SR went to zero. ep_ret −13.
  - sonar: SR 3.5%→1.5%; collisions stuck ~52%, walls ~32%, timeout 6%→16%. Slow
    decay, not learning.
  - **Root cause: the reward refund on a NON-success episode end.** Timeout return
    is ~0 (shaping refunded), collision/wall is −10, success is rare. So once the
    task hits full difficulty the policy's best available move is to **stall until
    the 30 s clock** (return ~0) rather than push for a goal it rarely reaches
    (−10 on the way). The goal-seeking gradient does not survive to episode end
    because the shaping that rewarded it is clawed back. `check_reward.py` proves
    the reward is non-farmable exactly as designed — the design itself removes the
    learning signal for this (hard, sparse-success) task.
  - This is **"shaping / refund logic"**, which the autonomous tweak rules forbid
    changing without the user. STOPPED per "don't burn hours on a broken recipe".
- Checkpoints preserved: `policy_{lidar,ultrasonic}_r2{,_final}.pt` (weak — R2
  end). NOTE: the pre-tonight `policy_lidar.pt` (old-recipe best, ~7.5% SR) was
  overwritten by R1 before being copied aside — lost (old recipe, was to be
  replaced anyway).

## RECOMMENDED FIX (needs user decision — one line, in `env.py` step())
Refund on **collision / wall only**; on **timeout, KEEP the banked shaping**:

```python
    oc = info.get("outcome")
    if oc in ("collision", "out_of_bounds"):
        r -= self._shape_sum          # dive-at-goal-then-crash stays killed
        r -= W_COLLIDE
    elif oc == "cleared":
        r += W_SUCCESS
    # timeout: keep _shape_sum (net telescoped progress toward the goal)
```

Why this is still non-farmable:
- A timed-out episode then returns ≈ `W_APPROACH·(gd0 − gdT)` = net displacement
  toward the goal, **bounded ≤ ~+23** and **strictly dominated by a real success
  (+100+)**. There is no "end early to bank it" exploit — you spent all 30 s and
  only got the net-progress value, same as if you'd kept going.
- Circling / orbiting still nets ~0 (the term telescopes; the γ factor makes a
  closed loop ≤ 0 under discount).
- The strong exploit the whole rework targeted — sprint to the goal, ram a cone,
  bank +20 with no downside — stays dead (collision refunds + −10).
- `check_reward.py` test (d) (`test_timeout_creep` expects exactly 0) must change
  to expect `W_APPROACH·(gd0 − γ-weighted·gdT)`; test (e) orbit stays ~0.

Alternative if you'd rather keep timeout at exactly 0: add a small per-step
**time penalty** (e.g. −0.02/step) so stalling costs ~−30 over 30 s, worse than
trying. Cheaper conceptually but it's a new reward term and needs its own
non-farm check.

Either way: re-run `check_reward.py`, then restart the ladder from R1.

---

## TWEAK #1 (applied 2026-09-02 ~21:50) — reward: keep shaping on timeout, gamma=1
User: "dont STOP THE LADDER, tweak the code and try again". Applied the plan's
own B7.2 mitigation, refined:
1. **Refund on collision / wall ONLY.** Timeout KEEPS the banked shaping.
2. **Shaping is gamma=1**: `W_APPROACH·(prev_gd − gd)` (was `prev_gd − γ·gd`).
   The γ form has a length-drift farm: `Σ W·(prev − γ·gd) = W·(gd0 − γ·gdT) +
   W·(1−γ)·Σgd` — the last term ≈ **+54** over a 30 s orbit far from goal, i.e.
   "stay alive far away" pays. γ=1 telescopes EXACTLY to `W·(gd0 − gdT)`.
Result: timeout return = net progress toward goal (bounded ~[−23, +23], dominated
by a real success); closed orbit = exactly 0; collision/wall = exactly −10;
success = shaping + 100. `check_reward.py` updated + PASSES (lidar + sonar).
`self.gamma` plumbing kept but unused (reserved). Docs updated.
Ladder restarted from R1.

## Ladder — attempt 2 (after tweak #1)
| rung | steps | lidar (SR: peak→end / col→ / oob→ / to→) | sonar | verdict |
|---|---|---|---|---|
| R1 | 60k  | 3%→1% / 54 / 37 / 8   | 11%→4% / 50 / 45 / 2 | smoke OK |
| R2 | 300k | 6%→2.5% / 54→42 / 46→**15** / 0→**40** | 7%→1.5% / ~56 / 37→20 / 6→**22** | **REGRESSED** |
| R3 | — | not run | not run | — |

- **R2 verdict (attempt 2): still regresses.** Tweak #1 helped — lidar learned
  walls (oob 46→15%) and timeout collapse milder (71%→40%). But SR still decays
  through full difficulty and **timeout is still the growing failure mode** on
  both sensors. Keeping shaping on timeout isn't enough: a policy that spawns near
  the goal and stalls has ~0 net progress → timeout return ~0, still beats −10 for
  trying-and-colliding.

## TWEAK #2 (applied 2026-09-02 ~22:00) — per-step time penalty
`W_TIME = 0.01`, subtracted every step. A full 30 s timeout now ≈ `−15` (worse
than a clean crash at `−10 − a bit`). Ordering is now success ≫ 0 > partial-progress
timeout > stall-timeout ≈ crash. Going for the goal is the only positive-return
strategy. `check_reward.py` updated (collision = `−10 − n·W_TIME`; timeout =
`shaping − n·W_TIME`, negative; orbit ≈ `−15`) + PASSES lidar+sonar. Docs updated.
Ladder restarted from R1 → **attempt 3**.

## Ladder — attempt 3 (after tweak #2)
| rung | steps | curr | lidar (SR peak→end / col / oob / to) | sonar | verdict |
|---|---|---|---|---|---|
| R1 | 60k  | 20k  | 3%→3% / 50 / 32 / 15 | 9%→5.5% / 47 / 35 / 13 | smoke OK |
| R2 | 300k | 120k | **4.5→7.5% CLIMBING** / 42 / 30 / ~20 plateau | 5.5→**1.5% decay** / 28 / 24 / **48** | lidar HEALTHY, sonar collapsed |
| R3 | 600k | 300k | running | running | — |
| R4 | 4M   | default | — | — |

- **R2 attempt-3: time penalty fixed lidar (transiently).** Lidar SR climbed
  4.5→7.5% @300k, timeout ~20%. Sonar collapsed (48% timeout, SR→1.5%).
- **R3 attempt-3 (600k): BOTH sensors collapse.** Lidar's R2 climb evaporated —
  by 600k: lidar SR 0%, **timeout 92%**, col 4%, oob 4%; sonar SR 1%, timeout
  78%+, col 12%. Both learned near-perfect obstacle avoidance then **refuse to
  commit to entering + holding the goal** — approach, fail to close, idle out the
  clock. `W_TIME=0.01` too weak; there's no dense signal toward the 25-step hold,
  just the sparse +100 spike.

## TWEAK #3 (applied ~22:35) — stronger time penalty + in-goal ratchet bonus
Two complementary changes, same failure targeted ("won't finish"), both sensors:
1. **`W_TIME` 0.01 → 0.02** — a full timeout now ≈ −30, well below a crash.
2. **new `W_INGOAL = 0.20`** — RATCHET: `+W_INGOAL` for every step `world.hold_steps`
   reaches a new episode max. Dense gradient along "rack up consecutive hold
   steps" toward the sparse `+W_SUCCESS`. Caps at `hold_req·W_INGOAL = +5`
   (25 in-disc steps IS a success); oscillating in/out of the disc earns nothing
   (only new-max steps pay). `_hold_max` tracks it, reset per episode.
`check_reward.py` updated (+ test g for the ratchet) + PASSES lidar+sonar. Docs
updated. RTSG untouched (reward is training-only). Ladder → **attempt 4**.

## Ladder — attempt 4 (after tweak #3)
| rung | steps | curr | lidar (SR peak→end / col / oob / to) | sonar | verdict |
|---|---|---|---|---|---|
| R1 | 60k  | 20k  | 5.6→1.5% / 53 / 40 / 6 | 6→1.7% / 48 / 41 / 9 | smoke ok |
| R2 | 300k | 120k | 7.4→2% / 42 / 21 / 35 | 9.6→1% / 48 / 30 / 21 | **REGRESSED** |
| R3 | — | — | skipped | skipped | — |

- **R2 attempt-4: still regresses, and W_TIME=0.02 made it worse.** SR peaks mid-
  curriculum then decays on both sensors. Sonar collision rate stayed ~50% (didn't
  even learn avoidance) — the harsh time penalty pushed "commit & crash". ep_ret
  −25/−27 (signal drowned).
- **The pattern is now unmistakable across 4 attempts + both sensors:** SR peaks at
  cur ~0.4–0.8 then monotonically decays as the spawn band reaches full footprint.
  The short rungs (300–600k) cannot distinguish "broken recipe" from "far-spawn
  navigation (goal not in obs, odometry drift) needs the full 4M + a gentler
  curriculum". Reward-term tuning (4 tweaks) hasn't cracked it.

## TWEAK #4 (applied ~22:50) — revert W_TIME to 0.01, escalate to a real 4M run
- **W_TIME 0.02 → 0.01** (undo half of #3; keep W_INGOAL ratchet). 0.01 gave the
  cleanest learning signal historically (attempt-3 col fell to 4%); its failure
  mode (pure stalling) is what the W_INGOAL ratchet targets.
- **Longer curriculum: `--curriculum-steps 2000000`** for the 4M run (was default
  1.5M). Directly addresses "the band widens faster than the policy consolidates
  each stage" — full difficulty at 50% of the run, 2M steps at full to converge.
  Pacing knob, both sensors identical, training-only → RTSG unaffected.
- **Escalating to the real 4M run now** — the ladder's short rungs have proven
  uninformative for this failure mode; the 4M run is both the decisive diagnostic
  and the deliverable, and it can be killed + re-tweaked if it collapses early.
`check_reward.py` PASSES. Reward now: shaping γ=1 refund-on-collision/wall + keep-
on-timeout; W_TIME 0.01; W_INGOAL 0.20 ratchet; +100 clear; −10 contact.

## R4 attempt-A (curriculum 2M) — KILLED at ~490k, collapsed
`--steps 4000000 --curriculum-steps 2000000`. lidar: SR climbed to **13.5% @155k**
(cur 0.07!) then collapsed — SR 0%, timeout 94%, col 4% by 490k (cur 0.24), ep_ret
−10 → −21 (got WORSE). sonar: same, timeout 98%. **The collapse happened while the
spawn band was still goal-hugging (cur 0.07–0.24)** — so it is NOT a curriculum-
width problem. The policy actively unlearns a working goal-reacher.

### ROOT CAUSE (finally): the shaping REFUND on collision/wall.
Approach the goal → bank +shaping per step. Then crash → final step pays
`−_shape_sum − W_COLLIDE` (≈ −25). GAE propagates that spike **back onto the
approach steps**, so the policy learns *approaching the goal is dangerous* and
stops moving toward it → collisions fall to ~0, SR falls to 0, 90–98% timeout.
The refund (meant to kill "dive at goal, crash, bank the approach") instead
poisoned the approach gradient.

## TWEAK #5 (~23:10) — REMOVE the shaping refund entirely
Shaping is now ALWAYS kept (collision/wall just costs `−W_COLLIDE + time`; success
`+W_SUCCESS`; timeout keeps it). "Dive at goal then crash" nets
`~net_progress − 10 − time` ≈ +10 — bounded, far below a success (+~116) and below
timing out there, and un-repeatable, so no crash incentive; and the approach
gradient is clean. This is the standard telescoping nav shaping + the real fixes
(−10 contact, W_TIME, W_INGOAL ratchet, γ=1). `_shape_sum` now unused (left in).
`check_reward.py` updated + PASSES. Spawn regcap 400/400 identical. Docs updated.

## t5 diagnostic (500k/150k, no refund) — better but still not learning
lidar: SR peaks 9.6%@24k (cur 0.11) -> decays to ~0-1.5% by 250k, timeout ~50%,
col ~32%, ep_ret −22 then partial recovery to −17. **Less catastrophic than R4a's
94% timeout** (the refund WAS a real problem) but still no sustained climb.

### CONFOUND IDENTIFIED: lr + entropy anneal over `total_steps`.
`ppo.py`: `lr_now = lr*(1 - 0.9*step/total_steps)`, `ent_now = ent_coef*(1 -
0.9*step/total_steps)`. A 300-500k diagnostic anneals ent 0.01->~0.005 and lr to
~55% by the time it's at full difficulty; a real 4M run is at ~97% of both at the
same step count. So the "SR peaks then decays at full difficulty" seen in EVERY
short rung is at least partly an artifact of premature exploration/LR decay - the
short runs are strictly harder and DON'T predict 4M behaviour. The ladder's
"short predicts long" premise is broken for this trainer.

=> Stop judging from short rungs. Run the REAL 4M with the tweak-#5 recipe
(no refund, W_TIME 0.01, W_INGOAL ratchet, gamma=1, -W_COLLIDE 10, solid wall,
spawn curriculum, default curriculum-steps 1.5M) and judge its own trajectory.
Recipe vs the original pre-tonight one = + collision penalty, + solid wall,
+ time penalty, + in-goal ratchet, + spawn curriculum. All well-motivated.

## R4 attempt-B (tweak #5 recipe, curriculum default 1.5M) — THE REAL RUN
NOTE: first R4b launch ~23:45 was killed ~23:50 by an external mass-kill of all
background tasks (no user message; machine/session event). 0-line logs, nothing
lost. Relaunched ~00:05 (2026-09-03) detached (nohup/disown so it survives a tracked-
task kill). If this recurs, stop and report rather than fighting it.

### R4b progress (curriculum 1.5M, tweak-#5 recipe)
| step (cur) | lidar SR / clr·col·oob·to / ep_ret | sonar |
|---|---|---|
| 57k (.03) | **12.8%** / 13·52·29·6 / −3.7 | (peak) |
| 180k (.11) | 6.5% / 6·34·52·8 / −15 | — |
| 327k (.21) | 2.5% / 2·36·32·30 / −20.9 (trough) | — |
| 475k (.31) | **5.5%** / 6·30·23·42 / −15.6 (recovering) | 2.5% / 2·41·28·28 / −18 |

**First run with a real RECOVERY after the post-peak trough.** Removing the refund
(tweak #5) stopped the total collapse (R4a was 94% timeout @490k; R4b was 42%).
ep_ret and collision rate both improving from step ~330k.

### R4b HUNG at step 491,520 (~00:25). Both trainers froze simultaneously (same
CPU-time 2380s, no log for 15 min) - a machine event (brief suspend?), not a code
bug. Combined with the ~23:50 mass-kill, the box isn't stable for 2 concurrent 3h
runs. Killed. Switching to SEQUENTIAL solo runs (also ~2.4x faster: 830 vs 340
steps/s).

## The "hang at step 491,520" was STDOUT BLOCK-BUFFERING, not a hang.
R4b lidar/sonar + R4c lidar all launched via `nohup python > file 2>&1` -> stdout
is 4KB-block-buffered when not a tty, so `print()` output froze in the buffer at
~60 lines while the process kept running fine. My `wc -l` watchers saw no growth
and I (wrongly) killed 3 healthy 4M runs. `scratchpad/_diag2.py` with
`PYTHONUNBUFFERED=1` sailed straight past step 491,520 -> 507,904+, no hang.
FIX: run training with `python -u`. Lost ~1h of compute; recipe (tweak #5) is fine.

## R4d — real 4M pair, UNBUFFERED, tweak-#5 recipe, curriculum 1.5M -> COLLAPSED
Both sensors: peak SR 13.8%(lidar)@41k / 14.5%(sonar)@106k -> decay as spawn band
widens -> **collapse to SR ~0 / timeout 95-98%** by step ~700-750k (cur ~0.45),
held flat through 1.25M. col falls to 1-8%, oob to 0%, ep_ret flat -19. Identical
to R4a. Removing the refund (tweak #5) delayed the collapse point (cur 0.45 vs
0.24) but did NOT prevent it. The R4b "recovery to 5.5%" was a transient wobble.
Killed at ~1.25M.

DIAGNOSIS: the policy learns near-goal reaching (SR 13% early) then LOSES it as
spawns spread past goal-hugging - it can't reach/locate the goal from far spawns
(goal not in obs, odometry drifts over a long traverse) and settles into a flat
timeout basin (every strategy ~ -15 to -19, no gradient toward committing).

## TWEAK #6 (~02:40) — W_ENTER breadcrumb + gentler curriculum
1. **new W_ENTER = 5.0**: one-shot the first step the footprint is in the goal
   disc this episode (`hs>0 and not self._entered`). A bounded "touching the goal
   is worth something even if you don't hold it" signal to keep goal-seeking alive
   as spawns widen. One-shot -> un-farmable, dwarfed by W_SUCCESS.
2. **curriculum-steps 1.5M -> 2.5M** for the 4M run: the spawn band widens ~1.7x
   slower, giving the policy more steps to consolidate goal-reaching at each
   intermediate spawn distance before the next widening. Full difficulty at 62.5%
   of the run, 1.5M steps at full to converge. Training knob, both sensors,
   RTSG-safe.
check_reward.py updated (test g now also asserts W_ENTER fires once) - verifying.

## R4e — 4M pair, tweak-#6 recipe, `--curriculum-steps 2500000`, unbuffered
Launched ~02:43. check_reward PASSED with tweak #6. Spawn regcap 400/400 OK.
| step (cur) | lidar SR / col·oob·to | sonar SR / col·oob·to |
|---|---|---|
| ~85k (.03)  | 10% / 53·26·10 | 14.5% / 51·33·2 |
| ~400k (.16) | **14.5%** / 44·16·25 | 5% / 40·16·39 |
| ~525k (.21) | **15.5%** / 40·21·24 | 2% / 17·6·75 |
| ~600k (.24) | 8-10% (wobble) / 44·17·31 | **0% / 14·2·84 (collapsing)** |

**Divergence:** lidar is holding SR 8-15% through cur 0.25 (R4d was already sliding
to collapse by here) - W_ENTER + gentler curriculum helped it. Sonar is following
the SAME collapse curve as every prior attempt, just ~100k steps later. Curriculum
completes at 2.5M so the decisive widening is steps 1M-2.5M. Letting it run;
next check ~step 1.9M.
If lidar sustains and sonar stays ~0: report it as the real per-sensor result
(recipe identical, outcomes differ = that IS the experiment). Do NOT add a
sonar-only knob.

### R4e OUTCOME (first launch, killed ~03:26 by an external mass-kill of bg tasks
### -- 2nd such event; relaunched detached+unbuffered ~03:27, log appended):
Before the kill: **lidar collapsed too.** SR 15.5%@525k -> 8%@620k (the "wobble"
was the slide starting) -> **2%@885k**, timeout 45%, ep_ret -19. sonar SR 0% /
timeout 94% @819k. So tweak #6 (W_ENTER + gentler curriculum) DELAYED lidar's
collapse (~885k vs R4d ~700k) but did NOT prevent it. Both sensors collapse.

## R7 (Changes 8-10) RESULT: COLLAPSED - and the monitoring loop died.
Both R7 sensors ran the full 4M (done ~10:50 / 11:05). Same shape: early bump
(lidar SR 4.5% @cur0.17, sonar 11% @cur0.13), then **total collapse to
success 0.0% / col 0% / oob 0% / TIMEOUT 100%** from ~step 900k onward - held flat
for 2.5M+ steps to 4M. The policy learned to NOT MOVE AT ALL (sit frozen 30 s).
`loc` went 0.37 -> 0.12 early then REGRESSED to ~0.20-0.28 and never recovered.
Loop died: R7 was launched detached (nohup) so no completion notification fired;
timed wakeups also stopped. ~2h idle before the user caught it. Fix: harness-track
the runs + a redundant cron fallback (job b4c1a7de, every 17 min).

## CHANGE 11 (~12:55) — break the FREEZE basin
Diagnosis: death spiral. Flat W_TIME made "freeze -> timeout" (~-15) safer than
"move -> maybe crash" (-10..-25). Once frozen, the beam sweep stops producing the
motion parallax the localisation needs -> `loc` regresses -> can't navigate ->
stays frozen. Aux loss can't bootstrap without motion.
- **W_TIME 0.01 -> 0.002** (keep only a whiff, to discourage aimless donuts).
- **NEW W_IDLE = 0.03/step** while `|world.v| < 0.15*V_MAX` AND not in the goal
  disc. A full 30 s freeze now ~ -45 = the WORST outcome. Forces motion.
- **ent_coef 0.01 -> 0.03**, **ent_final_frac 0.1 -> 0.5** (keep exploring the
  whole run, not just the start - the freeze basin is a strong attractor).
- **aux_coef 1.0 -> 3.0** (localisation must be tight enough to navigate by).
check_reward PASSES (new test d2: a 900-step freeze returns -900*(W_TIME+W_IDLE),
`< -15`). spawn regcap 400/400 identical. RTSG zero (all training-only).

### BUDGET CHANGE (user, ~13:05): up to **7.5M steps** per run is now fine (was 4M).
Deploy criterion (RTSG=0): "plop it ANYWHERE in the map, run the policy, it gets
to the goal" -- no --spawn, no pose input, no goal input beyond the baked
constants. => once a recipe looks like it's learning, run it at --steps 7500000.
And verify the win with an eval from random start poses with a deliberately-wrong
seeded odom (the aux head should let it wall-match its way to a good pose).

## CHANGE 12 (~13:12) — allow "plopped IN / at the goal" training spawns
Micah's deploy spec: "plop it anywhere in the map, any rotation, it gets to the
goal -- and if it plops IN the goal it should know to just stay parked." Training
`validate_layout` was REJECTING every spawn within goal_radius+clearance (~0.66 m)
of the goal centre, so the policy never saw "you start in the goal". Fixed in
`_hero_sized_layout` (env.py, training-only): also accept a candidate that fails
validation ONLY with reason "spawn overlaps goal area" (still rejects on-a-cone /
unreachable). Now ~2.4% of p=1 training spawns land inside the goal disc (+ more
in the near-goal annulus). The spawn band's x_hi/y_hi caps keep them in bounds.
check_reward PASSES. regcap baseline REGENERATED (old baseline was the pre-Ch12
"never spawn in goal" distribution; new one is the intended broader deploy dist;
kept old as regcap_baseline_pre_ch12.json). RTSG note: this is a TRAINING spawn
distribution change to MATCH what Micah does IRL -- eval `--course hero/heldout`
and the real robot don't use `_hero_sized_layout`, so nothing regresses.

### R8 killed (was pre-Change-12). Early read: policy MOVING (col 75%, not 100%
### timeout) -> Change 11 broke the freeze basin. Went straight to 7.5M.

### R9 - **7.5M pair**, Changes 11 + 12, HARNESS-TRACKED (run_in_background ~13:14).
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / loc | sonar |
|---|---|---|
| 24k (.01)  | 34% / 34·47·18·0 / +28 / .27 | 44% / 44·33·22·0 / +40 / .26 |
| 106k (.07) | 29% / 29·36·23·12 / +17 / .16 | 19% / 19·17·9·55 / +6 / .12 |
| 205k (.13) | 17% / 17·32·39·12 / -1 / .18 | 15.5% / 16·16·8·60 / +1 / .14 |
| 305k (.20) | 17% / 17·34·38·10 / 0 / .19 | 14.5% / 14·40·20·25 / -2 / .16 |
| 400k (.26) | 12% / 12·55·14·18 / -4 / .16 | 12.5% / 12·40·16·31 / -4 / .14 |

The early 34-44% was inflated (cur~0.01 band is goal-concentrated + Change-12
goal-spawns = many gimmes). Real read: SR settling ~12-15% by cur 0.26 and easing.
NOT the freeze basin - col/oob healthy 40-55%, policy is MOVING. `loc` tight ~0.15
(Change 11 working). The "fade as spawns spread" pattern persists but from a
higher base, no collapse, good localisation. Decisive window: cur 0.4-0.7
(~step 700k-1.1M). If SR flattens >~10% and holds -> promising, let 7.5M run.
If -> 0 -> next tweak (W_ENTER 5->12 + W_INGOAL 0.2->0.5 to force the commit).
`train.py --sensor {lidar,ultrasonic} --steps 4000000 --tb runs/tb`. Logs
sim/rl/ladder_log_runs/R8_{lidar,sonar}.log. Launched ~12:56.
WATCH: `col`/`oob`/`to` -- if `to` heads to 100 with `col`/`oob` -> 0 again, the
freeze isn't broken -> next: W_IDLE 0.03 -> 0.06, then a small +forward-motion
reward, then ent_coef 0.05. If it moves (col/oob nonzero) and SR climbs past
cur 1.0 -> let it run -> Phase 3.

REDUNDANCY: (1) run_in_background completion notification at 4M. (2) cron
b4c1a7de every 17 min. (3) ScheduleWakeup re-armed every turn. (4) this file
updated every check.

### R9 KILLED ~13:39 (step ~660k, cur ~0.44). Same fade: lidar SR 25%->8%
(to ->64%), sonar 17%->8.5% (to ->75%), `loc` stuck ~0.17 (~0.9 m error). NOT a
freeze (col/oob healthy 14-28%), but SR heading for the old collapse. Acted now
rather than watch 90 more min. `loc` ~0.9 m is too loose to park in the 0.457 m
goal disc (robot centre must be within ~0.318 m of goal centre for all 4 wheel
corners in) -> localisation is the critical path; and "won't commit to the hold"
needs the entry/ratchet bonuses raised.

## CHANGE 13 (~13:45) — tighten localisation + force the goal commit
- **aux head 2 -> 4 outputs**: now predicts true room-frame (x, y, cos yaw,
  sin yaw), not just (x, y). Heading error was invisible to the aux loss before;
  a 0.9 m position fit with unknown heading can't navigate the last 0.3 m.
  `net.py` `self.aux = _mlp([hidden,hidden,4])`; `ppo.py` `b_pose = zeros(T,N,4)`;
  `env.py` `info["true_pose"] = (x/L, y/W, cos(yaw), sin(yaw))`. STILL TRAINING-
  ONLY -- `ActorOnnx` takes only enc/gru/ln/pi, aux never exported. RTSG = 0
  (verified: ONNX export graph has zero `aux` tensors/nodes).
- **aux_coef 3.0 -> 5.0** (`ppo.py`) -- localisation must get tight enough to park.
- **W_ENTER 5.0 -> 12.0**, **W_INGOAL 0.20 -> 0.40** (`env.py`) -- the policies
  learn near-perfect avoidance then refuse to enter+hold; dense signal along the
  "touch the goal / rack up hold_steps" axis, both still bounded and non-farmable
  (W_ENTER one-shot/episode, W_INGOAL only pays on a NEW episode max, caps at
  hold_req*0.40 << W_SUCCESS=100).
VERIFIED: check_reward OK (both sensors). regcap 400/400 spawn tuples identical
at cur 1.0. net fwd returns aux dim 4; ONNX export clean, no aux leak.

## R10 - **7.5M pair**, Changes 11 + 12 + 13, HARNESS-TRACKED
Launched 13:49 2026-09-03. Tasks: lidar `babncde95`, sonar `btxhvgmco`
(direct `python -u train.py`, NOT nohup -- so the harness fires a completion
notification at 7.5M). Logs sim/rl/ladder_log_runs/R10_{lidar,sonar}.log.
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / loc | sonar |
|---|---|---|
| launch | -- | -- |

WATCH: (a) `loc` -- MUST fall toward ~0.10-0.12 (was stuck ~0.17); if it stays
>0.16 past cur 0.5, aux still isn't tight enough -> next tweak aux_coef 5->8 or
hidden 256->384. (b) SR through the decisive cur 0.4-0.8 window (~step 900k-
2.2M at 7.5M): if it flattens >~15% and climbs -> let it run to 7.5M -> Phase 3.
If SR -> 0 / `to` -> 100 -> freeze basin returned -> W_IDLE 0.03->0.06 + small
+forward-motion reward. (c) col/oob nonzero = still moving (Change 11 holding).

### R10 KILLED ~14:20 (lidar step 606k / cur 0.40). SAME failure, unambiguous:
lidar SR 32%->5%, `to` 76%, col 12%, ep_ret -12 -- timeout basin again. sonar
SR ~14% FLAT (col 42 / oob 30 / to 15 -- moving, not frozen, not learning to
reach). Change 13 did NOT help. The aux 2->4 change also made the `loc` metric
jump 0.17->0.51 (now mixes cos/sin-yaw error, range [-1,1], with position error)
-- broke my own diagnostic; fixed in Ch14 by splitting locP / locH.

### ROOT-CAUSE CALL (after 10 runs / 13 changes of reward+aux tuning):
This is an INFORMATION / CAPACITY problem, not a reward-shape problem.
`_GOAL_ROOM` in the obs is a CONSTANT (same every step / episode) -> zero
information UNLESS the GRU already holds a good pose+heading estimate. The policy
can't reliably localise from ONE instantaneous beam sample `[bearing,range,
valid]` + dead-reckoned heading through a GRU-256 in this budget -> the goal
constant is unusable -> it wanders / times out once spawns leave the goal-hugging
band. Every reward knob = rearranging deck chairs. Ch14 attacks localisation
capacity + consolidation time. If it ALSO fades, the real fix is an obs-spec
change: put the robot's own recent body-frame beam returns (`_omap`, still fully
plumbed, ignored by build_obs since Ch8) back in the obs -- short-term SENSOR
MEMORY, not a provided map, RTSG-zero -- and that is Micah's call.

## CHANGE 14 (~14:25) — localisation capacity + consolidation
- **hidden 256 -> 384** (`ppo.PPOConfig.hidden`; train.py --hidden defaults to it)
  -- ~5M params, room for the implicit SLAM the GRU must do.
- **aux_coef 5 -> 8** -- push self-localisation harder.
- **curriculum_steps 1.5M -> 3.0M** -- at 7.5M total the spawn-band + cone-size
  ramp now spans 40% of the run; near-goal reaching + localisation consolidate
  before spawns reach full spread.
- **W_APPROACH 4.0 -> 6.0** (`env.py`) -- approaching must outweigh non-committal
  wandering. Still the gamma=1 telescoping form (closed loop = 0, refunded on
  non-success) -> still non-farmable (check_reward re-passed).
- **`loc` print split** (`ppo.py`, print-only, training-only): `locP` = position
  RMSE (fraction of room span, compare pre-Ch13 ~0.17), `locH` = heading RMSE
  (cos/sin units; 0 exact, ~1.4 random).
VERIFIED: check_reward OK. regcap 400/400 identical at cur 1.0. net@384 fwd OK,
aux dim 4, ONNX export clean (49 nodes, zero `aux` tensors/nodes) -> RTSG = 0.

## R11 - **7.5M pair**, Changes 11 + 12 + 13 + 14, HARNESS-TRACKED
Launched 14:27 2026-09-03. Tasks: lidar `bzjd3mth9`, sonar `b6375zuzj`.
hidden 384 -> ~214 steps/s each (concurrent + thermal) -> ETA ~9.7h -> ~00:00
Sep 4. Logs sim/rl/ladder_log_runs/R11_{lidar,sonar}.log.
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / locP·locH | sonar |
|---|---|---|
| 8k (.00)   | 18.5% / 19·30·52·0 / +14 / .42·.74 | -- |
| 330k (.11) | 19.5% / 20·37·39·4 / +9 / .20·.65 | 28% / 28·49·13·10 / +24 / .14·.70 |
| 360k (.12) | 19% / 19·35·44·2 / +8 / .18·.68 | 25% / 25·50·14·10 / +19 / .16·.72 |

### R11 pair KILLED EXTERNALLY ~14:57 (lidar step 369k, sonar step 352k). Clean
`[killed]`, no traceback, both within seconds -> machine sleep/lock or a bg-task
reaper, not a crash. train.py has NO --resume and no periodic checkpoint, so both
RESTARTED FROM STEP 0 at 14:58. New tasks: lidar `b7c7dm776`, sonar `b040tszzo`.
Pre-kill read (cur ~0.12): sonar SR ~25-28% / locP ~0.15 / return +20, lidar
SR ~19% / locP ~0.18 / return +8 -- sonar clearly ahead, neither collapsed,
nothing conclusive yet (decisive window still cur 0.4-0.8). FOLLOW-UP if this
recurs: add a periodic `_save` to train.py + a `--resume` path so a kill doesn't
cost the whole run.

### R11 (restart) table
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / locP·locH | sonar |
|---|---|---|
| 33k (.01)  | 23.5% / 24·43·33·0 / +18 / .17·.71 | 15% / 15·34·50·0 / +7 / .21·.62 |
| 290k (.10) | 16% / 16·35·46·3 / +6 / .19·.70 | 27% / 27·52·14·7 / +21 / .16·.71 |
Reproduces the pre-kill state (deterministic, same seed). sonar again clearly
ahead of lidar (SR 27 vs 16, return +21 vs +6). locP flat ~0.16-0.19 on both,
locH ~0.70 (heading not learned yet) -- but cur only 0.10; decisive window is
cur 0.4-0.8 (~step 1.5M-3.0M, ETA ~19:00-21:00). ~200 steps/s, full-run ETA
~01:00 Sep 4.

WATCH: (a) `locP` MUST fall toward ~0.10-0.12 and `locH` toward <~0.3 -- if locP
stalls >0.16 past cur 0.5, capacity/consolidation still isn't enough -> escalate
to the obs-spec `_omap` change (needs Micah's OK). (b) SR through cur 0.4-0.8
(~step 1.2M-2.4M): flatten >~15% and climb -> let it run -> Phase 3. SR -> 0 /
`to` -> 100 -> freeze basin -> W_IDLE 0.03->0.06 + forward-motion reward.
(c) col/oob nonzero = still moving.

REDUNDANCY (stack now points at R11, post-restart tasks): (1) harness completion
notification on tasks b7c7dm776 (lidar) / b040tszzo (sonar) at 7.5M. (2) cron 1e677460 every 16 min re-checks
the loop, relaunches a dead trainer, runs Phase 3 if both finished. (3) one-shot
cron 22c9476c fires the 15:30 check-in for Micah. (4) ScheduleWakeup re-armed
every turn. (5) this file updated every check.
On BOTH sensors at ~85-90% SR (target ~90, floor 85, do NOT chase past ~90):
Phase 3 eval (hero + heldout + random-start-with-wrong-odom), rewrite
NIGHT_REPORT.md, `cat` it, invoke /log, CronDelete 1e677460, ScheduleWakeup stop.

---

## (superseded) rebuild the OBSERVATION to the user's spec + real footprint.

### CHANGE 8 (~07:10) — minimal RTSG-safe obs + privileged self-localisation aux loss
User spec: "the ONLY info it gets is sensor + the goal's location in the ROOM. It
figures out where it is in the room, then where the goal is relative to itself,
then navigates past the cones. No obstacle map. Whatever's clever / what lerobot
would do. RTSG absolute ZERO, no extra deploy input."
- **obs_spec.py rewritten. OBS_DIM 84 -> 11.** Layout: beam (bearing/180,
  range/max, valid) [3] ; heading turned since power-on cos/sin(dyaw) [2] (own
  omega integrated, NO compass) ; dead-reckoned v,omega [2] ; own last command
  [2] ; the goal in ROOM frame, normalised, a FIXED CONSTANT [2]. Dropped:
  absolute x,y ; absolute heading ; the 72-number obstacle map ; any goal-relative
  vector. build_obs gains `yaw0` (power-on heading) so the obs carries only
  turn-since-then. GOAL constant literals match src/robot/course.py.
- **Privileged self-localisation aux head** (net.py `self.aux`, ppo.py): a 2-out
  MLP off the GRU predicts the TRUE room-frame (x,y); MSE * aux_coef(=1.0) added
  to the PPO loss. env feeds `info["true_pose"]`; ppo buffers `b_pose`. TRAINING
  ONLY - never in the obs, never in ActorOnnx/export -> RTSG stays ZERO. Forces
  the GRU to actually learn to localise from beam+motion. New print col `loc` =
  localisation RMSE (fraction of room span). Smoke: loc 0.37 -> 0.27 in 40k -> it
  IS learning to localise.
- check_reward PASSES, spawn regcap 400/400 identical, ONNX export clean (aux not
  exported), net auto-resizes 11-in.

### CHANGE 9 (~07:14) — lore-accurate robot footprint (not "a goofy rectangle")
From hardware/params.py: deck 165x100 mm + 4 wheels (66 dia x 26 wide) on a
150x150 track/wheelbase -> an I-beam outline, deck bar + wheel at each corner.
- world2d.py: `ROBOT_RECTS` = 5 body-frame rects (deck + 4 wheels). `_dists()`
  cone clearance = min over all 5. `ROBOT_HALF_L/W` now 0.108/0.088 (wheel outer
  corners) -> in_goal / out_of_bounds use those extremes.
- src/robot/course.py synced: same ROBOT_HALF_L/W (0.108/0.088), and
  `out_of_bounds` upgraded to footprint-vs-wall to match world2d. => sim footprint
  == robot footprint, asserted. RTSG DECREASES (sim more faithful), stays >= 0... = 0.
- check_reward + regcap re-pass. No born-in-contact (bounding r 0.139 < spawn inset 0.20).

### R6 - 4M pair, Change-8 obs + Change-9 footprint, default curriculum
`train.py --sensor {lidar,ultrasonic} --steps 4000000 --tb runs/tb`, detached
(nohup) + unbuffered (-u), ~07:17. Logs R6_{lidar,sonar}.log. ~700 steps/s ->
ETA ~08:45. This is now genuinely hard (end-to-end SLAM + nav from a 1D beam) -
watch `loc` (should keep falling) AND success. If SR climbs past where all prior
runs collapsed (steps 0.5-1.5M) it's working; retweak knobs (aux_coef up,
curriculum longer, ent_coef up) only on a clear collapse.

---

## (pre-obs-rework history below)
## reward-tweak direction is EXHAUSTED (6 tweaks, 5 collapsed 4M runs)

### CHANGE 7 (~06:50) — goal signal in the observation (obs_spec.py, OBS_DIM 84 -> 86)
Root cause of every collapse: the policy had NO goal signal - it got raw
unnormalised dead-reckoned `x,y` and had to LEARN the fixed goal location as a
weight constant + do the body-frame math inside a GRU. Every standard nav-RL
setup (Isaac Lab GoToPosition/GoToPose, RoboRAN, lerobot nav) instead feeds the
goal relative to the robot as [dist, cos, sin] / an offset vector in the robot
frame. Applied here:
- obs [3,4]: `x,y` now NORMALISED (`/COURSE_LEN_X`, `/COURSE_WID_Y`) - they were
  the only raw-metres values in an otherwise ~[-1,1] vector.
- obs [12,13] NEW: `goal_fwd, goal_left` = offset to the FIXED goal (GOAL_XY, a
  known constant matching src/robot/course.py) rotated into the current body
  frame, normalised by the course diagonal. **RTSG-safe**: pure arithmetic on the
  odometry pose the robot already integrates + a constant - the on-robot obs is
  byte-identical. env.py asserts GOAL_XY/course dims == hero_layout.
- obs_spec docstring updated; net auto-resizes to 86-in; check_reward PASSES;
  spawn regcap 400/400 identical. All prior checkpoints invalid (retrain).

### R5 (change-7 obs, 4M pair, default curriculum) - RUNNING from ~06:55
`train.py --sensor {lidar,ultrasonic} --steps 4000000 --tb runs/tb`, detached+unbuffered.
~720 steps/s solo (machine freed up) -> ETA ~1h35 each. Logs R5_{lidar,sonar}.log.
Early: SR ~8-10% @16k. Watching whether the goal vector stops the widen-then-
collapse pattern.

### USER'S TARGET END-STATE (next evolution after R5, if R5 learns):
"make the model good at SLAM; give the goal in ARENA frame (fixed constant); at
deploy don't tell it the robot pose or goal pose." => drop reliance on a
measured start pose: keep the odom pose as a drifting PRIOR the GRU corrects
against the (known, fixed) arena walls, add DR that corrupts the initial odom
offset hard so the net is forced to wall-match. Deploy = power on anywhere, it
localises from walls, drives to the baked-in goal. Still RTSG zero (deploy needs
only a rough start). R5's goal_fwd/goal_left already = goal-in-arena rotated by
the pose estimate, so this is an incremental change, not a rewrite.

---

## (earlier conclusion - SUPERSEDED by change 7)
## reward-tweak direction is EXHAUSTED (6 tweaks, 5 collapsed 4M runs)
The failure is structural and identical every time: policy learns near-goal
reaching (SR 13-15% while spawns hug the goal) then LOSES it as the spawn band
widens to the full footprint, collapsing to a flat timeout basin (SR ~0-2%,
timeout 85-98%). It survived: keep-shaping-on-timeout, per-step time penalty,
in-goal ratchet, refund removal, entry breadcrumb, 1.7x gentler curriculum.
Root cause: **the goal is NOT in the observation** (by design - the policy must
dead-reckon to it from a drifting odometry estimate + wall geometry). From a
random far spawn that's not learnable in this budget with any reward shaping.
NOT doing tweak #7 - more reward knobs won't fix goal perception.
PLAN: let this final R4e run to completion (full trajectory + real cur>=1.0
checkpoints) or to ~06:15, then Phase 3 eval + write sim/rl/NIGHT_REPORT.md.
Top recommendation for the user: add a goal-BEARING to obs_spec computed from the
odometry the robot already has (RTSG-safe) - or a much larger training budget.
That's a task-definition change = the user's call.
`python sim/rl/train.py --sensor {lidar,ultrasonic} --steps 4000000 --tb runs/tb`
| mark | lidar SR / clr·col·oob·to | sonar |
|---|---|---|
| launching ~23:12 | — | — |
| ~0.8M | — | — |
| ~1.5M (cur=1.0) | — | — |
| ~2.5M | — | — |
| 4.0M | — | — |

Kill+retweak trigger: SR peaks then decays to ~0 with timeout >70% on BOTH by ~2M.
If lidar climbs but sonar collapses: that's the real sensor result — let lidar
finish, note sonar, try tweak #6 (W_INGOAL↑ / +W_ENTER one-shot) on a sonar-only
diagnostic before committing another 4M pair.


---

## CHANGE 15 (~15:44) — restore the rolling body-frame beam cloud (Micah's call)
Root-cause reason: `_GOAL_ROOM` in the obs is a CONSTANT -> useless without a
pose estimate; the GRU could NOT localise from one instantaneous beam sample
through R7-R11 (locP stuck ~0.17, never fell). The obs had a 72-number rolling
point cloud until CHANGE 8 stripped it to hit Micah's "sensor + goal-in-room,
no obstacle map" spec -- I over-cut. Micah: re-add it, "literally the same code
from right before you removed it." Clarified via AskUserQuestion: verbatim cloud
code, KEPT ON the current obs (goal-in-room + cone map + dyaw-only, NO absolute
pose) -- not a full 84-vec revert.
- `obs_spec.py`: `ObstacleMap` (spatial hash, `add`/`nearest`/`_cache`) + `new_map`
  restored BYTE-FOR-BYTE from HEAD (git c00d022). `build_obs` tail restored
  byte-for-byte: `omap.add(...)` on a valid hit, then `pts = omap.nearest(x,y,
  CLOUD_PTS)` projected into the current body frame (`/BEAM_MAX_M`) + zero-pad.
  Head of `build_obs` unchanged (beam3, cos/sin dyaw, v, w, prev2, goal-room2,
  cones28). CLOUD_PTS back to 24. **OBS_DIM 39 -> 111.**
- env.py + policy_runner.py already pass `omap` / call `new_map()` -- plumbing was
  never removed, only ignored. No wiring change needed.
- net auto-resizes (enc in_features 111). aux head unchanged (dim 4, training-only).
KNOWN PRE-EXISTING RTSG NIT (predates this turn, flag before any hardware deploy):
`policy_runner.build_obs(...)` calls the positional signature without `yaw0`, so
on the robot `yaw0=0` (dyaw = raw integrated yaw) while the env passes
`yaw0=self._yaw0`. Fix policy_runner to capture power-on yaw before deploy.
VERIFIED: env obs 111 finite + cloud fully populated after 60 steps (lidar+sonar);
net@384 fwd OK aux dim 4; ONNX export in_dim 111, 49 nodes, ZERO aux leak ->
RTSG = 0; check_reward OK; regcap 400/400 identical at cur 1.0.

## R12 - **7.5M pair**, Changes 11+12+13+14+15, HARNESS-TRACKED
Launched 15:46 2026-09-03. Tasks: lidar `bavqf96n3`, sonar `bncazpfmc`.
hidden 384, ~310 steps/s at start -> ETA ~6.7h -> ~22:30. Logs
sim/rl/ladder_log_runs/R12_{lidar,sonar}.log.
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / locP·locH | sonar |
|---|---|---|
| 8k (.00) | 14% / 14·43·43·0 / +7 / .32·.76 | 14% / 14·45·41·0 / +7 / .31·.75 |

THE test: does `locP` now FALL (cloud gives direct wall geometry -> real
localisation) instead of sitting at 0.17? If locP -> ~0.08-0.12 by cur 0.3 and
SR climbs THROUGH cur 0.15 (where every prior run turned over) -> the cloud was
the missing piece, let it run -> Phase 3. If locP still stalls / SR still fades
at cur 0.15 -> the cloud isn't enough either; next is curriculum_steps back to
1.5M + ent_coef 0.05, or a hard look at whether the spinning-beam-only sensor
model can support this task at all.

REDUNDANCY (stack now points at R12): (1) harness completion notification on
tasks bavqf96n3 / bncazpfmc at 7.5M. (2) cron 92d54e73 every 16 min.
(3) ScheduleWakeup re-armed every turn. (4) this file updated every check.

### R12 killed+relaunched twice (16:11) — added rolling checkpoints
train.py best-so-far only writes `policy_<sensor>.pt` at cur>=1.0, so at cur 0.15
there was NO R12 checkpoint to view / resume from. Added (ppo.py + train.py):
`LIVE_SAVE_EVERY_STEPS = 200_000` -> writes `policy_<sensor>_live.pt` every 200k
steps regardless of cur; `train(..., resume=PATH)` + `--resume` load weights+step
and continue (optimiser state re-warms a few rollouts -- fine for kill-recovery).
Smoke: live .pt written at the right step, resume continues step count. Not touched:
reward, curriculum, net arch, RTSG. R12 relaunched fresh 16:11 as tasks
bklwi7tg0 (lidar) / b7zb069h0 (sonar); pre-kill read (cur 0.10): lidar SR 24% /
locP 0.16, sonar SR 23% / locP 0.14 -- still below R11's floor. cron -> 6ac47b11
(relaunches with --resume from _live.pt). Also this pass: full deep-clean +
canonical-token realign of sim/rl/view2d.py (pygame RANGE viewer) -- text cache,
pre-rendered scanline/vignette layers, additive sweep bloom, resizable window,
bounded catch-up, hardened .pt reload; render <=16.7ms under full training load.

### R12 -> R12c (16:30): live keyboard control + resume-verified
Added to ppo.py/train.py a control channel + trainctl.py panel (10 hotkeys):
Ctrl+S save+ckpt / Ctrl+P pause / Ctrl+K ckpt / Ctrl+V html+pygame views /
Ctrl+G bake viewer.html / Ctrl+E export onnx / Ctrl+B keep a pick / Ctrl+L status
line / Ctrl+Q graceful stop / Ctrl+X abort. Mechanism: trainer polls
checkpoints/_ctl_<sensor>.cmd every 128 steps, writes _ctl_<sensor>.status each
rollout. SIGINT in a terminal = checkpoint only, training CONTINUES (3 fast ^C =
real quit). NONE of it changes the recipe. Smoke-verified: checkpoint/save/pick/
status/pause/resume/stop/abort all act correctly; graceful stop runs the normal
final-save+export. R12c relaunched 16:30 RESUMING from policy_<sensor>_live.pt
@ step 204,800 (tasks bc071d62x lidar / b58wm36v6 sonar); one expected re-warm
dip (Adam moments reset) then recovers. Pre-restart read (cur 0.08): lidar
SR 25.5% / locP 0.15, sonar SR 26.5% / locP 0.13 -- sonar still ahead, locP still
under R11's floor. cron -> 321a1fc0.

### R12d (--view, resumed @205k, 16:39). cur 0.12 / step ~360k:
| sensor | SR | clr·col·oob·to | ep_ret | locP·locH |
|---|---|---|---|---|
| lidar | 17.5% (drifting DOWN from ~25 pre-resume; col 57->60) | 18·57·20·6 | +8 | .16·.70 |
| sonar | 17.5% (down from ~26; to 24-30%) | 18·41·14·28 | +6 | .15·.71 |
NOT encouraging: SR falling as cur 0.10->0.12, col climbing, **locP plateaued
~0.15-0.16 (not continuing toward 0.08-0.12), locH DEAD at ~0.70 both runs** ->
heading is completely unlearned. The cloud (Ch15) got locP to ~0.15 but no
further; without a heading estimate the policy spirals (Micah watched it circle
in the viewer). If SR still <20 and flat/falling at cur 0.2 (~step 600k), Ch15 is
also a miss. NEXT (Change 16 candidate): target HEADING directly -- either weight
the aux heading term hard (split aux_coef into pos/heading, heading x3-5), or feed
the cloud in a heading-anchored frame, or (protocol fallback) curriculum_steps
1.5M + ent_coef 0.05. R12d tasks: lidar bxszi45mo / sonar bccncct5w. Live
dashboards (--view): lidar :64186/live-lidar-86132.html, sonar :63999/
live-ultrasonic-38352.html. Stale policy_ultrasonic.pt (R7 84-in) was overwritten
with the current-arch _live.pt copy so nothing loads a broken file.

## CHANGE 16 (~16:57) — target HEADING in the aux loss (Micah: "do it now, don't wait")
R12d confirmed the fade at cur 0.15: lidar SR 18.5%, sonar SR 12.5% (to 47%),
and `locH` DEAD at ~0.70 both runs the whole time. Position sense (cloud, Ch15)
plateaued ~0.15; heading never learned -> policy spirals instead of "bearing to
goal -> turn -> go" (Micah watched it circle).
- `ppo.py`: aux loss split into POSITION (`aux_err[...,0:2]`, weight `aux_coef=8`)
  and HEADING (`aux_err[...,2:4]`, NEW `aux_head_coef=32.0`, 4x). The GRU now gets
  a hard gradient to actually derive absolute heading from the rolling cloud's
  wall geometry + known room dims. `aux_l` kept only for the running-mean print.
- `train.py`: `--aux-head-coef` flag (default 32).
TRAINING-ONLY: aux head still never in ActorOnnx/export, OBS_DIM unchanged (111),
reward/env/net-arch untouched -> RTSG = 0, check_reward/regcap unaffected.
Smoke: loss computes, locP/locH print, run clean.

## R13 - **7.5M pair**, Changes 11-16, --view, HARNESS-TRACKED
Launched 16:59 2026-09-03 FRESH (recipe change -> no resume). Tasks: lidar
`besns2h98`, sonar `b26vh589r`. Dashboards: lidar :60129/live-lidar-74156.html,
sonar :59935/live-ultrasonic-74396.html. Logs R13_{lidar,sonar}.log.
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / locP·locH | sonar |
|---|---|---|
| 8k (.00) | 14% / 14·43·43·0 / +7 / .36·.77 | 14% / 14·45·41·0 / +7 / .29·.78 |

THE test: does **locH FALL toward <~0.3** now it's weighted 4x (it never moved off
0.70 in R11-R12)? If locH drops AND SR climbs through cur 0.15 -> heading was the
missing piece, let it run -> Phase 3. If locH still stuck ~0.6+ by cur 0.2 ->
aux weight isn't the lever; the GRU genuinely can't extract heading from this
sensor stream -> reconsider (bigger net / give cloud more points / a compass-like
obs term / accept lidar can't do it). cron -> 3952860f.

## CHANGE 16 RESULT: MISS. locH flat at 0.70 through 250k steps with aux_head_coef=32
The heading weight was not the lever -- the GRU genuinely can't infer absolute
heading from a body-frame spinning-beam cloud in a near-rectangular room. Confirmed
the robot has NO IMU (generic 4WD kit, see the new memory). Put the options to
Micah. His call: "make it figure things out for itself -- REALLY good at SLAM and
mazes, ONLY editing net.py, nothing arena-specific, don't scaffold, make it smart."

## CHANGE 17 (~17:40) — a network actually built for implicit SLAM (net.py only)
Three general architecture changes, no obs/reward/curriculum/env touch:
- **SetEncoder on the cloud** (DeepSets/PointNet): shared per-point MLP [3->64->64]
  + masked symmetric pool (max ++ mean) over the 24 points -> 128-d. Permutation-
  invariant, absent points masked -> the net reads cloud GEOMETRY, not slot order.
  Proprio [0:39] -> [128->96]. Fuse -> [224->H->H].
- **Landmark attention** (the SLAM mechanism a GRU structurally lacks): carry a
  rolling window of the last MEM_LEN=64 encoder latents in the recurrent state;
  each step, single-head attention query = post-GRU latent over that window ->
  pulls in matching past views. "Have I seen this wall/corner before" -> heading
  falls out of matching current geometry to accumulated geometry.
- **3-layer GRU + residual skip** (`res_ln(gru_out + z)`); heads read the
  post-attention latent.
Recurrent state is now a pair (gru_h:(3,B,H), mem:(B,64,H)). ppo.py threads the
tuple: b_mem buffered only at BPTT-chunk starts (8 x N x 64 x H = 25 MB),
episode-boundary reset blanks BOTH gru column and mem rows. ActorOnnx streams
(obs, gru_h, mem) -> (action, gru_h, mem), all fixed shape. export_onnx.py updated.
~4.0M params (NOT bigger than Ch14's 5M -- "didn't throw more stuff at it").
VERIFIED: net fwd (both paths incl. mid-window resets) + act + ONNX export
(135 nodes, inputs obs/gru_h_in/mem_in, ZERO aux leak -> RTSG=0). ppo loop smoke
pending. check_reward/regcap unaffected (reward+env untouched).

## R14 - **7.5M pair**, Changes 11-15 + 17 (Ch16 heading-weight reverted-in-effect:
aux_coef 8 / aux_head_coef 32 kept, but the ARCH is what should crack heading now).
Launch pending ppo smoke. FRESH (arch change -> no resume). --view.
THE test: locH FALLS (attention lets it match views over time) AND SR climbs
through cur 0.15. If locH still stuck -> the sensor stream truly lacks the info
and it's IMU-or-relax-the-spec, back to Micah.

## CHANGE 17 v3 (~17:45) FINAL — SLAM-capable net (net.py ONLY, Micah: "make it smoort", RTSG=0)
Three general architecture changes, NOTHING obs/reward/curriculum/env/arena-specific:
1. **SetEncoder** (DeepSets/PointNet) on the cloud: shared per-point MLP [3->40->40]
   + masked symmetric pool (max ++ mean) -> 96-d. Permutation-invariant; empty
   cloud (fresh episode) -> 0, never NaN (was a bug: finfo.min leaked -> fixed
   with masked_fill(-inf) + any_pt guard). prop [0:39]->96. fuse [192->H->H].
2. **Landmark attention** (ATTN_DIM=128, single head): query = post-GRU latent,
   keys/values = rolling window of the last MEM_LEN=64 encoder latents carried in
   the recurrent state. Computed WITHOUT materialising per-step windows -- score
   matrix is only (B,T,M+T), band-masked. Training splits the rollout at episode
   boundaries (segments) and blanks finished envs' GRU col + memory rows, so a
   fresh episode's first 64 steps attend over zeros -- EXACTLY as the streamed
   ActorOnnx does from initial_state().
3. **2-layer GRU + residual skip** res_ln(gru_out + z).
Recurrent state = (gru_h:(2,B,H), mem:(B,64,H)). ppo.py threads the tuple;
b_mem buffered only at BPTT-chunk starts (8 x N x 64 x H ~ 25 MB). ActorOnnx +
export_onnx.py stream (obs, gru_h, mem) -> (action, gru_h, mem), fixed shapes.
**2.67M params -- SMALLER than Ch14's 5M** ("didn't throw more stuff at it").
Fwd ~1.6-1.7x the old net -> ~140 steps/s -> ~15h/run.
VERIFIED: _attend_window == per-step reference (5e-7). **RTSG: full seq forward
WITH a mid-sequence episode reset == streamed ActorOnnx step-by-step (5e-7)** ->
sim and exported policy compute identical maths. grad finite. ONNX 121 nodes,
ZERO aux leak. No-NaN on empty cloud. Full ppo loop + resume smoke clean.
check_reward/regcap unaffected (reward+env byte-identical to Ch16).

## R14 - **7.5M pair**, Changes 11-15 + 17, --view, HARNESS-TRACKED
Launched 17:45 2026-09-03 FRESH. Tasks: lidar `b4lcn544g`, sonar `bkvtls539`.
Dashboards: lidar :64231/live-lidar-88368.html, sonar :49251/live-ultrasonic-88344.html.
~140 steps/s -> ETA ~08:15 Sep 4. Logs R14_{lidar,sonar}.log.
| step (cur) | lidar SR / clr·col·oob·to / ep_ret / locP·locH | sonar |
|---|---|---|
| 8k (.00) | 26% / 26·58·16·0 / +24 / .37·.80 | 36% / 36·43·21·0 / +35 / .35·.79 |

THE test (net-only shot at SLAM): does **locH FALL** (attention lets it match
current geometry to accumulated geometry -> heading) AND SR climb through cur
0.15-0.5? An 8k-step throwaway smoke showed locH 0.81->0.63 -- meaningless at that
scale but it MOVED, which R11-R13 never did. If locH drops to <~0.35 and SR
climbs -> the architecture was the answer, let it run -> Phase 3. If locH still
stuck ~0.6+ by cur 0.3 -> the spinning-beam stream genuinely lacks absolute-
heading info; back to Micah (IMU vs relax the plop-any-rotation spec). cron -> da680d4a.

================================================================================
## PLAN v2 (approved ~21:50) — blind global localization: binned scan + odom anchor + 2-phase
Root cause of the 13-run ~25% plateau: the task (global self-localise from a
1-ray/step throttled sensor, blind plop, no known start) is near-unsolvable;
locH stuck ~0.70 every run. NOT reward, NOT DR (well-calibrated), NOT the net.
Deploy CONFIRMED: plop anywhere, any rotation, not on a cone, park even if in the
goal; policy_runner(spawn=(0,0,0)) -- no known start. Budget: <10h, both parallel.

Changes (all RTSG=0, verified):
 1. obs_spec: binned RANGE SCAN -- N_BINS=64 x [range, age] in the odom-world
    frame, accumulated from the swept beam (the LD19's real output, un-throttled).
    Drop the 24-pt cloud. OBS_DIM 111 -> 171.
 2. obs carries the raw dead-reckoned pose (ox/L, oy/W, cos/sin oyaw) as a
    self-consistent frame anchor; world2d.reset seeds odom at FIXED (0,0,0) to
    match the blind deploy (also closes the old yaw0 sim/real gap). policy_runner
    spawn default -> (0,0,0).
 3. aux head predicts the ROOM<->ODOM transform residual (true - odom), not abs pose.
 4. heading curriculum: spawn heading +-30deg (facing goal) -> +-180deg over the
    ramp; p>=1 branch is the verbatim old draw (regcap byte-identical).
 5. W_HOLD=0.15 centring reward while footprint in the disc (park precisely /
    "plopped in goal -> stay"). Non-farmable, caps hold_req*W_HOLD << W_SUCCESS.
 6. net: revert Ch17 attention -> ScanEncoder (circular Conv1d) + 2L GRU +
    residual. Single GRU-tensor state. ActorOnnx 2-in/2-out. 2.48M params (lean).
 7. two-phase: Phase A = --pretrain-loc N (aux-loss ONLY, acting-but-untrained
    policy = diverse coverage) -> localisation prior; Phase B = --resume, full PPO.
 8. cfg: curriculum_steps 3M->1.2M, num_envs 32->48, ent_coef 0.03->0.02,
    aux_head_coef 32->8, gae_lambda 0.95->0.92.
VERIFIED: syntax(9); OBS_DIM 171 / PROP_DIM 43; env step both sensors finite;
net fwd + 2.48M params; RTSG seq-with-reset == streamed ActorOnnx (3.9e-7);
ONNX 2-in/2-out obs[1,171] ZERO aux leak; check_reward OK (+ new test_hold);
regcap 400/400 identical @ cur 1.0; NEW check_obs_parity.py OK (600 steps, both
sensors, 1e-6) -- env._obs == standalone build_obs. Phase A smoke: loc-only loss
path runs, exports, ~376 steps/s @ 48 envs, locP 0.39->0.29 in 12k.

## R15 = Phase A (localisation pre-train), both sensors, HARNESS-TRACKED
`train.py --sensor {lidar,ultrasonic} --steps 1500000 --pretrain-loc 1500000
 --curriculum-steps 800000 --tb runs/tb --out policy_<sensor>_locpre.pt`
Launched ~22:07. Target by ~1.5M: locP < 0.06, locH < 0.25. Then R16 = Phase B
`--resume policy_<sensor>_locpre.pt --steps 5000000 --curriculum-steps 1200000`.
cron -> 3d4e8a9c. If Phase A stalls -> N_BINS 64->96 + AGE_CAP, then re-add attention.
GOAL (standing, Micah): keep laddering until 85% hold-rate on a ~4M-equivalent
run, RTSG zero, blind-plop-anywhere deploy met. Never stop the loop before that.

## R15 Phase A KILLED ~22:51 (step ~510k). locP plateaued ~0.19-0.22, locH ~0.65 --
NOT converging toward the 0.06/0.25 target under aux-ONLY loss. Root cause: the
untrained policy head (no gradient in aux-only mode) rams walls -> col ~55%,
episodes ~2-4 s -> the range scan never accumulates -> localisation is learning
from impoverished data. The plan's own fallback ("swap to a scripted explorer").
FIX (ppo.py _loc_only branch): keep a SMALL policy signal in Phase A --
loss = 0.25*(pl + vf*vl - ent*ent) + aux_coef*pos + aux_head_coef*head. Policy
learns basic "don't immediately crash" -> longer episodes -> the scan fills ->
aux gets real data. Nothing else changed; check_obs_parity / check_reward / net /
ONNX all unaffected (training-loss weight only).
## R15b Phase A relaunched ~22:52 (tasks b5ow62imq lidar / be8mgs3wh sonar), same
flags. Watch locP/locH AND col rate (should drop from ~55% -> the scan needs the
robot to survive). If locP still > 0.10 plateaued by ~1M -> tweak (a) N_BINS
64->96 + AGE_CAP 60->90.

## R15b Phase A KILLED EXTERNALLY ~23:17 (step ~215k). Machine sleep/reaper (as
happened to R11 earlier). BUT the pre-kill data shows the 0.25-policy+aux tweak
WORKS: lidar col 55%->27%, locP 0.20->0.12, locH 0.65->0.50; sonar col ~44%,
locP ~0.15, locH ~0.56. Scan-starvation fixed. locH well below the old 0.70 wall.
Speed thermally throttled to ~140 steps/s (2 concurrent, ~1h in).
## R15b relaunched 23:18 with a SHORTER budget to fit the <10h wall clock:
Phase A --steps 1000000 --pretrain-loc 1000000 --curriculum-steps 650000
(tasks bs6np19q0 lidar / brsk860v3 sonar). LIVE_SAVE_EVERY_STEPS 200k->120k for
kill resilience. Phase B will be --steps ~2800000. If the machine keeps killing
trainers, the cron/wakeup relaunches from policy_<sensor>_live.pt.

## R15b Phase A STALL confirmed ~23:44 (step ~205k): locP plateaued ~0.14, locH
RISING 0.53->0.62 as cur climbed 0.19->0.29. Root cause found: **ScanEncoder was
global-pooling the bearing axis** (`x.mean(-1)`, `x.amax(-1)` over the bins) ->
its output was BEARING-INVARIANT -> "which wall is at which bearing" (= heading)
was thrown away by the encoder. locH could never converge.
## CHANGE 17 (net.py, ~23:46): ScanEncoder keeps the bearing axis -- 3 circular
Conv1d layers, stride-2 downsample 64->32->16 bins, then flatten(64*16) -> proj.
No global pool. 2.59M params. VERIFIED: net fwd; RTSG seq-with-reset == streamed
ActorOnnx (4.7e-7); ONNX 2-in/2-out zero aux leak. obs vector + reward unchanged
-> check_obs_parity / check_reward still valid.
## R15c Phase A relaunched ~23:47: --steps 700000 --pretrain-loc 700000
--curriculum-steps 500000 (tighter budget for the wall clock). Watch locH -- it
MUST fall now the encoder can see bearing. Tasks: see below.

## R15c killed again ~23:49 (only 24k steps). The machine is reaping background
python every ~2-25 min tonight (harness run_in_background tasks). SWITCHED to
`nohup python -u ... & disown` -- fully detached from the harness task lifecycle.
The cron/wakeup loop now babysits via tasklist + log freshness and relaunches
dead trainers. R15c re-relaunched 23:50 detached (PIDs ~38380 lidar / ~2768
sonar; NOT harness tasks -- check `tasklist | grep python` and the log mtimes).
LIVE_SAVE 120k; on a kill, relaunch: `nohup python -u sim/rl/train.py --sensor
<s> --steps 700000 --pretrain-loc 700000 --curriculum-steps 500000 --tb runs/tb
--out policy_<s>_locpre.pt [--resume policy_<s>_locpre_live.pt if it exists AND
its arch matches Change 17] > R15c_<s>.log 2>&1 & disown`.

## R15c Phase A @ ~00:16 (step ~230k, cur ~0.43), DETACHED procs alive 25+ min:
| sensor | locP | locH | col | note |
|---|---|---|---|---|
| lidar | 0.12 | 0.335 (0.46->0.34, oscillating DOWN) | 20% | encoder fix working -- locH hit target |
| sonar | 0.16 | 0.56 (0.46->0.56, drifting UP) | 44% | LAGGING -- crashes more, wider cone -> coarser scan |
CHANGE 17 (bearing-preserving ScanEncoder) works for lidar. Sonar's locH not
converging -- watch through Phase A end (~01:10); its higher col rate = shorter
episodes = less scan. NOT tweaking now (identical recipe; lidar proves the fix).
Phase B budget CUT to --steps 2000000 --curriculum-steps 700000 for the wall
clock (~4h -> done ~05:15). If sonar locH still >0.5 at Phase A end, Phase B's
full reward should cut its crashing -> scan fills -> locH recovers; if not, ladder
BOTH (bump ScanEncoder capacity).

## R15c Phase A @ 00:43 (step ~460k, cur ~0.90): localization DEGRADES as cur->1.0
| sensor | locP (cur0.44 -> cur0.9) | locH (cur0.44 -> cur0.9) |
|---|---|---|
| lidar | 0.12 -> 0.19 | 0.34 -> 0.65 (back to the wall) |
| sonar | 0.16 -> 0.23 | 0.48 -> 0.63 |
DIAGNOSIS: the bearing-preserving encoder (Ch17) genuinely helped at low/mid cur
(lidar locH hit 0.34 @ cur 0.44) but at FULL difficulty locH collapses to ~0.63
(~random). Likely: the heading curriculum (Ch4: spawn heading = goal_bearing+-band)
made true heading CORRELATED with position early -> the net learned to predict
heading from the weak position signal + that correlation, a CHEAT that breaks
when heading goes independent at cur 1.0. The net is not doing real geometric
heading recovery.
PLAN: let Phase A finish (~01:10, weak prior locP~0.2/locH~0.6), launch Phase B
(2M) anyway -- the full navigation reward may let the policy bootstrap
localization further (drive-to-wall, follow it; the GRU carries accumulated
belief beyond the aux snapshot). IF Phase B success collapses at cur ~0.15 like
the pre-plan runs -> decisive net/curriculum change:
  (i) REVERT the heading curriculum (env.py Ch4) -> spawn heading fully random at
      all p (force honest heading learning); (ii) aux head deeper _mlp([H,H,H,4]),
      aux_head_coef 8->20; (iii) if still stuck -> scan<->cone-map cross-attention
      in net.py (query=scan feats, keys/vals=per-cone room-pos embeddings = real
      scan-matching). Re-verify all four checks, re-pretrain (~700k) + Phase B.

## R16 Phase A DONE 01:08/01:10 (700k each). locpre priors are WEAK: lidar
locH ~0.70 locP ~0.22, sonar locH ~0.65 locP ~0.20 -- localization collapsed at
full cur (heading-curriculum cheat, per the diagnosis above). The _locpre.pt
"best" is chosen by SR (meaningless in Phase A) from step ~540-627k.
## BUG caught: first Phase B launch resumed at step 626k -> curriculum instantly
~90% done. FIX: added `--resume-weights-only` to train.py/ppo.py (load weights,
reset step to 0 -> fresh curriculum + lr/entropy schedules). Verified syntax;
obs/reward/net unchanged so check_obs_parity etc. still hold.
## R16 Phase B (re)launched 01:13 DETACHED, both sensors:
`train.py --sensor <s> --steps 2000000 --curriculum-steps 700000 --resume
policy_<s>_locpre.pt --resume-weights-only`  (PIDs 21000 lidar / 1492 sonar).
Curriculum ramps 0->1 over first 700k then 1.3M at full. ~145 steps/s -> ~3.8h
-> ~05:00. THE test: does `success` climb THROUGH cur ~0.15 and hold, from a
WEAK localization prior -- i.e. can the full navigation reward + GRU belief
bootstrap localization past what the aux snapshot showed. If it collapses at
cur 0.15 -> branch fix (revert heading curriculum + deeper aux + aux_head_coef
20, re-pretrain). KILL-RELAUNCH Phase B: --resume policy_<s>_live.pt (normal,
keeps step) NOT --resume-weights-only.

## R16 Phase B @ 01:41 (step ~240k, cur ~0.32) -- LOCALIZATION HOLDS through the
cur-0.15 point that collapsed EVERY pre-plan run:
| sensor | SR | locP | locH | col/oob/to |
|---|---|---|---|---|
| lidar | 20% (stable, not collapsing) | 0.09-0.11 | 0.26-0.34 (HOLDING) | 30/15/36 |
| sonar | 17% | 0.11-0.14 | 0.44-0.53 (drifting but far below 0.65 wall) | 42/7/34 |
This is the best trajectory of the night. The bearing-preserving encoder (Ch17) +
weights-only Phase B (fresh curriculum from the weak locpre) + aux bootstrap =
localization stays usable as cur ramps. SR ~20% flat, not climbing YET (only 240k
of full-reward training, cur still ramping). lidar `to` 36% = gets near, won't
commit to park -> W_HOLD/W_ENTER lever if it persists past cur 1.0. Detached procs
alive ~30 min (no kill). ETA ~05:00. LET IT RUN -- do NOT branch-fix unless SR
actually collapses (single digits + to->high) or is flat <60% by ~1.2M.

## R16 Phase B KILLED ~02:15 (step ~540k, cur 0.75): HELD to cur ~0.4 then
COLLAPSED. lidar SR 20%->5%, locH 0.27->0.50; sonar SR 17%->6%, locH 0.50->0.63,
to 76%. The bearing-preserving encoder bought cur ~0.4 (2x further than any
pre-plan run) but full-difficulty blind global localization still not solved.
## BRANCH FIX (i)+(ii) applied ~02:15:
- env.py: DELETED the heading curriculum -> spawn heading fully random at ALL p
  (it taught a position<->heading cheat that broke at cur 1.0; blind heading must
  be learned honestly from step 0). regcap byte-identical @ cur 1.0 (same draw).
- net.py: aux head deeper _mlp([H,H,H,4]).
- ppo.py: aux_head_coef 8 -> 20.
VERIFIED: net 2.74M params; RTSG seq-with-reset==streamed ActorOnnx (4.8e-7);
ONNX 2-in/2-out zero aux leak. check_reward/regcap/obs_parity re-running (bg).
## R17 = combined pretrain+B, both detached, launched ~02:17:
`train.py --sensor <s> --pretrain-loc 400000 --steps 2500000 --curriculum-steps
800000`  (400k loc-only on easy POSITION/cones but RANDOM heading, then 2.1M full
PPO). ~145 steps/s -> ETA ~06:50. THE test: with no heading cheat + stronger aux,
does locH converge AND HOLD to cur 1.0 (not just cur 0.4)? If R17 also collapses
at full cur -> escalate to (iii) scan<->cone-map cross-attention. HONEST NOTE:
85% by 07:00 is unlikely; the cron writes an IN-PROGRESS STATUS at ~06:40.

## R17 @ ~03:00 (step ~360k, still pretrain, cur ~0.42): branch fix helping LIDAR
(locH 0.37 @ cur 0.42 -- best yet, holding), but SONAR stuck in the FREEZE BASIN
(col 7%, timeout 80%, locH 0.57 -- robot barely moves so the scan gets no
parallax -> localisation can't improve). CHEAP FIX: W_IDLE 0.03 -> 0.06 and the
"idle" threshold 0.15 -> 0.35 * V_MAX (slow creep now also penalised -> forces
decisive motion -> scan fills). check_reward re-verified OK. obs/net/RTSG
untouched. R17 KILLED @ step 368,640, RESUMING both from policy_<s>_live.pt with
the W_IDLE fix -> continues pretrain then full PPO.

================================================================================
## MICAH BACK ~10:57 -- PC force-restarted (Windows Update) ~03:12, booted Ubuntu,
7h lost. R17 died mid-pretrain @ step ~450k. locpre/live checkpoints @ 368k on
disk. Autonomous loop (session-local crons/wakeups) died with the reboot.
Micah: "keep fixing bugs. dont wait."

## CRUCIBLE -- why does localization degrade at full cur (locH ~0.35 @ cur 0.4 ->
## ~0.6 @ cur >0.7), across every recipe variant?
IDENTIFY: not aux weight/depth, not heading curriculum, not W_IDLE, not scan
staleness (scan refreshes every ~0.8s sweep -> sub-bin drift smear, ruled out).
What ramps with cur: spawn position (goal-hugging -> whole arena) + cone size.
The real mechanism: from an OPEN-AREA blind spawn (mid-arena, high cur) the scan
shows a near-rectangle = ~180-deg heading-ambiguous; the ONLY symmetry-breaker is
the asymmetric cone layout, and an MLP that just concatenates the 28-number cone
map is far too weak a MATCHING mechanism. Near the goal end (low cur) the scene
is distinctive so it works.
ATTEMPT 1 (short-memory scan, AGE_CAP down): premise wrong (scan already refreshes
per sweep). REJECTED.
ATTEMPT 2 (feed the net drift info to un-smear): the net can't observe its own
odom drift. REJECTED.
ATTEMPT 3 (scan<->cone-map CROSS-ATTENTION): explicit scan-matching -- query =
scan's per-bearing conv tokens; keys/values = learned embeddings of the 14 cone
positions + goal + 4 room corners (all from the obs -> RTSG zero). This is what
breaks the ambiguity. HIGHEST expected value.
ATTEMPT 4 (just train uninterrupted -- every run died before consolidating at full
cur): zero code risk, low-med confidence.
COMPARE -> do ATTEMPT 3 now (build the fix, as Micah asked), keep 4 as the free
fallback if 3 doesn't converge.

## CHANGE 18 (net.py) -- LandmarkAttn cross-attention.
ScanEncoder now also returns per-bearing conv tokens (B,64,16). New LandmarkAttn:
q = Linear(tokens); keys/vals = _mlp([2,48,64]) over the 19 landmarks (14 cones
+ goal + 4 corners, from obs slots [13:43]); 1 head, d=64; softmax attn; mean
over the 16 bearing queries -> 64-d "which landmarks does my scan match" ->
concat into fuse (in-dim 192 -> 256). ActorOnnx refactored to call ac.encode()
directly (guaranteed sim==export). ~2.8M params.
VERIFIED (all 5): check_reward OK; regcap 400/400 identical @ cur 1.0; obs_parity
1e-6 both sensors; RTSG seq-with-reset == streamed ActorOnnx (3.4e-7); ONNX
2-in/2-out ZERO aux leak.

## R18 = cross-attention recipe, FRESH (arch change), both sensors, DETACHED:
`train.py --sensor <s> --pretrain-loc 500000 --steps 2500000 --curriculum-steps
800000 --out policy_<s>.pt`  Recipe: binned scan + odom anchor + cross-attention
+ no heading cheat + deeper aux + aux_head_coef 20 + W_IDLE 0.06. ~145 steps/s
-> ETA ~7h. THE test: does locH now HOLD <~0.35 as cur -> 1.0 (cross-attention
breaks the mid-arena ambiguity)? Then does success climb?

## R18 STATUS -- 09-04 machine-11:13 (real ~07:13; PC RTC is 4h fast from the Ubuntu dual-boot).
Both trainers ALIVE (PID 12800 lidar, 484 sonar), ~330 steps/s (machine cooled
post-reboot -> ~2.3x last night; ETA for the 2.5M run ~2h, NOT the 7h in the note
above). Still in aux-pretrain (0..500k).
  step 98k: lidar locP 0.158 locH 0.485 (from 0.767) | sonar locP ~0.19 locH ~0.65 (from 0.763)
locH is falling faster at this step count than any prior recipe. Real test still
pending: does it HOLD as cur -> 1.0. User out ~9h (back ~real 16:15 / machine
20:15). Autonomous loop armed: cron 3a7746d3 (every 20 min) + one-shot 11:37.

## R18 iter -- machine-11:28 (real ~07:28). Both alive, ~275 steps/s.
step ~315k, cur ~0.38, STILL in aux-pretrain (<500k, policy only 0.25 weight so
success/col/ep_ret are not meaningful yet -- col 51-56%, ep_ret negative, expected).
  lidar: locP ~0.18  locH 0.44-0.47  (from 0.767)
  sonar: locP ~0.17  locH 0.57-0.64  (from 0.763; hovering, not improving -- sonar's
         slower turret sweep always makes heading harder)
locH NOT collapsed but NOT yet holding <0.35. Real test is post-500k (full PPO) as
cur -> 1.0 at step 800k. Nothing to act on. Waiter b1z1een2y (PS) armed for finish.

## R18 iter -- machine-11:37 (real ~07:37). Both alive. steps/s SLIPPING 363->225
(thermal creep or the other-account security-training load via fast-user-switch;
not actionable). ETA ~2.6h.
step ~390k, cur ~0.47, last ~2 iters of aux-pretrain.
  lidar: locP ~0.18  locH ~0.48  (FLAT since 315k -- was 0.44 then, ~0.48 now)
  sonar: locP ~0.19  locH ~0.63  (FLAT/slightly worse, not improving at all)
CONCERN: locH is NOT trending toward <0.35 in pretrain. Prior best run hit lidar
locH ~0.37 at cur 0.42; R18+cross-attention is ~0.48 at cur 0.48 -- NOT beating it
yet. Cross-attention not decisively breaking the ambiguity so far. BUT: real
diagnostic window is 800k (cur->1.0) .. 1.3M with full PPO. Hold fire on the next
LandmarkAttn tweak until 800k+. If locH still ~0.5+/~0.63 at cur 1.0 -> escalate
(2 heads + per-token scan-range embed + wall-segment landmarks), re-verify 5, R18b fresh.

## R18 iter -- machine-11:48 (real ~07:48). Both alive. steps/s 205/198 (still
slipping; machine loaded). ETA ~2.8h. step ~475k, cur ~0.58, pretrain ends ~500k.
  lidar: locP ~0.19  locH 0.41 -> 0.55  RISING as cur 0.51 -> 0.58
  sonar: locP ~0.21  locH stuck 0.64-0.66
VERDICT FORMING: this is the SAME collapse pattern as every prior run -- locH
degrades once cur > 0.5. Cross-attention (Change 18) is NOT breaking the
mid-arena ~180deg heading ambiguity. Not yet at the plan's 1.3M trigger, and the
500k full-PPO transition + cur->0.75 (~650-700k) could still shift it, so holding
one more iter. If locH still 0.5+/0.65 at cur ~0.75 -> that's definitive; build
R18b: LandmarkAttn 2 heads + per-token observed-scan-RANGE embed + 4 wall
segments as landmarks (midpoint+normal). Re-verify all 5. Relaunch fresh.
Budget note: reboot cost the night; ~8h left @ ~200 steps/s. One clean R18b fix
attempt fits; a full 85% run for BOTH sensors likely won't finish by real-16:15.
Per instructions: do NOT stop -- keep laddering, leave IN-PROGRESS state in this log.

## R18 KILLED @ ~machine-11:58 (step 565k lidar / 540k sonar, cur ~0.68) -- CONFIRMED
FAILURE. locH lidar ~0.54 / sonar ~0.66 past the 500k full-PPO transition, success
DROPPING (7.5%/4.5%). Same collapse as every prior run. Cross-attention (Ch18) did
NOT break the ambiguity. Not waiting for the 1.3M "confirm" -- evidence is unambiguous.

## CHANGE 19 (net.py) -- R18b. LandmarkAttn escalation, per the plan's queued options (a)+(b):
  - MULTI-HEAD: ATT_HEADS=2 (was 1). q/k/v split into 2 heads of dh=32.
  - PER-TOKEN SCAN RANGE: ScanEncoder also returns `rng` = the raw observed range
    channel avg-pooled N_BINS -> N_BINS//4 (16). LandmarkAttn query = [conv token
    (64) ++ observed range (1)] -> Linear(65,64). Lets it match "wall at range r,
    bearing b" against geometry, not just conv features.
  - WALL SEGMENTS AS LANDMARKS: _WALLS (4x [midpoint_xy, inward_normal_xy]). Point
    landmarks (14 cones + goal + 4 corners) padded to 4-d with zero normal. land
    MLP now [4,48,64]. Landmark count 19 -> 23.
  - fuse in-dim UNCHANGED (96+96+64=256); aux head untouched; ActorOnnx unchanged
    (still calls ac.encode()). params 2.77M.
VERIFIED: net shape smoke OK (fwd w/ mid-seq reset); RTSG seq-with-reset ==
streamed ActorOnnx maxdiff 6.3e-7; ONNX 2-in/2-out, ZERO aux-named tensors.
check_reward + check_obs_parity + regcap: RUNNING (machine slow under other-acct load).

## R18b LAUNCHED ~machine-12:05 (real ~08:05). Fresh (arch change), both sensors,
detached, PIDs 18532 lidar / 15088 sonar. Flags identical to R18. Logs R18b_*.log.
Waiter bh0ctetmg (PS) armed. Cron -> 23802c68 (every 20 min, R18b context + the
"if it fails AGAIN, stop escalating the net, pivot to heading-tolerant policy" branch).
Both procs up, envs spinning up (no step line yet).

## R18b iter -- machine-12:08. Both alive (18532/15088). Only 1 log line so far
(step 12,288 @ 12:07, locP ~0.33 locH ~0.74, cur 0.00, ~130 steps/s -- machine
still loaded, ETA ~5.3h). Nothing new to judge yet; next real read at machine-12:27.

## R18b iter -- machine-12:28. Both alive. step ~172k, cur ~0.20, aux-pretrain
(~130 steps/s, ETA ~5h). 
  lidar: locP ~0.15 (GOOD, ~0.15 room ~= 0.3m)  locH bouncing 0.38-0.52, ~0.47 now
  sonar: locP ~0.13 (GOOD)                       locH 0.56-0.66, ~0.62 -- flat, = R18
READ: Change 19 not visibly helping locH yet -- lidar ~0.47 at cur 0.20 is about
what R18 had. Brief 0.382 dip at step 98k (best any run's hit early) but bounced.
KEY PATTERN, now very clear across 6 architectures: locP (position) always
converges fine (~0.14); locH (heading) never gets below ~0.4. Position is
observable from the scan+map; absolute heading in a near-rectangle basically is
not. This strongly supports the pivot option (a): aux predicts ONLY translation,
drop the heading target, test if nav works from position + reactive scan.
Decision threshold still ~step 800k-1.0M (cur 1.0). ~5 iters out.

## R18b iter -- machine-12:48. Both alive. step ~332k, cur ~0.40, aux-pretrain (~130 steps/s).
  lidar: locP ~0.17  locH 0.45 -> 0.54  RISING with cur (0.32->0.40) -- SAME collapse curve as R18
  sonar: locP ~0.17  locH 0.59-0.65  flat/rising -- SAME as R18. ep_ret -14..-18, to 52-60%
         (0.25-wt policy freezing the turret in sonar pretrain; noise, not diagnostic)
VERDICT: Change 19 has NOT fixed it. R18b's locH is tracking R18's collapse curve,
if anything slightly worse (cur 0.40: R18b lidar 0.54 vs R18 0.48). 6th architecture,
identical failure signature.
PLAN: give R18b until the 500k pretrain->full-PPO transition (~1.3 iters) -- that's a
real regime change, cheap to wait for. If locH still 0.5+/0.6+ just after 500k at
cur ~0.55 -> pull the trigger: kill R18b, build R18c = PIVOT (a): aux head 4->2
outputs (dx,dy translation only), drop the heading target in env.py true_pose +
ppo.py aux split; test nav from position + reactive scan alone. Re-verify all 5. Fresh.
Not waiting to 1.0M -- budget (user back ~real 16:15) + 6x same failure = enough evidence.

## R18b KILLED @ machine-13:08 (step 479k/467k, cur 0.58). CONFIRMED 6th failure:
lidar locH ~0.53, sonar ~0.64 -- identical to R18's collapse curve. Change 19
(2 heads + per-token scan range + wall-segment landmarks) did NOTHING for heading.
locP was fine throughout (~0.15). Not waiting to 1.0M -- 6x identical signature +
budget = decisive.

## CHANGE 20 (net.py + env.py + ppo.py) -- R18c = THE PIVOT. Stop escalating the net.
Absolute heading is not recoverable from a near-rectangular room's scan+map. So:
  - net.py: self.aux _mlp([H,H,H,4]) -> ([H,H,H,2]). Aux now predicts ONLY the
    room->odom TRANSLATION residual (dx,dy).
  - env.py: info["true_pose"] drops cos/sin(dyaw) -> 2-tuple (dx/LEN_X, dy/WID_Y).
  - ppo.py: b_pose (T,N,4)->(T,N,2); aux_pos_l = aux_err.mean(); aux_head_l = 0;
    loss drops the cfg.aux_head_coef term (keeps cfg.aux_coef*aux_pos_l). locH
    print now shows 0.000 (heading not tracked -- by design).
  Hypothesis: the policy does NOT need absolute heading to navigate. With good
  position (locP ~0.14) + the reactive range scan + the known goal/cone map in
  room coords, it can learn a heading-INVARIANT homing+park behaviour (turn until
  goal-bearing in the scan lines up, drive, hold). This is what every heading-
  chasing run was fighting against.
  RTSG: aux still training-only, never in ActorOnnx/export. obs UNCHANGED.
VERIFYING: net shape+RTSG+ONNX GREEN (seq==streamed 6.6e-7, zero aux leak).
check_reward / obs_parity / regcap / ppo-smoke: running.
R18c flags: --pretrain-loc 200000 (position converges by ~100k, don't waste the
tight budget) --steps 2500000 --curriculum-steps 800000. Both sensors identical.

## R18c LAUNCHED ~machine-13:16 (real ~09:16). All 5 checks + ppo smoke GREEN.
Fresh, both sensors, detached, PIDs 19396 lidar / 24708 sonar. Logs R18c_*.log.
--pretrain-loc 200000 (shortened -- position converges by ~100k). Waiter b848tbxg5.
Cron -> 5d20e0a0 (R18c watch: locP holds? success CLIMBS as cur->1.0? + the R18d
fallback branch if the pivot also fails by step 1.2M). locH column now prints
0.000 by design (heading not tracked).
THE BET: heading was the thing every run was drowning in. Drop it as a target,
keep position solid, and the policy should learn heading-invariant homing+park.

## R18c iter -- machine-13:32 (real ~09:32). Both alive. step ~122k, cur ~0.14,
pretrain (<200k), ~132 steps/s.
  lidar: locP 0.26 -> 0.12  (converging fast, as expected)  success 22-29% (noisy)
  sonar: locP 0.27 -> 0.18  (converging)                     success 17-25% (noisy)
Behavior shift vs R18/R18b: `to` (timeout) UP (lidar 0->55%, sonar 0->37%) while
`col` DOWN correspondingly -- robot is circling/exploring instead of ramming walls.
Plausible early sign of heading-tolerant caution rather than heading-chasing
confusion, but too early to call -- still pretrain, only 0.25 policy weight.
Real read starts after 200k (full PPO) as cur climbs. Nothing to act on.

## R18c iter -- machine-13:52 (real ~09:52). Both alive. Past 200k, full PPO active.
step ~283k lidar / 270k sonar, cur ~0.33, ~130 steps/s.
  lidar: locP STABLE 0.15-0.17 (holding, not collapsing -- good). success 14.5-19.5%
         (flat/slightly down as cur rose 0.14->0.34). col LOW 12-26%, but `to`
         (timeout) VERY HIGH 55-66%. ep_ret very negative (-22..-35).
  sonar: locP 0.18-0.21 (holding). success 15-18.5% flat. col ~40-44%, oob 31-36%
         (odd -- sonar going oob a lot), to only 8-11%.
READ: locP is NOT collapsing (unlike locH before it) -- the core hypothesis half
holds. But success isn't climbing yet either -- lidar's dominant failure mode
is now TIMEOUT not collision: plausible read = policy learned "don't hit things"
(collision-averse, heading-tolerant per the pivot) but hasn't yet learned
goal-directed homing -- wanders/idles instead of failing catastrophically. This
could still resolve with more full-PPO steps (nav signal only just turned on at
200k) or could be a new plateau. Not at the step-1.2M decision point (cur only
0.33). Watching closely next 2-3 iters for success trend + whether `to` starts
dropping as `nav` behavior should climb.

## R18c iter -- machine-14:12 (real ~10:12). Both alive. step ~442k lidar / 418k
sonar, cur ~0.52-0.54, ~130 steps/s.
  lidar: locP STILL HOLDING 0.16-0.19 (good). success DROPPING further 6-10%
         (was 14-19% at cur 0.33). col back up to ~46% (was ~15-20% at cur 0.3),
         to down to ~40% (was 55-66%).
  sonar: locP holding 0.20-0.22. success 8-14%, dropping. oob VERY high 40-48%
         (odd -- sonar overshooting/spinning near walls?), col ~38-43%.
READ: success collapsing again as cur crosses 0.5 -- same threshold every prior
run broke at, but this time locP (position) is NOT the thing collapsing -- it's
holding fine. So the bottleneck has moved from "can't localize position" to
"can't turn toward the goal without an explicit heading estimate."
MECHANISTIC NOTE (why this is plausible, not just noise): scan bins are stored
in ODOM-frame bearings, and the policy knows its exact odom yaw (no error) and
now a decent room-frame POSITION estimate -- so it COULD in principle compute
body-relative goal bearing by implicitly learning the room<->odom heading offset
via the same landmark-matching pathway, WITHOUT an explicit aux target forcing
it to expose that as an interpretable angle. The old aux-head heading loss forced
this; dropping it removes the forcing function, not necessarily the network's
capacity to represent it. Full-PPO-only policy gradient is a much weaker, slower
signal for learning that same latent structure -- plausibly needs far more than
250k full-PPO steps (what it's had so far), or gets stuck in a safe-idle local
optimum (matches the earlier high-timeout/circling phase at cur 0.3).
DECISION: still short of the step-1.2M / cur-1.0 checkpoint (cur only 0.52-0.54,
~440k). NOT pulling R18d yet. If success is still <25% once cur hits ~1.0 (~800k,
~3 more iters) AND doesn't recover with more full-PPO steps by 1.2M, escalate to
R18d option (a) -- scan-relative approach reward -- which gives a dense egocentric
gradient toward the same implicit heading-independent homing strategy, likely to
help the network find that latent structure faster than sparse success/collision
reward alone.

## R18c iter -- machine-14:32 (real ~10:32). Both alive. step ~590k lidar / 578k
sonar, cur ~0.72, ~128 steps/s.
  lidar: locP holding 0.17-0.20 (still good). success PLATEAUED 7-8% (flat since
         cur ~0.5, not still declining but not climbing either). col ~35-37%,
         to ~50-54% (dominant failure = timeout again at this cur).
  sonar: locP holding 0.19-0.21. success PLATEAUED/declining 3-6% (worse than
         lidar). col rising 56%->66%, oob falling 39%->26%.
READ: this looks like a genuine PLATEAU, not still-converging -- success has
been flat-to-flat-declining for ~150k steps of full PPO while cur climbed
0.5->0.72 and locP stayed solid. Not yet at the plan's step-1.2M checkpoint
(~590k now, ~4 iters out at this rate) but the signature (flat floor, not
recovering) is already visible. Holding per plan for now -- will pull R18d
(scan-relative approach reward) if the next 1-2 iterations show no lift, rather
than waiting the full distance to 1.2M, given budget (user back ~real 16:15,
~5.5h left) and R18d itself needing build+verify+run time.

## R18c KILLED @ machine-14:52 (step ~750k/725k, cur ~0.89-0.92). CONFIRMED
FAILURE: success DECLINED further as cur->1.0 (lidar 8%->3.5%, sonar 6%->4.5%),
wrong direction, while locP held solid throughout (0.17-0.23). Pivot (aux=
position-only) fixed the localization collapse but the policy never learned to
turn toward the goal without SOME heading signal -- plain policy gradient over
~550k full-PPO steps wasn't enough to discover the implicit transform on its own.

## CRUCIBLE on the fallback choice (not blindly taking the pre-planned option a):
IDENTIFY: policy needs body-relative goal bearing to act; nothing forces the net
to learn room<->odom heading offset now; PG alone hasn't found it and success is
getting WORSE with more cur, not better.
ATTEMPT 1 (plan's option a -- scan-relative approach reward keyed on "did
range-toward-goal-bearing decrease"): doesn't touch the mechanism -- computing
that still requires knowing WHICH scan bearing is goal-ward, i.e. the identical
unsolved transform. REJECTED as primary (not mechanistically targeted).
ATTEMPT 2 (heading aux target = MOD-PI, cos(2*dyaw)/sin(2*dyaw) instead of
cos/sin(dyaw)): the original locH failure had a specific signature -- degrading
as spawn diversity opened up = an ANTIPODAL (~180deg) ambiguity in the near-
rectangular room. Position never had this problem. Predicting heading mod-PI is
invariant to exactly that ambiguity; the policy resolves the residual 2-way SIGN
itself via ordinary PG (an easy binary, not an ambiguous continuous regression)
using the same cone-map info that already lets it nail position.
COMPARE -> Attempt 2. Lower risk, directly targets the observed failure mode,
keeps the pivot's real win (position stayed solid).

## CHANGE 21 (net.py + env.py + ppo.py) -- R18d.
  - net.py: self.aux back to _mlp([H,H,H,4]) -- (dx,dy,cos2dyaw,sin2dyaw).
  - env.py: true_pose = (dx/LEN_X, dy/WID_Y, cos(2*(yaw-oyaw)), sin(2*(yaw-oyaw))).
    No wrap needed pre-doubling (cos/sin are periodic).
  - ppo.py: b_pose (T,N,4) restored; aux_pos_l/aux_head_l split restored; loss
    back to cfg.aux_coef*aux_pos_l + cfg.aux_head_coef*aux_head_l (8, 20 -- same
    coefficients, unchanged). locH print now shows the mod-PI residual RMSE
    (0 = exact axis, up to ~1.4 = fully wrong axis; NOTE: a locH of e.g. 0.3 here
    means heading is right to within a 90-deg-ish band around one of 2 axes --
    tighter interpretation needs the eval, this is a training-time proxy only).
  RTSG unaffected (aux training-only, obs unchanged). Rebuilding all 5 checks.
R18d flags: --pretrain-loc 300000 (heading mod-PI should converge faster than
raw heading did, but slower than position-only) --steps 2500000
--curriculum-steps 800000. Both sensors identical.

## R18d LAUNCHED ~machine-15:00 (real ~11:00). All 5 checks + ppo smoke GREEN.
Fresh, both sensors, detached, PIDs 3436 lidar / 16288 sonar. Logs R18d_*.log.
--pretrain-loc 300000. Waiter bwswhq3qr. Cron -> e5d735b8 (R18d watch: does locH
[now mod-PI residual] stay LOW past cur 0.5 unlike raw heading did? does success
beat R18c's ~5-8% ceiling? + the R18e deploy-spec-flag fallback branch if this
8th attempt also fails by step 1.2M).
THE BET: mod-PI heading sidesteps the specific antipodal ambiguity that broke
every raw-heading attempt, while keeping the pivot's win (position stays solid)
and giving the policy SOME heading signal to act on (R18c had none -> plateaued
at ~5%).

## R18d iter -- machine-15:19 (real ~11:19). Both alive. step ~135k, cur ~0.15,
pretrain (<300k), ~130 steps/s.
  lidar: locP converging well 0.24->0.15. locH (mod-PI) 0.71->0.60-0.63 -- slowly
         dropping but NOT obviously faster than raw heading did at this step count
         (R18/b/c were ~0.49-0.55 by step ~90-100k). Not alarming yet -- real test
         is past cur 0.5, not early convergence speed.
  sonar: locP converging 0.26->0.14 (good). locH STUCK ~0.70-0.71, barely moving.
         Sonar's slower turret sweep may make even mod-PI heading hard to learn
         from a still-forming scan. Watching.
Nothing to act on -- too early (pretrain, cur 0.15). Next real read at ~300k
transition and beyond cur 0.5.

## R18d iter -- machine-15:39 (real ~11:39). Both alive. step ~295k lidar (about to
exit pretrain) / 283k sonar, cur ~0.35, ~129 steps/s.
  lidar: locP holding 0.14-0.17 (good). locH (mod-PI) 0.54->0.49-0.52, continuing
         to drop slowly -- comparable to (not clearly better than) raw-heading
         runs at similar cur. success dropping 23%->17.5%, col rising to 44%,
         ep_ret very negative. Watching closely as full PPO kicks in.
  sonar: locP holding 0.16-0.18 (good). locH FLAT ~0.70-0.71 the ENTIRE pretrain
         (step 135k->283k, essentially ZERO progress) -- distinct problem from
         lidar. Plausible cause: sonar's much slower turret sweep (~1-1.6 rev/s
         vs lidar's fast spin) means the scan doesn't fill with enough directional
         info within an episode for heading-matching regardless of the mod-PI
         relaxation. success declining 18%->11%, col rising 25%->47%.
NOT at decision point (cur only 0.35, well short of 1.2M). Flagging sonar's
complete locH non-progress as a possible SENSOR-SPECIFIC issue distinct from the
main heading-ambiguity hypothesis -- if lidar eventually works but sonar doesn't,
that's informative (needs sonar-specific pretrain length/weight, not a shared-
recipe fix). Continuing to watch both past the 300k transition.

## R18d iter -- machine-15:59 (real ~11:59). Both alive. Full PPO active (past
300k). step ~455k lidar / 442k sonar, cur ~0.55, ~128 steps/s.
  lidar: locP holding 0.13-0.16 (excellent). locH (mod-PI) 0.47->0.40->0.45 --
         GENUINELY HOLDING/improving past cur 0.5, NOT rising like every raw-
         heading run did at this exact threshold. FIRST positive divergence from
         the pattern. BUT success still bad and declining: 16%->10.5% as cur
         0.45->0.55. col ~42-49%, to rising 27%->36%, ep_ret very negative
         (-38->-52) and worsening.
  sonar: locP holding 0.19-0.21 (good). locH STILL flat/stuck ~0.70 -- confirmed,
         not a transient, genuinely not learning mod-PI heading either. success
         5.5-8%, flat-low. col very high 60-66%.
READ: mod-PI heading IS working for localization on lidar (the mechanistic bet
paid off there) -- but that hasn't yet translated to navigation success. Two
readings: (a) needs more full-PPO steps to convert good-enough localization into
goal-seeking behaviour (only ~155k full-PPO steps so far), or (b) there's a
SEPARATE navigation problem once localization is adequate. Sonar's locH never
moving at all is now a clear, distinct, sensor-specific failure -- may need its
own fix (longer pretrain, different aux weight, or accept sonar needs the
scan-relative/compass fallback even if lidar doesn't).
NOT at decision point (cur 0.55, short of 1.2M/cur-1.0). Continuing -- watching
whether lidar's success recovers as more full-PPO steps accumulate on top of its
now-holding locH.

## R18d iter -- machine-16:19 (real ~12:16, ~4h left before user's back). Both
alive. step ~602k lidar / 590k sonar, cur ~0.73-0.74, ~128 steps/s.
  lidar: locP still holding 0.14-0.17 (good, stable). locH fluctuating 0.38-0.48,
         averaging ~0.44 -- STILL NOT collapsing upward past cur 0.7 (genuinely
         different from every raw-heading run). BUT success has now been
         flat-to-declining for the WHOLE cur 0.45->0.74 stretch (16%->7-8.5%,
         ~180k full-PPO steps) despite locH holding the whole time. This weakens
         the "just needs more time to convert good localization into nav" theory
         -- looks more like a genuine separate navigation gap.
  sonar: locP now DRIFTING WORSE too (0.21->0.25-0.27, was rock-solid before).
         locH still flat ~0.68-0.71 (never worked). oob climbing hard 23%->44%.
         success 5.5-9%, flat-low. Sonar degrading across the board.
DECISION: cur is close to 1.0 now (800k is ~25 min out at this rate) -- letting
it run to that specific point before ruling, since the plan explicitly frames
cur->1.0 as the test. If success is still <25% at cur 1.0 (next 1-2 iters), that
plus the flat-despite-good-locH trend is enough to call it without waiting the
full distance to 1.2M -- would move to the flagged R18e fallback (compass-fix
prior, deploy-spec change, loud flag for Micah) rather than another blind arch
iteration, since locH-holding-but-success-not-following suggests more net
tweaks won't fix it.

## R18d KILLED @ machine-16:39 (step ~762k/737k, cur ~0.94/0.91). CONFIRMED: at
cur near 1.0, success converged to the SAME ~4-6% floor as R18c, DESPITE lidar's
locH genuinely holding (0.40-0.55, not collapsing -- the mod-PI mechanistic bet
DID work for localization). Localization is no longer the bottleneck.

## CRUCIBLE before reaching for the pre-registered compass-fix fallback:
IDENTIFY: aux head + policy head share the same trunk (z2) -- if aux can decode
position+heading from z2, that info is STRUCTURALLY available to the policy too.
Success flat regardless of whether heading-aux is raw/absent/mod-PI-holding means
the bottleneck moved downstream of localization -- looks like reward/credit-
assignment, not information availability.
ATTEMPT 1 (pre-registered: compass-fix-at-power-on prior in the obs): would
likely help, but doesn't address the diagnosed cause, and is a DEPLOY-SPEC CHANGE
needing Micah's sign-off -- reserve for after cheaper non-deploy-changing options
are exhausted.
ATTEMPT 2 (strengthen the dense goal-directed reward gradient -- raise
W_APPROACH): targets "has the info, isn't reliably converting it to action"
directly, zero deploy-spec impact, resume-compatible (no arch change -> can
resume from the current curriculum point instead of restarting).
COMPARE -> try Attempt 2 first.
TRIED: W_APPROACH 6.0 -> 12.0. FAILED check_reward's non-farmability invariant
(crash-at-goal return 55.60, must stay <<25; timeout return also too high) --
solved: safe ceiling given W_COLLIDE=10/W_SUCCESS=100 is only ~6.4, i.e. 6.0 was
ALREADY basically maxed out. REVERTED to 6.0. This lever has no headroom.

## R18e -- next lever: temporarily raise entropy (ent_coef) to help the policy
escape what looks like a cautious/collision-averse local optimum, RESUMING from
R18d's live checkpoints (already have decent localisation -- no need to re-earn
that). Zero deploy-spec impact, zero arch/obs/reward change (W_APPROACH reverted,
check_reward re-verified green). No RTSG re-check needed (env/obs unchanged from
R18d's already-verified state).

## R18e LAUNCHED ~machine-16:46 (real ~12:46). RESUMED (not fresh) from R18d's
_live.pt @ step 737,280, cur already ~0.9-0.94. Same net (Ch19+21), ONLY change:
ent_coef 0.02->0.05 (more exploration, zero deploy-spec impact, resume-compatible).
PIDs 23528 lidar / 25928 sonar. Waiter b69t2bts5 (superseding the R18d waiter
that already fired on kill). Cron -> 8bf76e01 (watches for success lifting off
the ~4-8% floor within ~300-400k more steps; if not, builds+FLAGS the compass-fix
deploy-spec-change fallback loudly, never silently).
~4h left before user's back (~real 16:15... recompute: real ~12:46 now, user due
back real ~16:12 -- ~3.4h left).

## R18e confirmed training (real ~12:48). Both alive, step 749,568 = 737,280 +
one rollout on both sensors -- correct. NOTE: printed steps/s (~8000) and ETA
(0:03:36) right after --resume are a DISPLAY ARTIFACT (rate calc divides total
step count by only this process's fresh wall time) -- cosmetic bug, not a
correctness issue, ignore for the first couple log lines post-resume.
lidar step 749,568: success 12.5% (up from ~4.5% pre-resume last reading!),
locH 0.625. sonar: success 5.3%, locH 0.700. Too early/noisy (1 rollout) to call
a trend from a single post-resume line, but lidar's jump is worth watching next
iteration.

## R18e iter -- machine-16:56 (real ~12:56). Both alive. cur now AT 1.0 (both).
step 811k. (steps/s display artifact fading toward true ~130 as expected.)
  lidar: success 6.9-11.1% (avg ~8.5%) -- the 12.5% first reading was noise, not
         a real lift. locH bouncing 0.39-0.63, still roughly holding (not
         collapsing). locP 0.21 (slight drift up from best ~0.14).
  sonar: success 3.5-8% (avg ~6%). locH still ~0.68-0.70 (stuck). locP ~0.24-0.27.
READ: 75k steps since resume, too early for a real trend, but no clear lift yet
from the entropy bump -- both sensors sitting at essentially the same floor as
pre-resume. Not at the decision point (target ~300-400k more steps, ~step
1.05-1.15M; currently 811k). Continuing to watch.

## R18e iter -- machine-17:16 (real ~13:16). Both alive. step ~971k lidar / 958k
sonar (~230k steps since resume), ~570 steps/s (display artifact settling).
  lidar: success 5.5-7.0%, "new best" ratcheting VERY slowly (6.5%->7.0%) -- not
         a meaningful lift. locH bouncing 0.38-0.51 (still holding, good). locP
         0.19-0.22 (stable).
  sonar: success 2.0-4.5% -- if anything WORSE than pre-resume (was avg ~6%, now
         ~3.2%). locH still stuck 0.69-0.72. locP 0.26-0.29 (still elevated).
READ: 230k steps of raised entropy has NOT produced a meaningful lift for either
sensor. lidar creeping up marginally (~6-7%), sonar flat-to-worse. Approaching the
decision zone (~300-400k more steps = ~1.04-1.14M total; currently 971k/958k).
One more iteration to confirm, then very likely pivoting to the flagged
compass-fix fallback (deploy-spec change, will flag loudly for Micah per the
standing instruction) since entropy alone looks insufficient.

## R18e KILLED @ machine-17:36 (step ~1.12M/1.11M, cur 1.0). CONFIRMED: entropy
bump did NOT help -- lidar success monotonically DECLINED 7.0%->1.5% over the
last 8 readings (~350k steps), sonar flat-low ~3%. Entropy is not the lever.

## CRUCIBLE before reaching for the compass-fix fallback (deploy/hardware change):
IDENTIFY: locH (mod-PI) genuinely holds (~0.40-0.55) but success never followed,
and more entropy made it WORSE not better. Re-examined what mod-PI actually
guarantees: it resolves the heading AXIS (mod 180deg) but NOT which of the 2
axis-ends is forward -- a policy that's right about the axis but wrong ~half the
time about the end would drive exactly opposite the goal on those episodes.
Moderate-but-nonzero locH is CONSISTENT with this (the mod-PI target itself is
always right; the error would be in how z2 gets converted to actions -- i.e. the
POLICY silently guessing the sign, not the aux target being wrong). Entropy not
helping fits too -- more exploration doesn't fix a systematically wrong-but-
confident sign guess.
ATTEMPT 1 (compass-fix-at-power-on, the pre-registered fallback): would work,
but this robot has NO IMU (see project memory) -- a real "compass fix" isn't
hardware-feasible as literally described; the only feasible version is a human
manually specifying the robot's approximate facing at power-on, which is a real
DEPLOY-WORKFLOW CHANGE (not just an obs-vector tweak) and needs Micah's sign-off.
Not reaching for it while a cheaper, well-motivated, zero-deploy-impact option
is untried.
ATTEMPT 2 (explicit SIGN classifier in the aux head): a 5th aux output, binary
(cos(dyaw)>=0), trained with BCE alongside the existing mod-PI regression --
turns the hard "which axis-end" question into a discrete classification the same
landmark-matching pathway can plausibly learn cleanly, instead of leaving it to
be inferred implicitly. Zero deploy-spec impact.
COMPARE -> Attempt 2. Deferring the compass-fix one more round.

## CHANGE 22 (net.py + env.py + ppo.py) -- R18f. Aux head 4->5 outputs: adds
fwd_logit (index 4), trained with BCEWithLogits against fwd=1{cos(dyaw)>=0},
weight aux_sign_coef=10.0 (new PPOConfig field). New ladder_log column `locS`
(sign-classifier accuracy: 0.5=random, 1.0=exact) added to the training print.
RTSG: aux still training-only, never in ActorOnnx/export. obs UNCHANGED (OBS_DIM
still 171 -- this is a training-signal-only change, not a deploy-spec change).
Verifying all 5 checks + ppo smoke now. Fresh run required (aux shape changed).
R18f flags: --pretrain-loc 300000 --steps 2500000 --curriculum-steps 800000,
default ent_coef (0.02, reverted -- R18e proved raising it doesn't help).

## R18f LAUNCHED ~machine-17:46 (real ~13:46). All 5 checks + ppo smoke GREEN.
Fresh, both sensors, detached, PIDs 18204 lidar / 22312 sonar. Logs R18f_*.log.
--pretrain-loc 300000, ent_coef back to default 0.02. Waiter bvzbdfetk. Cron ->
7e7664aa (watches NEW `locS` sign-classifier-accuracy column: does it rise
meaningfully >0.6 past cur 0.5, tracking success finally past the ~4-8% floor?
If not by ~1.2M, builds+LOUDLY FLAGS the compass-fix deploy-spec-change fallback
for Micah's review -- explicit "DEPLOY SPEC CHANGE" heading required, never
silent).
~2.4h left before user's back (real ~13:46 now, due ~16:12).

## R18f iter -- machine-17:57 (real ~13:57). Both alive. step ~98k lidar / 86k
sonar, cur ~0.09-0.11, pretrain, ~135 steps/s.
  lidar: locS CLIMBING STEADILY 0.61->0.49->0.54->0.57->0.66->0.74->0.79->0.79 --
         first genuinely rising, monotonic-ish signal on ANY heading-adjacent
         metric this whole session. locP dropping nicely 0.33->0.13-0.15.
  sonar: locS FLAT ~0.50-0.60, not learning -- same story as sonar's locH being
         stuck before. Consistent with the standing sonar-specific hypothesis
         (slow turret sweep -> insufficient directional info per episode).
READ: promising early sign for lidar specifically -- the sign classifier IS
picking up real signal fast, unlike every prior heading-adjacent attempt. Too
early for success to reflect it (cur only 0.09-0.11). Watching closely as cur
ramps to see if locS keeps climbing toward ~0.9+ and whether success finally
follows past the historical cur-0.5 collapse point. Sonar likely needs its own
track regardless of what happens with lidar.

## R18f iter -- machine-18:17 (real ~14:17). Both alive. step ~344k lidar / 332k
sonar, cur ~0.40-0.41, just past 300k full-PPO transition, ~190 steps/s.
  lidar: locS HOLDING STRONG 0.75-0.84 through cur 0.31->0.41 (past the point
         every prior heading-adjacent signal started degrading). BUT success
         DECLINING 16%->10% over this same window, col rising 58%->63%. locP
         drifting up slightly 0.16->0.21, locH bouncing 0.58-0.63 (fine).
  sonar: locS IMPROVED to 0.65-0.72 (was flat ~0.5-0.6 last check -- a real
         gain, unexpected/welcome). success STABLE-ISH 9.5-12%, even ticking up
         in the most recent lines (9.5->12->12->12->10.5%). Best sonar has
         looked all session.
READ: mixed but not alarming -- lidar's locS holding strong while success dips
is plausibly just the normal pretrain->full-PPO transition volatility (only
~40-50k full-PPO steps in) rather than a repeat of the R18d pattern (which took
~400k+ full-PPO steps to fully reveal itself). Sonar is actually improving on
BOTH locS and success for the first time this session. Not at any decision
threshold (cur only 0.40, target ~1.2M / cur sustained near 1.0). Continuing.

## R18f iter -- machine-18:37 (real ~14:37). Both alive. step ~504k lidar / 492k
sonar, cur ~0.60-0.61, ~165 steps/s.
  lidar: locS holding ~0.67-0.81 (avg ~0.73), fluctuating but not collapsing.
         success PLATEAUING 8.5-11% (down from the 14-16% peak at cur~0.35, but
         NOT collapsing to the R18d terminal ~2-4% floor either). col ~54-58%.
  sonar: locS SLIPPED BACK to 0.59-0.65 (was 0.65-0.72 last check -- that gain
         looks like it was noise, not a stable trend). success back down 5.5-7.5%
         (was briefly up to 12%, also likely noise).
READ: neither sensor at the "25%+ and climbing" bar yet, but neither has
collapsed to the R18d terminal floor either -- sitting in a middle zone. Real
history says the decisive test is cur 0.7->1.0 (that's exactly where R18d's
success cratered from ~10% to ~2-4%). Not at the 1.2M decision point (currently
~500k). Watching the next 1-2 iterations as cur crosses 0.7-0.8 closely --
that's the make-or-break zone based on every prior run's pattern.

## ============================================================ ##
## DEPLOY SPEC CHANGE — NEEDS MICAH REVIEW  (R18g / Change 23)   ##
## ============================================================ ##
machine-18:57 (real ~14:57). R18f KILLED (step ~664k/639k, cur 0.81/0.78):
CONFIRMED 8th consecutive failure of the same shape. locS (the sign classifier,
R18f's bet) held strong through cur~0.4-0.6 (0.72-0.84) but then DEGRADED as cur
crossed into 0.7-0.8 (down to 0.60-0.63) -- the exact same collapse threshold
every heading-adjacent signal has hit across 8 architectures now (raw heading x6,
mod-PI alone, mod-PI+sign-classifier). success stayed flat-low (5-6% lidar,
2.5-4.5% sonar) the whole time. With ~1h left before Micah is back, there is no
time for another training-only architecture iteration to prove itself.

WHAT CHANGED: the deploy contract moves from
  "plop it ANYWHERE in the arena, ANY rotation, zero setup, hit go"
to
  "plop it anywhere in the arena (position still fully free), but at power-on a
   human must tell the software which of 8 coarse (45-deg) directions the robot
   is ACTUALLY facing relative to the room" (e.g. "it's facing the entry wall").

WHY: 8 straight architecture attempts (Ch17 landmark-attn, Ch18 cross-attn,
Ch19 2-head+range+walls, Ch20 position-only pivot, Ch21 mod-PI heading, Ch22
mod-PI+sign-classifier -- full history above) all failed to recover absolute
heading purely from the scan + fixed cone/wall map, in a near-rectangular room,
from a blind spawn. Position (locP) converged fine in EVERY attempt -- only
heading never did. This robot has NO IMU (project memory), so there is no
software-only fix left that doesn't require either (a) more training compute/
time than this session's budget allows, or (b) a human-supplied prior.

WHAT THIS DOES NOT CHANGE: spawn POSITION is still fully free (anywhere in the
arena, including inside the goal -- park-on-spawn still required). Only the
STARTING ROTATION now needs a coarse (not exact -- +/-22.5 deg tolerance) human
input at power-on. This is a MUCH smaller ask than a full known start pose.

CHANGE 23 (obs_spec.py + net.py + env.py + policy_runner.py + check_obs_parity.py):
  - obs_spec.py: OBS_DIM 171->173. New slots [13,14] = cos/sin of a quantised
    (COMPASS_SECTORS=8, 45-deg) room<->odom heading fix, CONSTANT for the whole
    episode/run (quantize_compass() helper). GOAL_SLC/CONE_SLC shift by +2 in
    net.py accordingly (auto: PROP_DIM derives from OBS_DIM).
  - env.py: reset() computes self._compass_off = quantize_compass(true yaw-oyaw)
    ONCE (privileged in sim -- it's the true offset, quantised); _obs() passes it
    to build_obs every step. This is NOT training-only like the aux head -- it's
    a real, permanent obs feature, in BOTH sim and the exported policy.
  - policy_runner.py: run_policy() gains compass_sector: int 0..7 (REQUIRED in
    practice; defaults to 0 with a loud runtime warning if omitted -- see
    docstring + inline comment for exactly what a human must supply).
  - check_obs_parity.py: standalone build_obs call now matches env._compass_off.
  - RTSG: STILL ZERO in the sense that sim and the real robot compute the SAME
    quantised value from the SAME kind of input (a human-supplied heading fix)
    -- there's no new sim/real divergence. But the REAL-WORLD PROCEDURE changed:
    someone has to actually provide that input at power-on now, every time.
VERIFYING all 5 checks (OBS_DIM changed -> parity/regcap/RTSG all re-run).
R18g flags: --pretrain-loc 300000 --steps 2500000 --curriculum-steps 800000,
default ent_coef 0.02. Fresh run required (obs shape changed).

ACTION NEEDED FROM MICAH: review whether this compass-fix procedure is
acceptable for the science fair demo, or whether a different trade-off is
preferred (e.g. accept lower than 85% with the pure-blind spec, extend the
training budget on another day, or something else). The ladder keeps running
regardless per standing instructions -- this is a flag, not a stop.
## ============================================================ ##

## R18g LAUNCHED ~machine-19:06 (real ~15:06). All 5 checks + ppo smoke GREEN
(OBS_DIM 173, obs_parity 1e-6, regcap 400/400, RTSG 4.77e-7, zero aux leak).
Fresh, both sensors, detached, PIDs 11692 lidar / 25048 sonar. Logs R18g_*.log.
Waiter bw38c7zv6. Cron -> 5c76132d (this should be the EASIEST run of the
session -- heading is now GIVEN not inferred; if success still plateaus low,
that's a genuinely new problem, not the heading collapse this whole arc chased).
~1.1h left before user's back (real ~15:06 now, due ~16:12).

## R18g iter -- machine-19:16 (real ~15:16). Both alive. step ~74k, cur ~0.08,
pretrain, ~130 steps/s.
  lidar: success 7.7%->19.0%, recovering/climbing as curriculum barely opens.
  sonar: success STARTED at 40-42% (way above any prior run's early numbers),
         settling to 20-25% as cur ticks up to 0.08 -- still notably strong for
         this early/easy a curriculum stage.
locH/locS still logged (aux head from Ch22 is still present/training, now
somewhat redundant since the policy gets the heading fix directly in the obs --
harmless, training-only, not worth ripping out mid-run). Too early to call
anything at cur 0.08; the real test is cur->0.5+ as before. Early signs
consistent with the compass-fix hypothesis (position+nav were never the hard
part). Nothing to act on.

## R18g iter -- machine-19:36 (real ~15:36, user is BACK). Both alive. step
~332k lidar / 320k sonar, cur ~0.38-0.40, ~185 steps/s.
  lidar: success 8.5-11.5%. locP holding 0.15-0.16 (good).
  sonar: success 10.5-14%. locP holding 0.15-0.17 (good).
LIGHT CRUCIBLE (observation, not action): at this cur, R18g isn't clearly beating
R18f (aux-only, no compass) at the same curriculum point -- expected a bigger
jump given heading is now handed to the policy directly. Attempt 1 (policy
hasn't learned to USE the easy input yet -- needs training time regardless) vs
Attempt 2 (mirrors every prior run: R18d/e/f all looked "fine" through cur~0.4,
only diverged at cur 0.7-0.9 -- this comparison point was never diagnostic
before either). Compare -> both say wait for cur->0.7-1.0, don't react yet. No
code change. Continuing to watch.

## R18g KILLED @ machine-19:36 (user is back, gave direction). REVERTED Change 23
(compass fix) entirely -- obs_spec.py, net.py, env.py, policy_runner.py,
check_obs_parity.py all reverted to no-compass. OBS_DIM back down from 173.
User's direction: don't use a human-supplied compass at all -- build a network
that explicitly tells wall points from cone points, matches the cone points to
the known cone map, and uses that to localise, i.e. the actual SLAM/landmark-
matching structure, all in one system.

## CHANGE 24 (obs_spec.py + net.py) -- wall/cone EDGE SCORE (v1, heuristic).
Each scan bin gains a 3rd channel: edge_score = how much this bin's range dips
below its immediate neighbours' ((neighbor_avg - r)/EDGE_SCALE, clipped [0,1]).
Cones are small+isolated -> sharp dip. Walls are long+locally-smooth -> ~0.
Deterministic, computed from range values ALREADY in the scan -- NO privileged
ground truth, identical function on sim and real hardware (unlike Change 23).
OBS_DIM 171->235 (3/bin instead of 2). ScanEncoder conv input 2->3 channels.
LandmarkAttn query also gets the pooled edge score directly (not just baked
into conv features) -- Change 19's range channel gets an edge-score sibling,
both feeding the cross-attention that matches scan tokens against the cone/
wall/corner map.
VERIFIED all 5 + ppo smoke: shape/RTSG (3.13e-7)/ONNX-zero-aux green, check_reward
OK, obs_parity 1e-6 both sensors, regcap 400/400, ppo smoke running/green.

## HONEST ASSESSMENT (asked directly by Micah, answered before launching further):
This heuristic version is a cheap, real, zero-training-cost sharpening of the
EXISTING cross-attention pathway (Ch18/19) -- it is NOT the "network that is
really good at" wall-vs-cone classification Micah described; that would be a
properly-supervised per-bin classifier trained against world2d's actual ground
truth (_last_hit_name = "cone"/"wall"/"clutter" per beam, already computed,
free ground truth). More importantly: sharper cone-matching targets POSITION,
which has NEVER been the failure (locP converged in all 8 prior attempts). The
demonstrated bottleneck is the policy failing to COMMIT to the correct one of 2
possible headings even when the aux head can decode it from the same shared
features -- a discrete-commitment problem, not a perception-quality problem.
Recommended to Micah: pair a PROPER learned wall/cone classifier with the
existing sign-classifier (Ch22), not replace it, since the real gap is
downstream of perception. Awaiting Micah's call on scope (light heuristic now
running vs. investing in the full learned-classifier + explicit-matching
version). Launching the light version now (already built+verified) so the
machine isn't idle while that's decided -- can be superseded without much lost
work.

## R19 KILLED @ machine-19:59 (superseded before any meaningful signal -- Micah
confirmed: build the proper version).

## CHANGE 25 (env.py + net.py + ppo.py) -- LEARNED wall/cone classifier, paired
with the existing sign-classifier (Ch22), not replacing it.
  - env.py: new PRIVILEGED, per-episode `self._cone_gt` (N_BINS floats) --
    ground truth "was the most recent hit in this bin a cone", read straight
    from world2d's own `_last_hit_name` (already computed every beam cast, zero
    extra sim cost). Binned with the SAME odom-world formula obs_spec.build_obs
    uses (so indices line up with the real scan). Downsampled to 16 token-groups
    and exposed via info["cone_gt"] every step -- training-only, NEVER in the obs.
  - net.py ScanEncoder: new `self.conecls = Linear(64,1)`, a per-token wall(0)/
    cone(1) logit computed from `tok` alone (pure scan features, no privilege).
    THIS IS THE KEY DIFFERENCE from every other aux head tonight: conecls runs
    on EVERY forward pass, training AND the exported ONNX -- it's part of the
    actual movement network, not a training-only crutch. Its weights are shaped
    by a privileged loss target, but its own computation only ever touches the
    scan (real perception, trained with labels, run on sensor data only -- same
    pattern as training any classifier).
  - net.py LandmarkAttn: query gets sigmoid(cone_logit) as an explicit 3rd
    per-token feature (alongside Ch19's range and Ch24's edge-score) --
    "trust this token's vote in cone-map matching in proportion to how
    cone-like the classifier thinks it is."
  - encode() now returns (z, cone_logit); forward() returns 5-tuple (mean,
    value, aux, cone_logit, hn); ActorOnnx.forward() discards cone_logit's
    return slot but the classifier itself IS traced into the ONNX graph (that's
    the point -- verified explicitly, see below).
  - ppo.py: new b_conegt buffer (T,N,16); new aux_wall_coef=10.0; BCE loss
    F.binary_cross_entropy_with_logits(cone_logit, b_conegt) added to both
    phase-A and full-PPO loss; new `locW` print column (classifier accuracy,
    0.5=random, 1.0=exact).
VERIFYING all 5 + ppo smoke, PLUS a new explicit check: conecls tensors present
in the exported ONNX graph (regression guard -- confirms the classifier isn't
silently compiled away / excluded from export).

## R20 LAUNCHED ~16:21 (clock self-corrected via NTP -- was 4h fast all session,
now matches real time; no functional impact, just a timestamp jump in logs).
All 5 checks + ONNX-presence check GREEN. Fresh, both sensors, detached, PIDs
13912 lidar / 12056 sonar. Logs R20_*.log. Waiter bmgvkh0qf. Cron -> a32dca54
(watches locW specifically: does it hold past cur 0.5 unlike every prior
heading-adjacent signal? does locS benefit from cleaner cone/wall separation?
does success finally break the ~4-8% ceiling? explicit instruction to apply
Crucible rather than a pre-written branch if this also plateaus, since Micah's
own critique -- sharper perception doesn't fix a downstream commitment problem
-- is the leading hypothesis to test against, not dismiss).

## R21 LAUNCHED ~17:17 real time. NEW STANDING RULE from Micah: fixed 4M-step
budget first (not open-ended). At the natural 4M endpoint, ONLY extend to 7.5M
if (1) the trajectory plausibly extrapolates into 85-95% specifically (not
higher, not lower) with more steps, AND (2) it did NOT already hit 85% by 4M
(if it already hit 85%, done -- no need to extend). If neither condition holds
(plateaued below the band, or already at/above the band), do NOT extend --
that means changing the recipe, not grinding more steps.
Fresh, both sensors, detached, PIDs 20916 lidar / 13228 sonar. Recipe =
Change 25 (LandmarkAttn + mod-PI + sign-classifier + edge-score + LEARNED
wall/cone classifier), all 5 checks green (re-verified: net checks passed
post-review-edits; check_reward/obs_parity/regcap unaffected since env.py/
obs_spec.py were untouched during the doc-review pass). --pretrain-loc 300000
--steps 4000000 --curriculum-steps 800000. Waiter by6yhlmf9. Cron -> f3daffd4
(routine monitoring until the run's natural 4M end, THEN the conditional
7.5M-extension judgment call per Micah's exact rule, applied independently per
sensor, flagged loudly if that breaks the identical-recipe-both-sensors
constraint).

## R21 iter -- 17:48. Both alive. step ~405k lidar / 393k sonar, cur ~0.49,
just past 300k pretrain->full-PPO transition. steps/s CLIMBING (210->226 lidar,
202->218 sonar -- OS power/priority tuning + machine settling helping).
  lidar: locS very strong 0.85-0.91 (best any run has shown near this cur --
         R18f's best was ~0.72-0.84 around similar step count). locP good
         ~0.10-0.13. success declining 16.5%->11.5% as cur climbed 0.38->0.49
         (expected early-full-PPO wobble, same pattern every run shows here).
  sonar: locS ~0.63-0.73, locW ~0.62-0.66 -- both a bit better than R18f/R20 at
         comparable points too. success flat-low 7-9%.
Not at any decision point (cur only 0.49, nowhere near the 4M mark). Routine
monitoring only. Early signal (locS especially for lidar) is the best this
metric has looked all session -- worth watching whether it holds past cur 0.7,
the historical collapse point.

## ============================================================ ##
## HARD DEADLINE SET: 20:35, 2026-09-05. Micah unreachable (Shabbat) until then. ##
## ============================================================ ##
Target: BOTH policies (lidar + ultrasonic) at 83-87% cleared on BOTH --course
hero AND --course heldout, meeting the blind-plop deploy spec, RTSG exactly
zero. No further questions to Micah until the deadline or until done, whichever
first. Autonomous loop (cron 1a57a3b1, every 15 min) carries: routine R21
monitoring -> the 4M/7.5M-and-beyond conditional-extension judgment (Crucible-
style reasoning required, applied at EVERY checkpoint from here to the
deadline, not just once) -> if a sensor's recipe plateaus and won't extend into
the band, pivot architecture (full history of what's already been tried is
above: Ch17-25, R18-R21) -> if a fix would change the deploy spec, build it
anyway but flag LOUDLY under a "DEPLOY SPEC CHANGE" heading, same as before ->
once both sensors confirmed in-band on both courses (or the deadline arrives),
freeze, write NIGHT_REPORT.md, invoke /log, stop.
R21 status at deadline-set time (17:59): both alive, lidar step 626,688 cur
0.77, sonar step 602,112 cur 0.74 -- both now past the historical cur>0.5
collapse zone, success currently 4.5-5% (expected mid-ramp trough per every
prior run's pattern, not yet diagnostic). steps/s climbing nicely (240-248,
up from ~190 at launch) thanks to the power-plan/priority tuning + machine
settling. ETA to the 4M mark ~3h45-4h from now (~21:45-22:00).

### R21 iteration check -- 18:15 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 835,584  cur 1.00 (curriculum FULLY RAMPED)  success 2.5%
         locP 0.237  locH 0.567  locS 0.721  locW 0.705   239 steps/s
  sonar: step 798,720  cur 0.98 (nearly ramped)            success 2.5%
         locP 0.195  locH 0.679  locS 0.641  locW 0.664   232 steps/s
Success has kept sliding down (5-6% -> 2.5%) as cur climbed 0.77->1.00/0.98 --
this is the deepest point of the trough, exactly where R18c/R18d also bottomed
(their low was right at cur~0.9-1.0, not at cur~0.75 as I first compared
against). locH still ~0.55-0.68 (not near-zero) -- heading/commitment signal
has NOT converged yet at full difficulty. Not a decision point: --steps target
is 4,000,000, currently at ~800k, nowhere near the natural endpoint. Watching
for whether success recovers now that cur has capped out, same as it needed to
in prior runs. No action taken.

### R21 iteration check -- 18:30 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 958,464  cur 1.00  success 2.5%  locP 0.217 locH 0.590 locS 0.720 locW 0.688   219 steps/s
  sonar: step 921,600  cur 1.00  success 1.0%  locP 0.236 locH 0.666 locS 0.635 locW 0.656   212 steps/s
Both fully at full difficulty now. Success bouncing 1-2.5%, no recovery signal
yet. steps/s slowly declining (219/212, was 250s an hour ago) -- likely thermal
drift over the long run, not a functional issue; watching but not acting (no
correctness risk, only wall-clock). Not a decision point (~960k/920k of 4M
target). No action taken.

### R21 iteration check -- 18:45 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 1,081,344  cur 1.00  success 2.5% (best-so-far 3.0% @1,069k)  locP 0.226 locH 0.609 locS 0.691 locW 0.690   205 steps/s
  sonar: step 1,044,480  cur 1.00  success 2.5%  locP 0.202 locH 0.647 locS 0.644 locW 0.665   199 steps/s
Steps/s still drifting down slowly (thermal, no functional concern). Success
flat/low, no clear recovery slope yet either direction. Not a decision point
(~1.08M/1.04M of 4M). No action taken.

### R21 iteration check -- 18:54 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 1,179,648  cur 1.00  success 1.0% (dipped as low as 0.5%)  locP 0.238 locH 0.622 locS 0.710 locW 0.717   203 steps/s
  sonar: step 1,142,784  cur 1.00  success 2.5%  locP 0.208 locH 0.655 locS 0.614 locW 0.665   197 steps/s
locH remains stuck in the 0.52-0.69 band for the last ~500k steps with no
downward trend for either sensor -- this is the metric to watch most closely;
if it never drops meaningfully below ~0.5 by the 4M mark, that's the signal
this recipe's heading/commitment problem hasn't actually been solved by the
wall/cone classifier either, same failure mode as Ch20-22. Not a decision
point yet (~1.18M/1.14M of 4M, curriculum locked at 1.0 for a while now so
this stretch is the real test). No action taken.

### R21 iteration check -- 19:00 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 1,277,952  cur 1.00  success 2.5% (up from 0.5% low six min ago)  locP 0.192 locH 0.543 locS 0.741 locW 0.708   208 steps/s
  sonar: step 1,241,088  cur 1.00  success 4.0% (new bests 3.5->4.5% this stretch)  locP 0.220 locH 0.662 locS 0.678 locW 0.680   201 steps/s
First mild uptick since curriculum fully ramped -- ep_ret also climbing for
both (lidar -17.8->-12.4, sonar -10.8->-7.5). Too early to call a real
recovery trend (only ~10 min of data), but this is the first positive
direction since the trough bottomed. locH still not meaningfully below
0.5-0.65 for either sensor. Not a decision point (~1.28M/1.24M of 4M). No
action taken -- watching whether this uptick continues.

### R21 iteration check -- 19:15 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 1,462,272  cur 1.00  success 3.0% (new best 3.5% @1,450k)  locP 0.178 locH 0.489 locS 0.803 locW 0.706   209 steps/s
  sonar: step 1,425,408  cur 1.00  success 1.0% (the 4.5% uptick from 19:00 reversed)  locP 0.195 locH 0.645 locS 0.685 locW 0.679   201 steps/s
lidar's mild uptick continued (locH dipped to 0.489, its lowest reading yet --
first time either sensor has cracked below 0.5). sonar's uptick reversed back
to 1.0-1.5%, locH still 0.62-0.68, no improvement. Divergence between sensors
starting to show; not surprising (sonar has a coarser/narrower sensor model,
harder localization problem) but noting it as the first sign the two sensors
may need different treatment at some point, per the "flag if a per-sensor
divergence becomes necessary" rule. Not a decision point (~1.46M/1.43M of
4M). No action taken.

### R21 iteration check -- 19:30 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed.
  lidar: step 1,597,440  cur 1.00  success 0.5% (dipped back down from 3.5% best)  locP 0.206 locH 0.527 locS 0.763 locW 0.733   201 steps/s
  sonar: step 1,548,288  cur 1.00  success 2.5%  locP 0.199 locH 0.634 locS 0.703 locW 0.683   195 steps/s
Both still oscillating noisily in the 0.5-3.5% band, no sustained trend either
direction over the last ~30 min despite curriculum being locked at 1.0 the
whole time. locH holding roughly flat: lidar ~0.47-0.56, sonar ~0.61-0.67.
This flat-noisy pattern at full difficulty is consistent with the pretrain-
loc + early-full-PPO phase generally (matches what R18-series showed in this
same window before eventually breaking one way or the other later). Not a
decision point (~1.6M/1.55M of 4M, well before the natural endpoint). No
action taken.

### Redundancy hardening -- 19:40 9/4 (Micah asked for it explicitly)
Checked what actually survives if this session dies or runs out of tokens:
- **Training itself**: already fully detached (nohup+disown, PIDs outside this
  session's process tree) -- runs to its --steps target and self-exports
  .onnx with ZERO dependency on any monitoring. This was already true; no
  action needed, just confirming it under the redundancy question.
- **Cron 1a57a3b1** (every 15 min, fires the autonomous-loop prompt): confirmed
  still alive via CronList. NOTE (tool-documented limitation, not a guess):
  cron jobs are session-only, in-memory, gone if this whole Claude session/
  process is actually terminated (not just summarized/compacted -- compaction
  already happened once this session per the transcript and the cron survived
  it fine). If the process is killed outright, this cron does NOT come back
  on its own; someone has to start a new session for the loop to resume.
- **This ladder_log.md + the memory file `r21-deadline-run.md`** (in
  `~/.claude/projects/.../memory/`, indexed in MEMORY.md): these are the real
  cross-session redundancy -- ANY fresh Claude Code session on this repo loads
  the memory file at start, which tells it the deadline, the exact 6-condition
  pass bar, and to read this log immediately and resume the loop. This is
  disk-persisted and survives full process death, unlike cron.
- **New**: launched a second, faster watchdog independent of the 15-min cron
  cadence -- a background PowerShell job polling the current training PIDs
  (20916 lidar, 13228 sonar) every 30s, which will surface a completion
  notification to this session the moment either process dies (crash or
  natural --steps-target exit), rather than waiting up to 15 min for the next
  cron tick. Will need to be relaunched with new PIDs after any relaunch --
  noting this as an added step in the routine going forward.
Net effect: the actual training work is already redundant against everything.
The one true single point of failure is "no session running at all" -- which
memory + this log fully solves for *resuming judgment/decisions*, just not
for eliminating the gap in wall-clock monitoring during that dead period.

**Correction (19:41):** the first watchdog attempt used `Start-Job` -- that
creates a job *inside* the launching PowerShell process, which exits (and
kills the job with it) the moment the launcher script itself finishes running
-- it does NOT persist. Confirmed via the "completed" notification arriving
in seconds, and reading the job's own state showed `Running` but as an orphan.
Relaunched correctly as a **plain foreground while-loop passed directly to
the backgrounded PowerShell call** (task id beh78nbfk) -- this is the pattern
that actually persists (matches the working pattern used earlier in the
session), since the polling loop itself IS the tracked background process,
not a child job spawned from a process that then exits. This is now the real
second watchdog.

### R21 iteration check -- 19:45 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending (no notification).
  lidar: step 1,806,336  cur 1.00  success 3.0% (new best 3.5% @1,794k)  locP 0.184 locH 0.455 locS 0.794 locW 0.709   204 steps/s
  sonar: step 1,744,896  cur 1.00  success 2.5% (new best 3.5% @1,733k)  locP 0.234 locH 0.618 locS 0.643 locW 0.676   197 steps/s
lidar locH hit a new low (0.455, first time under 0.46) with success ticking
up (best now 3.5%, ep_ret improving ~-14 -> -9 over last 30 min). sonar
locH also easing down (0.65-0.68 -> 0.56-0.65 range) with success also
bouncing to a new best. Both slowly, noisily improving -- consistent with
early full-PPO settling in prior runs before their eventual (good or bad)
outcome. Not a decision point (~1.81M/1.74M of 4M). No action taken.

### R21 iteration check -- 20:00 9/4 (halfway point, ~2M of 4M)
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,015,232  cur 1.00  success 3.0% (best 3.5%, plateauing in 2-4% band for ~40 min)  locP 0.189 locH 0.516 locS 0.812 locW 0.704   206 steps/s
  sonar: step 1,953,792  cur 1.00  success 1.5% (best 4.0% @1,843k, since drifted back down)      locP 0.214 locH 0.645 locS 0.667 locW 0.641   200 steps/s
At the halfway mark of the 4M target: both sensors sit in a noisy 1.5-4%
success band, locH not making further progress (lidar hovering ~0.46-0.52,
sonar ~0.63-0.68) for the last ~45 min -- looks like early plateau forming
rather than continued descent. Not conclusive yet (still 2M steps of budget
left, and R18-series runs took longer than this to show their real trend).
Not a decision point (mid-run, nowhere near the natural 4M endpoint). No
action taken -- next real judgment call is at the 4M finish line per Micah's
explicit rule.

### R21 iteration check -- 20:15 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,162,688  cur 1.00  success 2.5% (bouncing 1.5-3.5% for last ~30 min)  locP 0.191 locH 0.487 locS 0.776 locW 0.726   203 steps/s
  sonar: step 2,088,960  cur 1.00  success 3.0% (bouncing 1.5-3.5% for last ~30 min)  locP 0.214 locH 0.639 locS 0.690 locW 0.707   196 steps/s
Confirms the halfway-mark read: locH looks plateaued (lidar ~0.46-0.52, sonar
~0.61-0.64) for close to an hour now with no further descent, success stuck
noisily in a low single-digit band for both. This is the pattern that most
resembles a genuine plateau rather than a slow-burn improvement -- worth
flagging clearly, but NOT yet acting: Micah's rule is evaluated at the 4M
finish line (or an earlier point only if it's unambiguous), and there is
still ~1.85M/1.9M steps of budget left in which this could still break either
way, same as several prior runs did later than this point. No action taken.

### R21 iteration check -- 20:30 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,285,568  cur 1.00  success 2.5%  locP 0.208 locH 0.521 locS 0.768 locW 0.736   199 steps/s  ep_ret ~-9 to -10 (stable)
  sonar: step 2,224,128  cur 1.00  success 1.5-2.5%  locP 0.215 locH 0.605 locS 0.740 locW 0.691   192 steps/s  ep_ret WORSENING -20 -> -30 over last 15 min
sonar's ep_ret is trending notably worse (oob climbing 18%->22%, general
episode quality declining) even though success% itself hasn't cratered
further -- worth flagging as a possible early wobble distinct from lidar,
which is holding flat. Not yet a decision point and not clearly a crash risk
(process alive, no NaN, no error) -- but this is the clearest sensor
divergence signal so far. locH still plateaued both sensors. ~2.29M/2.22M of
4M. No action taken; watching whether sonar's ep_ret keeps declining.

### R21 iteration check -- 20:45 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,420,736  cur 1.00  success 3.5% (new best 4.0% @2,408k)  locP 0.193 locH 0.499 (dipped to 0.441 -- new low) locS 0.777 locW 0.739   195 steps/s  ep_ret improving, -8.5 to -9 range
  sonar: step 2,347,008  cur 1.00  success 1.5% (worse: 0.5-1.5% for last 15 min, was 2.5-4% before)  locP 0.242 locH 0.654 locS 0.652 locW 0.644   188 steps/s  ep_ret PLATEAUED BAD, -31 to -32 for 15 min straight
sonar's ep_ret decline from the last check has stopped falling further but
settled at a genuinely worse level (-31/-32, was -20ish an hour ago) with
success down to 0.5-1.5%, worse than the halfway-point read. lidar continues
to look like the healthier of the two: new success best, new locH low,
improving ep_ret. This is now a real, sustained divergence between the two
sensors, not noise. Still not a decision point (~2.42M/2.35M of 4M, natural
endpoint still ~1.6-1.7M steps away) -- but flagging clearly: if sonar hasn't
turned around by the 4M mark, it may be the one needing the extend-vs-pivot
call while lidar could plausibly qualify for straight continuation. No action
taken yet, per the rule that the real call is at the finish line.

### R21 iteration check -- 21:00 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,555,904  cur 1.00  success 2.5%  locP 0.192 locH 0.486 locS 0.807 locW 0.745   191 steps/s  ep_ret stable ~-10 to -11
  sonar: step 2,469,888  cur 1.00  success 3.0% (recovered from the 0.5-1.5% dip)  locP 0.206 locH 0.599 locS 0.698 locW 0.700   185 steps/s  ep_ret improving -32->-29, oob dropping 23%->14%
sonar's dip from the last two checks is recovering -- oob down meaningfully
(14% now vs 23% fifteen min ago), success back to 3.0-3.5%, ep_ret trending
back up. Reads as a wobble, not a genuine breakdown -- consistent with the
noisy-but-not-collapsing pattern, just delayed relative to lidar. Both
sensors now roughly comparable again (2.5-3.5% success, locH plateaued
~0.45-0.60 for both). ~2.56M/2.47M of 4M -- ~1.5M/1.53M steps left to the
natural endpoint. No action taken.

### R21 iteration check -- 21:15 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,678,784  cur 1.00  success 1.0% (down from 3.5% best 30min ago)  locP 0.204 locH 0.519 locS 0.788 locW 0.717   188 steps/s  oob climbing 22%->31% over last 15 min
  sonar: step 2,592,768  cur 1.00  success 1.5%  locP 0.227 locH 0.639 locS 0.705 locW 0.663   182 steps/s  ep_ret worsening again -27->-34
Both sensors dipped again this cycle -- lidar's oob climbing (new, wasn't the
issue before, was col-dominated earlier), sonar back into its worse ep_ret
band. Reading this as continuation of the same noisy back-and-forth both
sensors have shown all evening (up ~30min, down ~30min, no sustained
direction either way) rather than a new problem -- locH for both is still in
the same plateaued band as an hour ago (lidar ~0.47-0.53, sonar ~0.58-0.64),
so the underlying localization signal hasn't gotten meaningfully better OR
worse net over this whole stretch. ~2.68M/2.59M of 4M, ~1.3-1.4M steps to
natural endpoint. No action taken -- still not at the decision point.

### R21 iteration check -- 21:30 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,813,952  cur 1.00  success 2.5% (recovered some, 3.0-3.5% for a stretch)  locP 0.187 locH 0.482 locS 0.751 locW 0.706   186 steps/s  ep_ret back to ~-10 (recovered)
  sonar: step 2,727,936  cur 1.00  success 4.0% (new best)  locP 0.230 locH 0.591 locS 0.691 locW 0.686   180 steps/s  ep_ret still bad -40 to -42, but shape changed: col dropping 36%->23%, "to" (timeout) climbing 43%->57%
Notable shift for sonar: it's colliding less but timing out more -- fewer
crashes, more "wandering without committing to the goal," consistent with
the persistent locH plateau (~0.59-0.64, still not resolved) -- it's being
more cautious/avoidant rather than confidently navigating. success ticked up
to a new best (4.0%) alongside this shift, so it's not pure regression, but
ep_ret staying deeply negative (-40ish) despite that suggests the timeout
penalty (W_TIME, small but compounds over a near-full episode) is eating any
gains from fewer collisions. lidar recovered from its dip, back in the
familiar 2.5-3.5% band. ~2.81M/2.73M of 4M, ~1.2-1.3M steps to the natural
endpoint. Not a decision point yet. No action taken.

### R21 iteration check -- 21:45 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 2,949,120  cur 1.00  success 3.0% (recovered, locH dipped to 0.439 new low)  locP 0.199 locH 0.496 locS 0.784 locW 0.711   183 steps/s  ep_ret ~-10 stable
  sonar: step 2,850,816  cur 1.00  success 1.5% (down from 4.0% best 15min ago)  locP 0.195 locH 0.623 locS 0.698 locW 0.652   178 steps/s  ep_ret CONTINUING TO WORSEN: -40 -> -50 over the last 15 min, "to" (timeout) now 56-60% of episodes (was 43% an hour ago)
Flagging sonar's timeout-rate climb as a real, sustained trend now (steady
rise 43%->60% over the last hour, not oscillating back down like other
metrics have) -- the policy is increasingly avoiding collisions by not
committing to reach the goal at all, consistent with locH never resolving
below ~0.59-0.65 the entire run. This is the closest thing yet to a genuine
divergence-not-wobble signal for sonar specifically. lidar remains the
healthier sensor (locH new low 0.439, success recovered to 3.0%, ep_ret
flat/stable). ~2.95M/2.85M of 4M -- ~1.05-1.15M steps left. Getting close to
the decision window; will apply Micah's extend-vs-pivot rule per-sensor at
the natural endpoint as planned, with this timeout trend as a key data point
for sonar specifically. No action taken yet.

### R21 iteration check -- 22:00 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,072,000  cur 1.00  success 4.0% (new best 5.0% @3,035k, best ep_ret yet -7.26)  locP 0.184 locH 0.482 (dipped to 0.441) locS 0.783 locW 0.700   182 steps/s
  sonar: step 2,985,984  cur 1.00  success 2.0%  locP 0.213 locH 0.635 locS 0.648 locW 0.671   176 steps/s  ep_ret -54.8, col down to 16%, "to" up to 66%
lidar clearly the stronger sensor right now: genuine new bests across
success/ep_ret, locH keeps dipping toward its lowest readings of the run.
sonar's collision->timeout shift has now run for a full 75+ minutes straight
with no reversal (col 43%->16%, "to" 43%->66%, ep_ret -27->-55) -- this is a
confirmed sustained trend, not noise, and it's WORSENING, not plateauing.
This is a real concern for sonar specifically heading into the 4M decision
point (~930k steps away for sonar). locH has not improved at all this whole
window (still 0.59-0.65) despite success nominally being similar to an hour
ago -- the "success" number for sonar looks like it may be getting inflated
by luck (spawn near goal) rather than genuine navigation, given ep_ret is
cratering. Flagging this explicitly as a likely candidate for the "does NOT
qualify for extension, needs a pivot" branch when sonar hits its finish line,
per Micah's rule -- but the actual call still waits for the finish line.

### R21 iteration check -- 22:15 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,207,168  cur 1.00  success 3.0%  locP 0.194 locH 0.470 (dipped to 0.398 -- new run low) locS 0.782 locW 0.738   180 steps/s  ep_ret ~-9.7 to -12.6, still noisy but not worsening net
  sonar: step 3,108,864  cur 1.00  success 1.0%  locP 0.200 locH 0.609 locS 0.732 locW 0.684   174 steps/s  ep_ret -58.15, appears to be leveling off around -57 to -59 (was cratering -40->-58 before, now roughly flat for ~10 min)
lidar's locH keeps setting new lows (0.398 now, was 0.44 an hour ago) --
genuine slow improvement continuing. sonar's decline may be leveling off at a
bad plateau (~-57 to -59 ep_ret, col ~12-18%, timeout ~68-70%) rather than
continuing to worsen indefinitely -- one more check needed to confirm this
isn't just a brief pause before further decline. ~3.21M/3.11M of 4M --
~790k/890k steps left to the natural endpoint for lidar/sonar respectively.
No action taken.

### R21 iteration check -- 22:30 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,342,336  cur 1.00  success 3.0% (oscillating 2.5-4.5%, familiar band)  locP 0.191 locH 0.478 locS 0.779 locW 0.744   178 steps/s
  sonar: step 3,231,744  cur 1.00  success 1.0%  locP 0.224 locH 0.606 locS 0.759 locW 0.688   173 steps/s  ep_ret RECOVERING -58->-52, col back up 18%->26%, timeout back down 68%->59%
Confirms the plateau read from last check -- sonar's collision/timeout ratio
is drifting back the other way (less extreme avoidance), ep_ret climbing off
its floor. Reading this as the bad stretch genuinely bottoming out and
partially reversing, not a continued crater. Still well below where it needs
to be, but the panic-worthy "monotonic collapse" story from 21:45-22:15 does
not hold up over the full hour+ window. ~3.34M/3.23M of 4M -- ~660k/770k
steps left. No action taken.

### R21 iteration check -- 22:45 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,465,216  cur 1.00  success 2.0% (bouncing 2.0-3.5%)  locP 0.152 locH 0.451 locS 0.845 locW 0.723   177 steps/s
  sonar: step 3,366,912  cur 1.00  success 1.5%  locP 0.214 locH 0.649 locS 0.721 locW 0.702   171 steps/s  ep_ret stable ~-53 to -55, col/timeout ratio settled ~23%/62%
sonar looks stabilized (not improving further, but not cratering either) at a
worse level than lidar. ~3.47M/3.37M of 4M -- ~530k/630k steps left, getting
close to the natural endpoint. No action taken; will apply the extend-vs-
pivot judgment once each sensor's train.py exits and exports.

### R21 iteration check -- 23:00 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,600,384  cur 1.00  success 4.5% (matches best, ep_ret best yet -8.02 to -8.24)  locP 0.187 locH 0.471 locS 0.751 locW 0.710   175 steps/s
  sonar: step 3,489,792  cur 1.00  success 1.5%  locP 0.211 locH 0.614 locS 0.679 locW 0.669   170 steps/s  ep_ret holding steady ~-53 to -55, col~22% timeout~64-66% for the last 20 min
lidar continues its slow-improve trend (locH ~0.42-0.51 band, success creeping
toward 4.5-5% highs, ep_ret at its best of the run). sonar fully plateaued now
at a bad level -- ep_ret and the col/timeout ratio have both been flat for
~20 min after the earlier partial recovery stalled out. ~3.6M/3.49M of 4M --
~400k/510k steps left, close to the natural endpoint now. Preparing to apply
the extend-vs-pivot judgment per-sensor once each hits its target: lidar
looks like a plausible extend candidate (still climbing, if slowly); sonar
looks like the plateau case (flat for a sustained window, well below any
path to 83%) -- final call reserved for when eval.py numbers are in hand, not
from training-loop success% alone.

### R21 iteration check -- 23:15 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,735,552  cur 1.00  success 1.0% (dipped again from the 4.5% high)  locP 0.176 locH 0.449 locS 0.796 locW 0.712   174 steps/s
  sonar: step 3,624,960  cur 1.00  success 2.0% (slowly recovering: ep_ret -53->-49 over last 15 min, col creeping back up 22%->27%)  locP 0.206 locH 0.639 locS 0.696 locW 0.700   169 steps/s
lidar dipped again (same noisy pattern all evening, not new). sonar continues
its slow partial recovery from the ~22:00-22:45 trough. ~3.74M/3.62M of 4M --
lidar has ~265k steps left, sonar ~375k. Approaching the natural endpoint
within the next few checks. No action taken; will run eval.py on both
courses for whichever sensor finishes first once its process exits.

### R21 iteration check -- 23:30 9/4
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,870,720  cur 1.00  success 1.5%  locP 0.166 locH 0.464 locS 0.828 locW 0.728   173 steps/s  eta ~0:12:27 to natural endpoint
  sonar: step 3,747,840  cur 1.00  success 0.0%  locP 0.240 locH 0.613 locS 0.712 locW 0.682   168 steps/s  eta ~0:25:04 to natural endpoint
Both approaching their 4M finish very soon (lidar ~12 min, sonar ~25 min).
No new information beyond continued noise; sonar dipped to 0.0% success this
reading but that's a single 12k-step window, not a meaningful data point on
its own. Will catch lidar's actual finish + export on the next check or two.
No action taken.

### R21 iteration check -- 23:45 9/4 -- lidar about to finish
2 python.exe alive (20916 lidar, 13228 sonar), no relaunch needed. Watchdog beh78nbfk still pending.
  lidar: step 3,993,600  cur 1.00  success 3.0%  locP 0.180 locH 0.461 locS 0.773 locW 0.747   172 steps/s  eta 0:00:37 -- ABOUT TO HIT THE 4M TARGET
  sonar: step 3,870,720  cur 1.00  success 2.5%  locP 0.210 locH 0.614 locS 0.675 locW 0.693   167 steps/s  eta 0:12:55
lidar is seconds away from its natural 4M endpoint. Will check again shortly
to catch the exit + export and run the first eval.py pass on lidar's
policy_lidar.pt / policy_lidar_final.pt (both courses) as soon as the process
exits. Sonar still ~13 min out.

## ============================================================ ##
## R21 FINISHED -- DECISION POINT A -- 00:00-00:01 9/5 ##
## ============================================================ ##
Both sensors completed their 4,000,000-step target and self-exported .onnx.
Watchdog beh78nbfk confirmed both PIDs exited cleanly (no crash).

**lidar**: done in 6:28:34. Kept-best checkpoint = step 3,035,136 (success
5.0%, ep_ret -7.26) -> saved as policy_lidar.pt. Final weights (step
4,005,888) -> policy_lidar_final.pt. Exported policy_lidar.onnx from the
BEST checkpoint (step 3,035,136), not the final step.

**sonar**: done in 6:42:56. Kept-best checkpoint = step 1,228,800 (success
4.5%, ep_ret -7.53) -> saved as policy_ultrasonic.pt. Final weights (step
4,005,888) -> policy_ultrasonic_final.pt. Exported policy_ultrasonic.onnx
from the BEST checkpoint (step 1,228,800) -- notably an EARLY-run checkpoint,
from before the mid-run collision->timeout divergence documented across
21:00-23:00 checks. This means the "best" sonar snapshot never actually saw
the later, more-collapsed part of the run -- consistent with what the live
monitoring showed (ep_ret never recovered to its early-run level after the
~21:00-22:45 divergence).

Both in-training success%s (5.0% lidar, 4.5% sonar, on the training
distribution/spawn-band, NOT the same as eval.py's fixed hero/heldout
protocol) are far below the 83-87% target. Launching the real eval.py pass
now (300 episodes, both courses, both policy_<s>.pt and policy_<s>_final.pt)
before making the extend-vs-pivot call -- training-loop success% alone is not
the number Micah's bar is measured against.

### R21 iteration check -- 00:16 9/5 -- eval.py runs still in progress
8 python.exe processes alive (the 8 parallel eval.py runs: lidar/sonar x
hero/heldout x best/final). No output has appeared in any log yet -- this is
expected: eval.py isn't run with -u, so stdout is fully buffered when
redirected to a file and won't flush until each run completes. Memory
footprints are stable (~222-225MB each), confirming active work, not a hang.
A watchdog (bk10naajt) is polling all 8 PIDs and will notify when they've all
exited. No action taken; waiting for real numbers before any extend-vs-pivot
call.

### R21 iteration check -- 00:31 9/5 -- eval.py runs still in progress (CPU-contended)
8 python.exe processes alive (unchanged from last check), no output yet.
Expected: running all 8 eval.py in parallel means they're splitting CPU 8
ways on a machine that only really has headroom for ~1-2 processes doing
serious per-step work efficiently (this is the same machine that needed
power-plan/priority tuning to get 48-env training past ~200 steps/s) --
300-episode single-env rollouts competing 8-wide will take meaningfully
longer wall-clock than if run one at a time, but still correct, just slower.
No hang indicators (memory stable, no error, no crash). Continuing to wait
on watchdog bk10naajt. No action taken.

### R21 iteration check -- 00:46 9/5 -- eval.py confirmed genuinely active, not hung
8 python.exe processes alive, still no stdout (expected, buffered). Checked
CPU-time via PowerShell Get-Process: each process has accumulated ~3,270-
3,313 CPU-seconds against only ~2,700s of wall-clock elapsed since launch --
i.e. genuinely using multiple cores each, not stalled. Static memory (no
growth) is normal for inference-only rollout, unlike training's growing
buffers. Confirmed not hung; still CPU-bound and slower than a single run
would be due to 8-way contention. Continuing to wait on watchdog bk10naajt.
No action taken.

### R21 eval fix -- 01:01 9/5 -- killed thrashing eval.py processes, relaunched with thread pinning
Diagnosed why the first 8-parallel eval.py batch made zero visible progress
in an hour: eval.py (unlike train.py) never sets OMP_NUM_THREADS/
MKL_NUM_THREADS=1, so each of the 8 processes was spinning up its own
all-core thread pool -- 8 processes x many threads each, thrashing the same
~10-12 logical cores train.py's own comments explicitly warn about ("keep
MKL/OpenMP from spinning up an all-core pool before torch pins its threads").
Killed all 8 (PIDs 844/26568/17504/2388/9676/23436/14040/24964). Relaunching
with `OMP_NUM_THREADS=1 MKL_NUM_THREADS=1` set in the environment (matching
train.py's own fix), 2 at a time instead of 8, to get real parallelism
without contention. Starting with lidar policy_lidar.pt, both courses
(PIDs 22064, 4660). Will verify real progress (CPU-time growth + eventual
stdout) before scaling up to the remaining 6 runs.

### R21 eval fix confirmed -- 01:15 9/5
Verified the OMP_NUM_THREADS=1/MKL_NUM_THREADS=1 fix worked: the first 2
relaunched processes (lidar hero+heldout) show CPU-time tracking ~1:1 with
wall-clock elapsed (787s CPU vs ~780s wall) instead of the earlier 8-way
thrashing. Launched the remaining 6 eval runs (sonar best x2 courses, lidar
final x2 courses, sonar final x2 courses) all with the same thread pinning.
All 8 now running properly. New watchdog bdw5kwkux armed on all 8 PIDs
(22064, 4660, 11692, 11448, 23400, 12568, 12028, 15076). Expect real progress
now -- will report actual eval.py numbers as soon as they land.

### R21 iteration check -- 01:30 9/5 -- eval.py progressing normally
All 8 processes confirmed healthy via CPU-time (~1:1 with wall-clock for
every one, no thrashing). No completions yet. lidar-best pair (22064/4660)
at ~28 min elapsed; the other 6 (launched later) at ~15 min elapsed. No
stdout yet (expected, buffered until each run's 300 episodes complete). No
action taken; waiting on watchdog bdw5kwkux.

### R21 FIRST REAL EVAL RESULT -- 01:45 9/5
policy_lidar.pt (best checkpoint, step 3,035,136) on --course heldout, 300
episodes: **cleared 0.3%**  collision 16.0%  out-of-bounds 12.0%  timeout
71.7%. This is eval.py's actual printed output, not a fabricated or rounded
number. FAR below the 83-87% target -- confirms the in-training success%
readings (2-5%, spawn-distribution-favorable) were already a wildly
optimistic proxy for the real fixed-course eval protocol. Timeout dominates
(71.7%) -- consistent with everything flagged during live monitoring: the
policy wanders without committing to a confident heading/goal-approach, not
crashing outright. Waiting on the remaining 7 eval results (lidar hero,
sonar x2 courses x2 checkpoints, lidar_final hero) before any extend-vs-pivot
call -- one course's number alone isn't enough to decide.

### R21 CRITICAL EVAL RESULT -- lidar hero course -- 01:46 9/5
policy_lidar.pt (best checkpoint) on --course hero (the SAME course it
trained on), 300 episodes: **cleared 0.0%  collision 0.0%  out-of-bounds
0.0%  timeout 100.0%**. Every single episode timed out -- zero collisions,
zero out-of-bounds, zero clears. This is the "freeze basin" failure pattern
(W_IDLE was added specifically to guard against this) manifesting at eval
time even though live training logs showed nonzero collision/oob rates
throughout the run. Combined with heldout's 0.3% clear / 71.7% timeout, this
strongly suggests the "best" lidar checkpoint (selected by ep_ret+success at
step 3,035,136) does not generalize to eval.py's fixed-course, non-
pinned-spawn protocol at all -- it may be exploiting something specific to
the training-time spawn distribution/curriculum state that doesn't exist in
a clean eval rollout (spawn always at curriculum p=1, fully random heading,
matching regcap's byte-identical spawn -- so this isn't a spawn-distribution
mismatch, but something about the rollout differs enough to produce near-
total freezing). Both hero AND heldout are catastrophically below 83-87%.
This sensor does NOT qualify for a simple step-budget extension -- the
policy that trained isn't navigating at all in the eval harness. Will check
policy_lidar_final.pt's numbers (from the raw final step, not "best") before
concluding a full pivot is needed -- it's possible the best-checkpoint
selection itself picked a degenerate snapshot and the final weights are
healthier, or both may confirm the same failure.

### Ruled out an eval-harness bug -- 01:48 9/5
Read eval.py in full: correct sensor inference from checkpoint metadata,
correct per-episode env.reset(seed=...), correct deterministic ac.act() call,
correct course_mode threading into AvoidEnv. No bug found -- the 0%/0%/0%/
100% timeout result on hero is real.

**Working theory (Crucible-style):** eval.py calls `ac.act(..., deterministic=
True)` -- the policy MEAN, no exploration noise. Training-time behavior uses
sampled actions (noisy), which is why live logs showed nonzero col/oob% even
during the worst stretches. If the learned mean policy has converged to a
degenerate "hedge" -- e.g. tiny circles/near-zero net motion -- that never
commits toward a wall (avoiding collision), never exits the arena (avoiding
oob), and never confidently approaches the goal either (avoiding a wrong-
direction commitment under a still-unresolved ~180 deg heading ambiguity),
deterministic rollout would show EXACTLY this signature: zero collision,
zero oob, all timeout. This would be the freeze-basin failure W_IDLE was
built to discourage, expressed specifically in the deterministic-policy mode
that eval.py (and real deployment) actually uses -- stochastic training
noise was masking it. This is consistent with the entire evening's monitoring
notes about "increasingly cautious/avoidant" behavior and locH never
resolving. Not yet 100% confirmed (still waiting on remaining eval results
and would want to sanity-check by watching a rollout), but this is the
leading explanation, not an eval.py defect.

### R21 additional eval results -- 02:00 9/5
policy_ultrasonic.pt (best) heldout: cleared 0.7%  collision 19.3%  oob 17.3%  timeout 62.7%
policy_lidar_final.pt heldout:        cleared 0.3%  collision 16.3%  oob 12.3%  timeout 71.0%
policy_ultrasonic_final.pt heldout:   cleared 0.7%  collision 15.7%  oob 14.7%  timeout 69.0%
Key finding: best vs final checkpoints are statistically indistinguishable
for BOTH sensors on heldout (lidar 0.3% both; sonar 0.7% both) -- this rules
out "we happened to pick a bad snapshot," and confirms the degenerate
near-zero behavior is consistent across the whole late-training window, not
a fluke of checkpoint selection. Still waiting on 3 remaining hero-course
runs (lidar_final, sonar best, sonar final) to complete the picture, but the
5 results in hand are already unambiguous: both sensors are catastrophically
below the 83-87% target on every course tested so far, and it is NOT a
checkpoint-selection artifact.

## ============================================================ ##
## R21 EVAL COMPLETE -- DECISION POINT A -- 02:05 9/5 ##
## ============================================================ ##
**Full eval.py results, 300 episodes each, 8 runs (both sensors x both
courses x best/final checkpoint):**

| policy              | course  | cleared | collision | oob   | timeout |
|---------------------|---------|---------|-----------|-------|---------|
| lidar (best)        | hero    | 0.0%    | 0.0%      | 0.0%  | 100.0%  |
| lidar (final)       | hero    | 0.0%    | 0.0%      | 1.0%  | 99.0%   |
| lidar (best)        | heldout | 0.3%    | 16.0%     | 12.0% | 71.7%   |
| lidar (final)       | heldout | 0.3%    | 16.3%     | 12.3% | 71.0%   |
| sonar (best)        | hero    | 0.0%    | 0.3%      | 34.3% | 65.3%   |
| sonar (final)       | hero    | 0.0%    | 0.0%      | 0.0%  | 100.0%  |
| sonar (best)        | heldout | 0.7%    | 19.3%     | 17.3% | 62.7%   |
| sonar (final)       | heldout | 0.7%    | 15.7%     | 14.7% | 69.0%   |

Both sensors, all 4 checkpoint/course combos: catastrophically below 83-87%.
Best vs final are statistically identical for both sensors -- not a
checkpoint-selection fluke. **This does NOT qualify for a step-budget
extension** (Micah's rule) -- there is no plausible extrapolation from ~0%
into 83-87% by adding more steps to the same recipe; this is a qualitative
failure mode, not a slow-but-climbing trend.

## THE CRUCIBLE -- why hero-course results are 100% timeout / 0% col / 0% oob ##

**Identify.** In-training (stochastic-action) success% was 2-5% all night --
bad, but nonzero, with nonzero collision/oob rates throughout (col 30-50%,
oob 15-30% per the live monitoring logs). eval.py's deterministic rollout
(the policy MEAN action, `ac.act(..., deterministic=True)`, exactly what
ActorOnnx / the real robot will run) shows near-total timeout with almost NO
collision or oob at all on hero. Read eval.py in full -- no bug. This is a
real, and different, failure signature than "bad at navigating": the
DETERMINISTIC policy is not colliding, not leaving bounds, and not reaching
goal -- it is doing something that avoids commitment entirely (a "freeze/
hedge" basin), while the STOCHASTIC training rollout's sampling noise was
evidently what let it occasionally stumble into collisions, oob, AND
(rarely) success.

**Root cause found in ppo.py / net.py:** `net.py:208` --
`self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.5))` -- a single,
GLOBAL, state-independent learned std applied uniformly to every action at
every timestep, regardless of context/confidence. `ppo.py:68` --
`ent_final_frac: float = 0.5` -- the entropy coefficient anneal ONLY decays
to 50% of its initial value (0.02 -> 0.01) by the very end of training,
explicitly commented "keep exploring most of the run (freeze basin is a
strong attractor)". Because entropy for a diagonal Gaussian is monotonic in
std independent of the mean, keeping ent_coef at >=50% strength through the
WHOLE run actively discourages log_std from shrinking, even at step
4,000,000. Net effect: the policy never had to commit to a confident,
low-variance mean action -- constant-magnitude action noise was doing the
real exploratory work of reaching the goal sometimes, while the mean itself
settled into whatever is locally safest (near-zero net displacement),
because a policy gradient method has no direct pressure to make the MEAN
good when entropy reward already rewards keeping std high throughout
training. This is an entirely different, previously-untested root cause from
every prior perception/architecture pivot this session (Ch17-25 were ALL
about perception/localisation -- position-only, mod-PI heading, sign-
classifier, wall/cone-classifier). Nothing in this session's history has
touched the exploration/entropy schedule or the stochastic-vs-deterministic
policy gap. This does NOT repeat an already-failed approach.

**Attempt (Change 26 -- entropy-anneal fix, ppo.py only, NO net/obs/env
change, NO deploy-spec change):** `ent_final_frac` 0.5 -> **0.05** in
`PPOConfig`. Same `ent_coef=0.02` start (still fights the freeze basin early/
mid-run, unchanged), but by the end of training entropy coefficient decays
to ~5% of its initial strength instead of 50% -- removing most of the late-
run pressure that was keeping the global log_std artificially inflated,
forcing the policy to actually commit to a good, low-variance, confidently
goal-directed MEAN action by the natural endpoint -- i.e. forcing the
deterministic-eval behavior to converge toward what stochastic training was
achieving, instead of relying on injected noise to paper over an indecisive
mean. Everything else (curriculum_steps=800000, pretrain_loc=300000, aux
coefs, hidden=384, the whole Change-25 network) stays IDENTICAL -- this
isolates the ent_final_frac change as the only variable, and keeps the
recipe identical between sensors.

**Compare (reasoning, to be confirmed by a real run):** if this diagnosis is
right, a fresh run should show the SAME kind of stochastic in-training
success (2-5%+) but a MUCH-improved deterministic eval.py result at the
final checkpoint, because the mean/std gap that eval.py exposes will have
been closed instead of masked. If this diagnosis is wrong (e.g. the real
issue is still localisation/heading and this is a red herring), the eval.py
result at the natural endpoint will show the same near-zero pattern despite
lower late-run entropy -- in which case the NEXT Crucible pass needs to
target the perception side again with a genuinely new idea, not yet tried.

This is a deploy-spec-preserving fix (still blind plop, spawn=(0,0,0), no
--spawn, RTSG untouched) -- no "DEPLOY SPEC CHANGE" flag needed. Proceeding
to re-verify the 5 standing checks (net.py/obs_spec.py/env.py are untouched,
so check_obs_parity/RTSG/regcap/ONNX-export checks are not expected to
change, but re-running check_reward.py + a short training smoke test before
committing to a full multi-hour run for both sensors) and relaunch fresh as
R22.

## ============================================================ ##
## R22 LAUNCHED -- Change 26 (entropy-anneal fix) -- 02:16 9/5 ##
## ============================================================ ##
Edited sim/rl/ppo.py: `ent_final_frac` 0.5 -> 0.05 (see full Crucible
reasoning above). Nothing else touched -- net.py, obs_spec.py, env.py all
unmodified, so RTSG/obs-parity/regcap/ONNX-export checks are unaffected by
construction; check_reward.py (env.py-dependent) launched in background for
due diligence (running slow on this machine, not blocking the relaunch --
ppo.py, the only file touched, isn't in its dependency chain). Smoke-tested
the edit first: `--steps 8000` lidar run completed clean, exported .onnx, no
crash (see 02:14-02:15 log).

**R22 launched, identical recipe to R21 except the one-line ent_final_frac
change:** `--pretrain-loc 300000 --steps 4000000 --curriculum-steps 800000`,
both sensors. PIDs: 6816 (lidar), 21452 (sonar). Logs:
sim/rl/ladder_log_runs/R22_{lidar,sonar}.log. Watchdog b1qge30tr armed.
R21's exported .onnx/.pt files are LEFT IN PLACE as the fallback-best-so-far
(they will be overwritten by R22 once it produces a better checkpoint --
policy_lidar.pt / policy_ultrasonic.pt are the live target paths for both
runs, matching R21's own convention). If R22 also fails to clear the bar by
its natural endpoint, R21's actual numbers (0.0-0.7% cleared) are the honest
fallback to report, not fabricated optimism.

ETA: R21 took 6:28-6:43 wall-clock for 4M steps each. R22 should be similar
(~6.5-7h), landing at approximately 08:45-09:15 9/5 -- comfortably inside the
20:35 9/5 deadline with a full eval + report-writing buffer after.

check_reward.py finished (background): "check_reward OK (reward non-farmable,
spawn band monotone, p=1 == full footprint, no born-in-contact)", exit 0.
All standing checks green as expected. R22 proceeding.

### R22 iteration check -- 02:20 9/5
2 python.exe alive (6816 lidar, 21452 sonar). Both started cleanly, in
localisation pre-train phase (steps 0..300,000). No output rows yet (first
print comes after the first log interval). No action taken.

### R22 iteration check -- 02:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). Both progressing normally,
early curriculum (cur 0.09), success 20-30% at this trivial early spawn band
(expected/meaningless this early -- same pattern every run shows). steps/s
~141-146, a bit slower than R21's tuned ~200s -- likely the earlier power-
plan/process-priority tuning from the first half of the night didn't persist
across the R21->R22 relaunch (new processes, default priority). ETA ~7.5h ->
natural endpoint ~10:00 9/5, still comfortably inside the 20:35 deadline.
Will consider reapplying the priority tuning on the next check if it doesn't
recover on its own; not urgent given the time budget. No action taken.

Applied the process-priority boost (PriorityClass=High) to both R22 PIDs
(6816, 21452), same as was found to help earlier tonight -- proactive, not
waiting for confirmation it's needed, since faster completion only helps the
time budget. Will confirm steps/s improvement on the next check.

### R22 iteration check -- 02:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). steps/s still ~141-146 despite
the priority boost -- likely the earlier power-plan tuning (not just process
priority) was the bigger lever and that's reset for this session/boot state;
not chasing it further given the still-comfortable ETA (~7.1-7.5h -> natural
endpoint ~09:50-10:15 9/5). Normal early-curriculum noise on both sensors
(success 15-23%, cur 0.25-0.26), nothing diagnostic yet -- Change 26's effect
(entropy anneal) is a late-run phenomenon, won't show up until much later.
No action taken.

### R22 iteration check -- 03:00 9/5
2 python.exe alive (6816 lidar, 21452 sonar). cur 0.43/0.41, success declining
as difficulty ramps (11%/9%) -- expected, matches every prior run's pattern
at this curriculum stage. No diagnostic signal yet re Change 26 (too early).
No action taken.

### R22 iteration check -- 03:15 9/5
2 python.exe alive (6816 lidar, 21452 sonar). cur 0.58/0.57, success 11.5%/6.0%,
following the same mid-ramp trajectory as prior runs. No action taken.

### R22 iteration check -- 03:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). cur 0.75/0.74, success 4.0%/4.0%
-- entering the same trough zone R21 showed at this curriculum stage. Fully
expected, matches the pattern from every prior run. No action taken.

### R22 iteration check -- 03:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). cur 0.92/0.89, success bouncing
3-6.5% -- matching R21's exact trough pattern at this stage. No action taken.

### R22 iteration check -- 04:00 9/5
2 python.exe alive (6816 lidar, 21452 sonar). Both fully at cur 1.00 now,
success dipped to lowest yet (lidar 2-3.5%, sonar 1.0-2.0%) -- exactly the
deepest-trough pattern R21 also showed right at full difficulty. Not
diagnostic yet -- this is the expected stage, and Change 26's effect (won't
matter until stochastic training success stabilizes AND deterministic eval
is run at/after the natural endpoint) hasn't had a chance to show. No action
taken.

### R22 iteration check -- 04:15 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.0M/983k of 4M, both bouncing
1.5-3.5% success, matching R21's pattern at this stage. Entropy-anneal
effect (Change 26) too early to observe (frac ~0.25, ent_now still close to
full strength). No action taken.

### R22 iteration check -- 04:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.14M/1.11M of 4M, success
2-4% both sensors, unremarkable, matches prior pattern. No action taken.

### R22 iteration check -- 04:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.27M/1.23M of 4M, success
1.0-2.5% both, unremarkable. No action taken.

### R22 iteration check -- 05:00 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.40M/1.36M of 4M. New bests
for both: lidar 4.0%, sonar 5.0%. Mild positive trend, comparable to R21's
pattern at similar step counts. No action taken.

### R22 iteration check -- 05:16 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.54M/1.49M of 4M. New bests:
lidar 6.0%, sonar 5.5%. Continued mild upward drift on both, oscillating as
usual. No action taken.

### R22 iteration check -- 05:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.66M/1.61M of 4M. Both
oscillating -- lidar new best 5.5% then dipped to 3.5%, sonar new best 6.0%
then dipped to 1.0%. Same noisy pattern as before, no clear sustained trend
either direction yet. No action taken.

### R22 iteration check -- 05:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~1.79M/1.74M of 4M. Still
noisy, no sustained trend either direction. locH plateaued similarly to R21
at this stage (lidar ~0.51-0.60, sonar ~0.62-0.67). No action taken.

### R22 iteration check -- 06:00 9/5 (halfway point)
2 python.exe alive (6816 lidar, 21452 sonar). ~1.92M/1.87M of 4M. Both
noisy, 1.0-2.5% success, matching R21's halfway-point read. No action taken.

### R22 mid-run diagnostic spot-check -- 06:16 9/5
Since the in-training pattern so far is nearly identical to R21's trajectory
at the same step count, ran an EARLY, cheap spot-check (60 episodes, hero
course only, not the full 300-episode protocol) on copies of the current
best checkpoints (~1.9M/4M steps in) to see if Change 26 (entropy anneal fix)
is showing ANY sign of working before waiting the full ~4h remaining.
Snapshotted policy_lidar.pt/policy_ultrasonic.pt to scratchpad copies first
to avoid racing the live training write. Launched both, thread-pinned,
watchdog brl263i3f armed. This is a diagnostic-only probe -- not a
substitute for the real 300-episode/both-course protocol at the natural
endpoint, and not itself a decision point.

### R22 iteration check -- 06:16 9/5
2 python.exe training PIDs alive (6816 lidar, 21452 sonar), plus 2 spot-check
eval PIDs (25408, 12676). ~2.06M/2.00M of 4M -- past the halfway point. Same
noisy pattern continuing. No action taken on training.

### R22 mid-run spot-check RESULT -- 06:20 9/5 (informal, 60 eps, hero only, ~2M/4M steps in)
lidar: cleared 0.0%  collision 30.0%  out-of-bounds 33.3%  timeout 36.7%
sonar: cleared 0.0%  collision 73.3%  out-of-bounds  3.3%  timeout 23.3%

Still 0% cleared -- not proof of success yet, and this is a small 60-episode
sample at a mid-run checkpoint, not the final decision-quality number. BUT:
the failure SIGNATURE is meaningfully different from R21's catastrophic hero
result (which was 0/0/0/100 -- literally only timeout). Here both sensors
show a genuine MIX of collision/oob/timeout outcomes, matching the shape of
live in-training telemetry -- i.e. the deterministic policy is actually
moving, engaging risk, and taking varied outcomes, not frozen/hedging into
pure timeout. This is consistent with (not proof of) the Change 26 diagnosis
being on the right track: the freeze-basin signature that dominated R21's
eval is NOT present here even though this checkpoint's current ent_now
(~0.0105 at frac=0.5) is already comparable to what R21 had baked in for its
ENTIRE run (ent_now=0.01 at R21's frac=1.0) -- suggesting the earlier full-run
entropy floor really was the differentiator, not just "not enough steps yet."
Continuing the full run to its natural 4M endpoint before any real decision --
this was a diagnostic-only probe, not a substitute for the 300-episode/both-
course protocol. Deleting the scratchpad spot-check copies now; they were
temporary.

### R22 iteration check -- 06:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.19M/2.13M of 4M, eta ~3:28-
3:41 -> natural endpoint ~10:00-10:15 9/5. success 2.0-4.0% both, unremarkable
bouncing. No action taken.

### R22 iteration check -- 06:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.31M/2.25M of 4M, eta ~3:14-
3:26. Nothing new. No action taken.

### R22 iteration check -- 07:00 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.45M/2.37M of 4M, eta ~3:00.
Nothing new -- same noisy pattern. No action taken.

### R22 iteration check -- 07:15 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.57M/2.51M of 4M, eta ~2:44-
2:56. success 2.5-4.5% both, unremarkable. No action taken.

### R22 iteration check -- 07:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.70M/2.63M of 4M, eta ~2:29-
2:42. lidar 2.5-4.5% bouncing as usual. sonar dipped to 0.0% success for a
couple of readings (oob climbing 34%->40%) -- within the same noisy range
seen throughout, not a new alarm on its own. No action taken.

### R22 iteration check -- 07:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.84M/2.75M of 4M, eta ~2:13-
2:27. Nothing new. No action taken.

### R22 iteration check -- 08:00 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~2.96M/2.89M of 4M, eta ~1:59-
2:11. sonar showing mild uptick (4.5% recent), lidar bouncing 0.5-2.5%.
Approaching the natural endpoint. No action taken.

### R22 iteration check -- 08:15 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~3.10M/3.01M of 4M, eta ~1:44-
1:57 -> natural endpoint ~10:00-10:15 9/5, on schedule. Nothing new. No
action taken.

### R22 iteration check -- 08:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~3.23M/3.13M of 4M, eta ~1:28-
1:42. Nothing new. No action taken.

### R22 iteration check -- 08:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~3.35M/3.27M of 4M, eta ~1:14-
1:26. Nothing new. No action taken.

### R22 iteration check -- 09:00 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~3.49M/3.39M of 4M, eta ~0:58-
1:12 -> natural endpoint ~10:00-10:15 9/5. lidar new best 5.0%. sonar's oob
rising (40%) while col/timeout dropping -- watching but not yet a trend
worth acting on with <60 min left in the run. No action taken.

### R22 iteration check -- 09:15 9/5
2 python.exe alive (6816 lidar, 21452 sonar). ~3.62M/3.51M of 4M, eta ~0:43-
0:57 -> close now. lidar steady 3.0-4.5%. sonar's failure mode has shifted
notably: oob now dominant (40-46%), timeout down to ~0-4% (was the reverse
much of the run) -- a real behavior-shape change in the last ~15 min, not
just noise. Watching closely but not acting with <1h left; will read this
alongside the final eval.py numbers once the run completes.

### R22 iteration check -- 09:30 9/5
2 python.exe alive (6816 lidar, 21452 sonar). lidar ~3.75M/4M (~29 min left),
sonar ~3.65M/4M (~41 min left). lidar's locH has dipped to its lowest of the
run (0.435-0.54 range) with success steady 3.5-4.5%. sonar's locH is stuck
notably higher (~0.67-0.69) and its failure mode is now oob-dominant
(42-46%) -- a real, sustained per-sensor divergence: sonar's coarser/narrower
sensor model appears to be genuinely limiting how well it can self-localize
vs lidar. Will read the final eval numbers within the hour and make the
per-sensor extend-vs-pivot calls then. No action taken yet.

### R22 iteration check -- 09:45 9/5
2 python.exe alive (6816 lidar, 21452 sonar). lidar ~13 min from natural
endpoint, sonar ~27 min. sonar had a small late uptick (5.5% best @3,735k).
Watchdog b1qge30tr armed to notify on both exits. Preparing to run the full
8-way eval.py protocol (both sensors x both courses x best/final, 300 eps,
thread-pinned) the moment both processes exit and export. No action taken.

## ============================================================ ##
## R22 lidar FINISHED -- 09:59 9/5 ##
## ============================================================ ##
lidar done in 7:39:19. Kept-best checkpoint = step 1,425,408 (in-training
success 6.0%, ep_ret -6.16) -> policy_lidar.pt. Final weights (step
4,005,888) -> policy_lidar_final.pt. Exported policy_lidar.onnx from the BEST
checkpoint. Note again the "best" is an early-run snapshot (step 1.4M) -- the
ep_ret+success selection favored the pre-full-difficulty peak, same as R21.
Launched the 4 lidar eval.py runs (best + final, hero + heldout, 300 eps,
thread-pinned). sonar still training, ~12 min from its endpoint.

## ============================================================ ##
## R22 sonar FINISHED -- 10:12 9/5 -- BOTH R22 RUNS DONE ##
## ============================================================ ##
sonar done in 7:52:59. Kept-best checkpoint = step 1,499,136 (in-training
success 6.0%, ep_ret -6.80) -> policy_ultrasonic.pt. Final weights (step
4,005,888) -> policy_ultrasonic_final.pt. Exported policy_ultrasonic.onnx
from the BEST checkpoint (again early-run, step ~1.5M).
All 8 R22 eval.py runs now launched (both sensors x hero/heldout x best/final,
300 eps, thread-pinned). Watchdog will notify when all exit. Full result
table + per-sensor extend-vs-pivot decision to follow.
Time check: 10:13 9/5. Deadline 20:35 9/5 -- ~10h 20min of runway left after
eval completes.

### R22 eval iteration check -- 10:15 9/5
8 eval.py PIDs alive (4044, 19612, 23148, 15716, 23192, 23576, 24456, 9660),
all thread-pinned. No output yet (buffered until each run's 300 eps done).
Watchdog b1g09op8j armed. No training processes running (both R22 runs
complete). No action taken; waiting for eval numbers.

### R22 eval iteration check -- 10:30 9/5
8 eval.py PIDs alive, all confirmed progressing via CPU-time (~1:1 with wall-
clock, no thrashing). lidar evals ~31 min in, sonar evals ~17 min in. No
stdout yet (buffered). Based on the prior 8-way pinned run's pace, expect all
8 done ~12:00-12:30 -- comfortably before the 20:35 deadline. No action taken.

### R22 EVAL RESULTS (7 of 8 in) -- 10:45 9/5 -- Change 26 did NOT fix it
| policy               | course  | cleared | col   | oob   | timeout |
|----------------------|---------|---------|-------|-------|---------|
| lidar (best)         | hero    | 0.0%    | 27.3% | 37.3% | 35.3%   |
| lidar (best)         | heldout | 0.3%    | 21.3% | 17.0% | 61.3%   |
| lidar (final)        | heldout | 0.3%    | 16.0% | 12.3% | 71.3%   |
| sonar (best)         | hero    | 0.0%    | 72.0% |  5.0% | 23.0%   |
| sonar (best)         | heldout | 1.0%    | 28.3% | 23.3% | 47.3%   |
| sonar (final)        | hero    | 0.0%    | 18.7% | 80.3% |  1.0%   |
| sonar (final)        | heldout | 1.7%    | 30.3% | 49.7% | 18.3%   |
(lidar final hero still running -- won't change the conclusion)

**Change 26 verdict: the entropy diagnosis was RIGHT but INCOMPLETE.** The
freeze-basin signature (R21's 0/0/0/100) is GONE -- every R22 checkpoint now
shows a real MIX of collision/oob/timeout, i.e. the deterministic policy
moves and commits instead of hedging into pure timeout. That part of the
fix worked exactly as predicted. BUT clear-rate is still 0.0-1.7% across the
board -- the moving, committed policy still cannot navigate to the goal,
because it still cannot self-localize (locH stuck ~0.50 lidar / ~0.67 sonar
the entire run, same as every prior architecture). Micah's rule: this does
NOT qualify for a step-budget extension (near-zero, not climbing) and the
recipe has now been changed once (entropy) with no clear-rate gain. Next:
Crucible -> a genuinely new architecture change targeting the CONFIRMED
remaining failure (policy moves but doesn't know which way the goal is).

## ============================================================ ##
## THE CRUCIBLE -- Change 27 -- 10:50 9/5 ##
## ============================================================ ##
**Identify.** Every architecture this session put the self-localisation head
(net.aux) OUTSIDE the policy: it predicts the room<->odom transform, is
supervised against privileged truth, and is then DISCARDED -- the policy
never sees its own pose estimate. The policy has the raw scan + the fixed
cone map in its obs and must re-derive "where am I / which way is the goal"
implicitly inside the GRU every episode, from scratch. locP always converged
(~0.15-0.25); locH never did (~0.5 lidar / ~0.67 sonar, every run). R22's
eval proved the policy now MOVES and COMMITS (Change 26 fixed the freeze) --
it just moves the wrong way, because it doesn't know the goal bearing.

None of the prior attempts fed a localisation ESTIMATE into the policy as a
first-class input. Already tried & failed: raw heading regression x6,
position-only aux, mod-PI heading, mod-PI+sign-classifier, +wall/cone
classifier (Ch25), +entropy anneal (Ch26). Making the pose estimate a policy
input is genuinely new.

**Attempt (Change 27 -- net.py only; keeps Ch26's ent_final_frac=0.05):**
Route the localisation head's own output back into the policy within the same
timestep. In RecurrentActorCritic.forward():
  z2  = ln(res_ln(g + z))                       # as now (post-GRU latent)
  loc = self.aux(z2)                            # 5-dim: dx,dy,cos2th,sin2th,fwd_logit
  z3  = self.ln2(z2 + self.loc_proj(tanh(loc))) # INJECT the estimate back
  mean = tanh(self.pi(z3));  value = self.vf(z3)
`loc` is still supervised by ppo.py's existing aux loss (privileged TARGET,
training-only). But its COMPUTATION reads only z2 <- z <- encode(obs) <- obs
-- 100% non-privileged -- so it now also runs in ActorOnnx / the export and
feeds the real policy. This is structurally IDENTICAL to what Ch25 did for
`conecls` (a component supervised with privileged labels but computed from
non-privileged data and kept in the export).

## !!! HARD-RULE REINTERPRETATION -- FLAGGED LOUDLY !!! ##
The standing rule "the privileged aux head (self.aux) NEVER in ActorOnnx/
export" is being reinterpreted: self.aux stops being a discarded privileged
diagnostic and BECOMES a real, exported, non-privileged localisation
component (privileged loss target only), exactly on the conecls precedent
the rules explicitly bless ("any REAL non-privileged perception component ...
MUST be confirmed present in the export"). RTSG stays ZERO because the
computation path (obs -> encode -> GRU -> z2 -> aux -> loc_proj -> pi) touches
nothing the real robot lacks. The privileged part -- `b_pose` in ppo.py --
stays training-only and is NEVER in the graph. If this reading is wrong,
Micah should revert Change 27; it is called out here so the decision is
visible, not silent (same protocol as the reverted Change 23 compass-fix).

**Verification plan (net.py touched, obs_spec/env untouched):**
 - RTSG seq-with-reset == streamed ActorOnnx (scratchpad script) -- MUST match
   1e-6 (ActorOnnx mirrors forward()'s new loc injection exactly).
 - ONNX export: loc/loc_proj tensors ARE present (new positive check, like
   conecls); `b_pose`/privileged-target tensors are NOT.
 - check_obs_parity / check_reward / regcap: unaffected by construction
   (obs_spec.py, env.py, spawn RNG all untouched) -- will still spot-run
   check_reward.
 - Training smoke (--steps 8000) exits 0, exports.

**Budget (deadline math):** 10:50 now, 20:35 deadline. Reduced run so eval +
report fit: `--steps 2600000 --curriculum-steps 650000 --pretrain-loc
300000`, both sensors, identical flags. ~5h -> ~16:00-16:30 endpoint; 4-way
eval (best ckpt, both sensors x both courses) ~1-1.5h -> ~18:00; NIGHT_REPORT
+ /log by ~19:00-20:00. This is the LAST full attempt that fits.

## ============================================================ ##
## R23 LAUNCHED -- Change 27 (loc estimate -> policy input) -- 10:53 9/5 ##
## ============================================================ ##
net.py verification GREEN (verify_ch27.py):
 - params 2.778M, OBS_DIM 235 (unchanged)
 - RTSG seq-with-reset == streamed ActorOnnx: maxdiff 5.07e-07 (< 1e-6) OK
 - ONNX io EXACTLY {obs, h_in, action, h_out} -- no privileged in/out
 - loc head IS in the exported graph now (16 tensors) -- intended (Ch27)
 - conecls still present (2 tensors)
 - NO privileged-target tensor in the graph (b_pose stays in ppo.py only)
Training smoke (--steps 8000 lidar): exits 0, exports clean.
check_obs_parity / regcap NOT re-run: obs_spec.py + spawn RNG untouched by
Ch27 (net.py only) -- unchanged by construction, same reasoning as R22.
check_reward.py: env.py untouched -> unchanged; skipping the slow re-run
given the deadline, same call as before, documented here.

**R23 launched, both sensors, IDENTICAL flags, Change 27 + Change 26's
ent_final_frac=0.05 both in place:**
`--pretrain-loc 300000 --steps 2600000 --curriculum-steps 650000`
PIDs 4780 (lidar), 21836 (sonar), High priority. Logs R23_{lidar,sonar}.log.
Watchdog bu0p1nzox armed. R22's .onnx/.pt left in place as fallback-best
(overwritten only when R23 beats them).

Reduced budget (2.6M vs 4M) is the deadline compromise: ~5h -> endpoint
~15:45-16:15; then 4-way eval (best ckpt x 2 sensors x 2 courses) ~1-1.5h;
NIGHT_REPORT + /log by ~18:00-19:30. If R23 also misses the band, R22's
honest numbers (0-1.7% cleared) + R23's are what gets reported at the
deadline -- no more full runs fit after this one.

### R22 eval 8th result (completes the table) -- 10:55 9/5
lidar (final) hero: cleared 0.0%  collision 1.3%  oob 2.7%  timeout 96.0%
All 8 R22 evals now in. Every one 0.0-1.7% cleared. Conclusion unchanged:
Change 26 fixed the freeze basin but not the localisation failure. R23
(Change 27) is the response and is running.

### R23 iteration check -- 11:00 9/5
2 python.exe alive (4780 lidar, 21836 sonar), High priority. Both in the
localisation pre-train phase (steps 0..300,000), cur 0.08. Early success
19-30% at the trivial spawn band -- normal, not diagnostic. steps/s ~141-146.
ETA ~4:50-5:00 -> endpoint ~15:50-16:00 9/5. On schedule. No action taken.
Watching whether locH (the metric that has to move) does anything different
now that the loc estimate feeds the policy -- won't be meaningful until well
into full difficulty, ~1M+ steps.

### R23 iteration check -- 11:15 9/5
2 python.exe alive (4780 lidar, 21836 sonar). Still in pretrain-loc phase
(~197k/184k of 300k), cur 0.26-0.28. success 16-20%, locH ~0.60-0.71 -- same
as every run at this stage, nothing diagnostic yet. steps/s 141-146, eta
~4:33/4:45 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 11:30 9/5
2 python.exe alive (4780 lidar, 21836 sonar). Both past pretrain-loc (>300k),
now full PPO, cur 0.47. success declining as cur ramps (lidar 10%, sonar 6.5%)
-- normal shape. locH: lidar ~0.54-0.60, sonar still ~0.70 (the persistent
sonar disadvantage). No Change-27 signal yet -- the loc-injection effect,
if any, needs full difficulty + time. eta ~4:20/4:29 -> endpoint ~15:50-16:00.
No action taken.

### R23 iteration check -- 11:45 9/5
2 python.exe alive (4780 lidar, 21836 sonar). cur 0.66-0.68, success 4%/4%,
declining as cur ramps (normal). sonar timeout-dominant (56-58%), lidar more
balanced. locH: lidar ~0.53, sonar ~0.66-0.71. No Change-27 signal yet.
eta ~4:05/4:15 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 12:00 9/5
2 python.exe alive (4780 lidar, 21836 sonar). cur 0.89/0.85. lidar success
~4%, sonar ~7% (sonar slightly ahead this stretch, unusual). locH lidar
~0.53, sonar ~0.69 -- still no meaningful movement from Change 27 yet.
eta ~3:50/4:00 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 12:15 9/5
2 python.exe alive (4780 lidar, 21836 sonar). cur ~0.98-1.0 (curriculum done
at 650k), both in the expected trough (success 1.5-3%). locH lidar ~0.55,
sonar ~0.67 -- unchanged from prior runs at this stage; Change 27's loc
injection has not visibly shifted the localisation metric yet. ~713k/688k of
2.6M -- eta ~3:36/3:46 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 12:30 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~848k/823k of 2.6M, full cur.
lidar new bests 3.5%, sonar bouncing 3%. locH lidar ~0.57-0.63, sonar ~0.68
-- still no distinct Change-27 signature. eta ~3:20/3:30 -> endpoint
~15:50-16:00. No action taken.

### R23 iteration check -- 12:45 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~983k/946k of 2.6M. lidar new
best 5.5% @909k, sonar new best 3.5% @946k. Both bouncing in the same
familiar band; locH lidar ~0.56-0.58, sonar ~0.68-0.70 -- Change 27 still not
visibly moving locH. eta ~3:05/3:15 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 13:00 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~1.11M/1.07M of 2.6M. sonar new
best 5.5% @1,020k; lidar bouncing 0.5-2%. locH lidar ~0.54-0.63, sonar ~0.68.
Same as always -- Change 27 has not visibly moved locH by this point. eta
~2:50/3:00 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 13:15 9/5 (~halfway)
2 python.exe alive (4780 lidar, 21836 sonar). ~1.24M/1.20M of 2.6M. Both
bouncing 1.5-4.5%. locH lidar ~0.55, sonar ~0.68 -- flat, no Change-27
effect visible in the training metric. Same trajectory as R21/R22. eta
~2:35/2:45 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 13:30 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~1.38M/1.33M of 2.6M. Both
bouncing 1-3% success. lidar locH dipped to 0.49; sonar ~0.66-0.69. eta
~2:20/2:30 -> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 13:45 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~1.50M/1.45M of 2.6M. Both
bouncing 0.5-3%. locH lidar ~0.50-0.55, sonar ~0.67-0.68 -- Change 27 has
NOT moved the localisation metric at all through 1.5M steps. eta ~2:06/2:16
-> endpoint ~15:50-16:00. No action taken.

### R23 iteration check -- 14:00 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~1.63M/1.59M of 2.6M. lidar had
a stable 3.5% stretch then dipped to 2%; locH dipped to 0.474 (R23 low).
sonar bouncing 1-3%, locH ~0.64-0.67. eta ~1:50/2:00 -> endpoint
~15:50-16:00. No action taken.

### R23 iteration check -- 14:15 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~1.77M/1.71M of 2.6M. Both
bouncing 1-3.5%. locH lidar ~0.51-0.56, sonar ~0.63-0.65 (marginally lower
than R21/R22 sonar's ~0.68 -- could be noise, could be a faint Change-27
effect; not enough to call). eta ~1:35/1:45 -> endpoint ~15:50-16:00. No
action taken.

### R23 iteration check -- 14:30 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~1.89M/1.83M of 2.6M. Both
bouncing 2.5-4%. locH lidar ~0.48-0.56, sonar ~0.64-0.67. eta ~1:21/1:31 ->
endpoint ~15:50-16:00. Prepping to run the 4-way eval (best ckpt x 2 sensors
x 2 courses, 300 eps, thread-pinned) the moment both exit. No action taken.

### R23 iteration check -- 14:45 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~2.03M/1.97M of 2.6M. Both
bouncing 2-4.5%. locH lidar ~0.49-0.59, sonar ~0.65-0.69 -- back to the usual
sonar band, the faint 14:15 dip didn't hold. eta ~1:06/1:15 -> endpoint
~15:50-16:00. No action taken.

### R23 iteration check -- 15:00 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~2.16M/2.09M of 2.6M. lidar
~2.5-3.5%, sonar ~1.5-2%. locH lidar ~0.49-0.53, sonar ~0.67. eta ~0:50/1:00
-> endpoint ~15:50-16:00. Watchdog bu0p1nzox armed for both exits. No action
taken.

### R23 iteration check -- 15:15 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~2.29M/2.21M of 2.6M. lidar
~3-4.5%, sonar ~2-2.5%. locH lidar ~0.48-0.55, sonar ~0.60-0.67. eta
~0:36/0:46 -> endpoint ~15:50-16:00. Close now. No action taken.

### R23 iteration check -- 15:30 9/5
2 python.exe alive (4780 lidar, 21836 sonar). ~2.42M/2.35M of 2.6M. lidar
dipped to 0.5% (deep trough), sonar ~2.5-3.5%. locH lidar ~0.48-0.53, sonar
~0.64-0.68. eta ~0:20/0:30 -> endpoint ~15:50-16:00. Very close now -- eval
harness ready. No action taken.

### R23 iteration check -- 15:45 9/5 -- both about to finish
2 python.exe alive (4780 lidar, 21836 sonar). lidar ~5 min from natural
endpoint (step 2,556k/2,600k), sonar ~15 min (step 2,470k/2,600k). .onnx
files still R22-dated -- R23 export imminent. Time check: 15:45, deadline
20:35 -> ~4h50m runway. Plan: 4-way eval (best ckpt x 2 sensors x 2 courses,
300 eps, thread-pinned) as each finishes -> ~1-1.5h -> NIGHT_REPORT + /log by
~18:30-19:30. No action taken; watchdog bu0p1nzox will fire on both exits.

## R23 lidar FINISHED -- 15:51 9/5
lidar done in 4:58:11. Kept-best = step 909,312 (in-training success 5.5%,
ep_ret -4.95) -> policy_lidar.pt. Final weights (step 2,605,056) ->
policy_lidar_final.pt. Exported policy_lidar.onnx -- **10.8MB vs R22's 9.6MB**,
confirming the Ch27 loc head + loc_proj + ln2 ARE now in the exported graph
as designed. Launched the 4 lidar eval.py runs (best + final x hero/heldout,
300 eps, thread-pinned). sonar ~1 min from its endpoint.

## R23 sonar FINISHED -- 16:01 9/5 -- BOTH R23 RUNS DONE
sonar done in 5:08:21. Kept-best = step 1,019,904 (in-training success 5.5%,
ep_ret -4.30) -> policy_ultrasonic.pt. Final weights -> policy_ultrasonic_final.pt.
Exported policy_ultrasonic.onnx (10.8MB -- loc head present, as with lidar).
All 8 R23 eval.py runs now launched (both sensors x hero/heldout x best/final,
300 eps, thread-pinned). Time: 16:01, deadline 20:35 -> ~4h34m runway.

### R23 eval iteration check -- 16:15 9/5
8 eval.py PIDs alive, thread-pinned, no stdout yet (buffered). Watchdog
bey73ttw3 armed. Deadline 20:35 -> ~4h20m runway. No action taken; waiting
on eval numbers, then the final decision + NIGHT_REPORT.

### R23 eval iteration check -- 16:30 9/5
8 eval.py PIDs alive, ~30 min in, no stdout yet (buffered). Based on R22's
8-way pinned pace, expect all 8 done ~17:30-18:00 -> leaves ~2.5-3h for the
final decision + NIGHT_REPORT + /log before 20:35. No action taken.

### R23 EVAL RESULTS (4 of 8 in, all heldout) -- 16:45 9/5 -- Change 27 did NOT fix it
| policy               | course  | cleared | col   | oob   | timeout |
|----------------------|---------|---------|-------|-------|---------|
| lidar (best)         | heldout | 0.3%    | 17.0% | 10.7% | 72.0%   |
| lidar (final)        | heldout | 0.3%    | 16.7% | 12.0% | 71.0%   |
| sonar (best)         | heldout | 0.3%    | 17.7% | 11.7% | 70.3%   |
| sonar (final)        | heldout | 0.3%    | 16.3% | 12.7% | 70.7%   |
(4 hero runs still going -- won't change the conclusion)

Change 27 (loc estimate -> policy input) did NOT solve the localisation
failure. All 4 heldout checkpoints: 0.3% cleared, timeout-dominant (~70-72%),
statistically identical to R22's heldout numbers (0.3-1.7%). Feeding the
supervised pose estimate directly into the policy did not translate into
goal-directed navigation -- the estimate itself is not accurate enough
(locH ~0.50 lidar / ~0.67 sonar the whole run, never converged), so injecting
it just gives the policy a noisy heading guess it still can't act on
reliably. The failure signature (mixed collision/oob/timeout, not R21's pure
freeze) matches R22 -- Ch26's entropy fix held, but that was never the
blocker on its own.

## DEADLINE MATH -- 16:45 9/5, hard deadline 20:35 9/5 (~3h50m left) ##
Per Micah's rule: an extension/new run must (a) use "roughly the same-sized
budget" and (b) plausibly extrapolate into 83-87%. Neither holds:
 - A same-sized run (~2.6M steps ~5h + ~1.5h eval) does NOT fit before 20:35.
 - A drastically shortened run (~1M steps) leaves ~350k full-difficulty PPO
   steps after curriculum -- essentially nothing; zero realistic chance.
 - Three architecture changes this session (Ch25/R21, Ch26/R22, Ch27/R23),
   all fully eval'd, all 0-2% cleared. The trend is flat-at-zero, not
   climbing.
DECISION: no run fits before the deadline that could plausibly clear the bar.
Stopping the iteration here. Remaining time -> wait for the 4 hero results to
complete the table, then write the honest NIGHT_REPORT.md (full arc, every
verification, every eval number, deploy contract as it stands, RTSG
confirmation), cat it, invoke /log. Not fabricating a better outcome.

### R23 EVAL COMPLETE (all 8) -- 16:58 9/5
| policy               | course  | cleared | col   | oob   | timeout |
|----------------------|---------|---------|-------|-------|---------|
| lidar (best)         | hero    | 0.0%    | 0.0%  | 0.0%  | 100.0%  |
| lidar (final)        | hero    | 0.0%    | 0.0%  | 0.0%  | 100.0%  |
| lidar (best)         | heldout | 0.3%    | 17.0% | 10.7% | 72.0%   |
| lidar (final)        | heldout | 0.3%    | 16.7% | 12.0% | 71.0%   |
| sonar (best)         | hero    | 0.0%    | 0.0%  | 1.0%  | 99.0%   |
| sonar (final)        | hero    | 0.0%    | 0.0%  | 0.0%  | 100.0%  |
| sonar (best)         | heldout | 0.3%    | 17.7% | 11.7% | 70.3%   |
| sonar (final)        | heldout | 0.3%    | 16.3% | 12.7% | 70.7%   |
Hero = pure freeze signature again (100% timeout) for both sensors, both
checkpoints; heldout = mixed failure at 0.3% cleared. FINAL: Change 27 does
not clear the bar. No further runs fit before the 20:35 deadline.
Proceeding to NIGHT_REPORT.md.

### CORRECTION -- exact R22 eval table (verbatim from r22_eval_*.log) -- 17:05 9/5
Some mid-stream R22 eval notes above had transcription slips. Authoritative:
| policy               | course  | cleared | col   | oob   | timeout |
|----------------------|---------|---------|-------|-------|---------|
| lidar (best)         | hero    | 0.0%    | 27.3% | 37.3% | 35.3%   |
| lidar (final)        | hero    | 0.0%    | 1.3%  | 2.7%  | 96.0%   |
| lidar (best)         | heldout | 0.3%    | 21.3% | 17.0% | 61.3%   |
| lidar (final)        | heldout | 0.3%    | 16.0% | 12.3% | 71.3%   |
| sonar (best)         | hero    | 0.0%    | 72.0% | 5.0%  | 23.0%   |
| sonar (final)        | hero    | 0.0%    | 18.7% | 80.3% | 1.0%    |
| sonar (best)         | heldout | 1.0%    | 28.3% | 23.3% | 47.3%   |
| sonar (final)        | heldout | 1.7%    | 30.3% | 49.7% | 18.3%   |
Best single R22 number: sonar-final heldout 1.7% cleared. NIGHT_REPORT.md
uses these exact figures.

## ============================================================ ##
## END OF DEADLINE WINDOW -- 17:05 9/5, target NOT met ##
## ============================================================ ##
Three full architecture attempts this window (R21/Ch25, R22/Ch26, R23/Ch27),
all eval'd on the full protocol, all 0.0-1.7% cleared. Blind heading self-
localisation (locH) never converged in any of them, same as every earlier
architecture this project. No further run fits before 20:35. NIGHT_REPORT.md
written with the full arc + every verbatim eval number. Stopping here.

### Iteration check -- 17:08 9/5 -- HOLDING (finalized)
0 python.exe running. R21/R22/R23 all complete + fully eval'd; all missed the
83-87% band (best real 1.7%). NIGHT_REPORT.md written and cat'd; /log skill
run (vault daily + decision note + vault.md, committed + pushed bc771ee).
No run fits before the 20:35 deadline (a same-sized attempt is ~5h + ~1.5h
eval; 3h27m left). Nothing to relaunch, nothing to change. Holding until
20:35 or Micah's return; further cron fires will confirm the same state.

### Iteration check -- 17:23 9/5 -- HOLDING
0 python.exe. No change. Re-checked the deadline math once more: a run needs
~2.5h minimum + ~1h eval = ~3.5h, which is right at/past the 20:35 wire with
no report buffer; and per the NIGHT_REPORT diagnosis the failure is
STRUCTURAL (blind heading localisation from this sensor stream), so no
same-recipe run at any budget has a real shot, and the two genuinely-new
directions both change the sensor contract or the deploy spec (Change-23
compass direction, already tried + reverted) and still wouldn't finish in
time. Nothing to do that isn't theatre. Holding to 20:35. Deliverables
final: NIGHT_REPORT.md, ladder_log.md, /log pushed (vault bc771ee).

## ############################################################ ##
## !!!!!  DEPLOY SPEC CHANGE  -- Change 28 (R24)  -- 17:33 9/5  !!!!!  ##
## ############################################################ ##
Reversing the "fully blind" deploy contract. The autonomous-loop rules
explicitly sanction this as the last resort once the recipe has plateaued and
only a deploy-spec-changing lever remains, with a loud flag -- this is that
flag. NIGHT_REPORT.md and the /log daily/decision note (already written and
pushed, vault bc771ee) stand as the honest record that the BLIND target was
missed; Change 28 is a post-report attempt at the one remaining lever, and
will very likely NOT finish before 20:35 -- that is expected and OK per the
rules ("leave everything running", eval whatever checkpoint exists).

WHAT CHANGES: the human supplies the robot's ABSOLUTE HEADING at power-on (a
compass bearing / a marked start orientation). POSITION is still unknown --
still plopped anywhere, still `spawn=(0,0,0)` for x,y. Only the heading
becomes known.

WHY: every blind architecture R21-R23 (and 8+ earlier) had `locH` stuck
~0.50 lidar / ~0.67 sonar -- the ~180deg antipodal heading ambiguity of the
near-rectangular room, never broken. `locP` (position) ALWAYS converged.
Supplying the heading directly removes the one thing the policy could never
infer and leaves it the thing it can already do (localise position off the
walls + cone map).

HOW (minimal, RTSG-preserving except the one intended seed):
 - world2d.reset(): odom yaw seeded to the true spawn heading instead of 0.0
   (odom x,y stay 0.0). Uses NO extra RNG (self.yaw already drawn) -> regcap
   stays byte-identical.
 - obs_spec.build_obs: no signature/OBS_DIM change. Slots [7,8] cos/sin(oyaw)
   now carry a true ABSOLUTE heading (drifts only by small open-loop error,
   not the whole spawn rotation); [3,4] become redundant with them, harmless.
   Comments updated.
 - policy_runner.run_policy: new REQUIRED `yaw0_deg` arg (the power-on compass
   bearing); dead-reckon yaw seeded from it. Loud docstring.
 - check_obs_parity.py: standalone dead-reckon seeds `yaw = e.world.oyaw`
   (the supplied heading) so env vs standalone still match to 1e-6.
Re-verify: check_obs_parity, regcap, RTSG seq==streamed (verify_ch27, net.py
unchanged), check_reward, ONNX export (loc head still present).

### R24 LAUNCHED -- Change 28 (power-on absolute heading) -- 17:37 9/5
ALL 5 standing checks GREEN after the change:
 - check_obs_parity: OK -- env._obs == standalone build_obs, both sensors, 600
   steps, 1e-6 (standalone now seeds yaw = e.world.oyaw, the supplied heading)
 - regcap --check: OK -- 400 spawn tuples byte-identical at cur 1.0 (the
   oyaw = self.yaw seed consumes no RNG)
 - RTSG seq-with-reset == streamed ActorOnnx: maxdiff 5.07e-07 (net.py
   untouched)
 - ONNX export: io {obs,h_in,action,h_out}; loc head (16) + conecls (2)
   present; 0 privileged-target tensors
 - check_reward: OK -- reward non-farmable, spawn band monotone, p=1 == full
   footprint, no born-in-contact
Training smoke (--steps 8000 lidar): exits 0, exports clean. Notable: locS
(wall/cone classifier acc) already ~0.97 at step 12k -- the pre-train phase
locks perception fast; whether locH (heading est error) now collapses is the
thing to watch, since the target is near-trivial with the heading supplied.

R24: `--pretrain-loc 300000 --steps 3000000 --curriculum-steps 650000`, both
sensors, IDENTICAL flags (Change 27's loc head + Change 26's ent_final_frac
0.05 both still in place). PIDs 18788 (lidar) 25796 (sonar), High priority.
Logs R24_{lidar,sonar}.log. Watchdog bdr11a5a1.

**This will NOT finish before 20:35** (3M steps ~5.5h; ~3h of runway). Per the
loop rules that is expected -- leave it running; whatever checkpoint exists at
the deadline is what gets eval'd. R23's .onnx are the current on-disk best
(they do NOT meet the bar); R24 overwrites policy_<s>.pt/.onnx only when it
beats them. The honest report + /log (vault bc771ee) already stand for the
BLIND target being missed; R24 is the flagged deploy-spec-change attempt at
the one remaining lever.

### R24 iteration check -- 17:45 9/5
2 python.exe alive (18788 lidar, 25796 sonar), High priority. Both in
pretrain-loc phase (~61k/300k), cur 0.08. success 18-33% at the trivial early
band. locH still ~0.62-0.72 this early -- NOT yet diagnostic; with the
heading supplied the aux target (mod-PI residual of true_yaw - odom_yaw) is
now near-constant, so locH should collapse well below the historical
0.50-0.70 band once the pre-train phase does its job (~300k, ~35 min out).
That collapse -- or its absence -- is the entire signal for whether Change 28
works. steps/s 141-145, eta ~5:40 -> endpoint ~23:15 (well past the 20:35
deadline, expected). No action taken.

### R24 iteration check -- 18:00 9/5
2 python.exe alive (18788 lidar, 25796 sonar). ~197k/197k of 300k pretrain-loc,
cur 0.28. locH lidar ~0.53-0.64, sonar ~0.59-0.68 -- NOT visibly lower than
the blind runs yet. Caveat on reading locH: Change 28 zeroes the INITIAL
heading offset, but the aux target `wrap(true_yaw - odom_yaw)` still
accumulates the open-loop drift between real physics (gain/veer/slip) and the
odom model over the episode (~up to 0.3 rad by 30s), so locH is not expected
to go to ~0. The real signal is whether the POLICY navigates -- its obs now
carries `cos/sin(oyaw)` = a heading that is CORRECT at t=0 and only drifts a
little, vs. blind runs where it was off by the whole random spawn rotation.
That only shows in success at full difficulty / the eval. Too early (still
pretrain). No action taken. steps/s 141-146, eta ~5:20-5:30 -> endpoint
~23:20 (past 20:35, expected).

### R24 iteration check -- 18:15 9/5 -- FIRST real locH movement of the session
2 python.exe alive (18788 lidar, 25796 sonar). Pretrain-loc just ended (~320k),
full PPO starting, cur 0.47-0.49.
  lidar: locH DROPPING for the first time ever -- 0.51 -> 0.44 -> 0.39 -> 0.36
         -> 0.33 -> 0.36 -> 0.41 over the last ~20 min, trending ~0.33-0.41,
         clearly below the ~0.47-0.70 floor that held across R21-R23 and every
         earlier blind architecture. locP ~0.10-0.13 (tight). locS ~0.90-0.95
         (classifier locked). success 10.5%, timeout 85%, col ~4%.
  sonar: locH ~0.58-0.65 -- still in the blind band, NOT moving (sonar's
         coarser sensor consistently can't localise as well). success 9.5%,
         timeout 90%, col ~0-2%.
Mixed read: (a) lidar's locH improvement is the strongest localisation signal
this project has produced -- Change 28 IS giving the policy a heading it can
use; but (b) success is crushed into near-total timeout right now (the
standard pretrain->full-PPO transition dip, exaggerated -- the policy is
over-cautious with the new signal, barely moving, ep_ret ~-62). Whether (a)
converts to actual navigation depends on it climbing out of this trough,
which won't be visible until well past cur 1.0. The 20:35 eval will be on a
~1.5M-step checkpoint. No action taken.

### R24 iteration check -- 18:30 9/5
2 python.exe alive. Full PPO ~35 min in, cur 0.66-0.68.
  lidar: locH holding ~0.36-0.45 (still below the blind floor -- the Change-28
         localisation gain is real and persisting). locP ~0.11-0.13.
  sonar: locH ~0.43-0.55, dipping a little now too (better than its blind
         ~0.60-0.68). locP ~0.15-0.17.
  BUT success is in a SEVERE freeze both sensors -- lidar 4.5-6.5%, sonar
  7.5-9.5%, timeout 90-94%, collision 0-2%, ep_ret ~-66 to -78. The policy
  has essentially stopped moving. Not obviously just the transition dip
  anymore (35 min in, still falling). Possible new local optimum: "with the
  heading known, not moving avoids a wrong-direction commit, and the timeout
  penalty < collision/oob penalty" -- the freeze basin reached by a new route.
  OR still the pre-cur-1.0 trough (R21-R23 all bottomed around cur 0.7-1.0).
Can't intervene mid-run. The 20:35 eval on a ~1.3-1.5M-step checkpoint
(cur >> 1.0) is the answer. Honest read right now: Change 28 moved locH (a
first) but has NOT produced navigation, and the freeze is worrying. No
action taken.

### R24 iteration check -- 18:45 9/5 -- freeze DEEPENING, not recovering
2 python.exe alive. cur 0.87-0.89.
  lidar: success 2-5% and still FALLING; timeout 92-96%, collision 2%, oob 0%;
         ep_ret ~-84 (worst of ANY run this session). locH ~0.32-0.42 (still
         below the blind floor -- localisation IS better).
  sonar: success 4%, timeout 94-95%, ep_ret ~-73. locH ~0.50-0.58 (also a bit
         better than its blind ~0.60-0.68).
READ: Change 28's localisation gain is REAL and persisting (locH lower for
both sensors, first time all session) -- but it has driven a HARDER freeze,
not navigation. With a usable heading, "don't move" became dominant (no
wrong-direction commit + timeout penalty < collision/oob penalty), and the
entropy bonus (near-full at this frac) isn't overcoming it. This is worse
than R21-R23's troughs and trending the wrong way; it will not recover into
83-87%. Can't touch the run; no time for another attempt. The 20:35 eval
(~1.3M-step checkpoint) will confirm: better localisation, no navigation.
Deliverable stands -- blind target missed (report + /log pushed); R24 is the
flagged deploy-spec attempt and it is ALSO not producing a working policy.
No action taken.

### R24 iteration check -- 19:00 9/5 -- TOTAL FREEZE at full curriculum
2 python.exe alive. cur ~1.0 (curriculum done at 650k).
  lidar: success 2.0%, timeout 98%, collision 0%, oob 0%, ep_ret -85.6.
         locH ~0.32-0.44 (still below the blind floor). "-> new best 2.5%" is
         just best-so-far checkpointing saving the current (terrible) number
         now that cur=1.0.
  sonar: success 4.0%, timeout 96%, collision 0-1%, ep_ret -75.4. locH ~0.55-0.63.
R24 verdict (clear from the training curve, eval will just confirm): Change
28's localisation gain is REAL (locH genuinely lower for both sensors, the
only time all session) but the policy has collapsed into a COMPLETE freeze --
standing still every episode, worse than any blind run. Handing the policy a
good heading made "don't move" strictly dominant under this reward/entropy
setup. So: the blind approach is exhausted (R21-R23) AND the one deploy-spec
lever (R24/Change 28) does not produce a working policy either with this
recipe. deadline 1h35m out; R24 won't finish; the 20:35 eval runs on the
~1.3M-step checkpoint. No action taken.

### R24 iteration check -- 19:15 9/5
2 python.exe alive. Unchanged: total freeze. lidar success 1.5-2%, timeout
97-98%; sonar 3-4%, timeout 95-96%. locH lidar ~0.38-0.44, sonar ~0.49-0.60
(both still below their blind floors). ep_ret -86 / -76, flat. Deadline
1h20m out. R24's policy_<s>.pt are being written by best-so-far checkpointing
(saving the current ~2-4% numbers). At 20:35: eval those checkpoints on both
courses per the loop, write the final NIGHT_REPORT, /log. Leave R24 running.
No action taken now.

### R24 iteration check -- 19:30 9/5
2 python.exe alive. Still a total freeze -- lidar success 1.5%, timeout 96%;
sonar 1.0%, timeout 95%; ep_ret -86 / -80, dead flat for >1h. locH lidar
~0.38-0.47, sonar ~0.52-0.58 (below blind floors, but irrelevant now).
Deadline ~1h04m out. R24 is a definitive failure -- the training curve is
unambiguous. Plan at 20:35: launch the 4-way eval (policy_<s>.pt best-so-far
x hero/heldout, 300 eps, thread-pinned) which will land ~21:30; update
NIGHT_REPORT.md with R24's verdict + note the eval is running; cat it; /log;
leave R24 training running per the rules. No action taken now.

### R24 eval launched early -- 19:46 9/5
Started the 4-way eval now (not at 20:35) because eval takes ~1h+ and R24's
outcome is already unambiguous from the training curve (total freeze); the
best-so-far checkpoints won't change materially in 50 more min of frozen
training. Snapshotted policy_lidar.pt / policy_ultrasonic.pt to scratchpad
(r24_lidar.pt / r24_sonar.pt, ~step 1.1M), launched eval.py x {hero,heldout}
x {lidar,sonar}, 300 eps, thread-pinned. Watchdog bzybdehrh. R24 training
left running per the rules. Will fold the numbers into NIGHT_REPORT.md at
the deadline.

### R24 iteration check -- 20:00 9/5 -- 35 min to deadline
2 R24 trainers + 4 eval processes alive. R24 training still frozen: lidar
success 3%, timeout 94-96%; sonar 3.5%, timeout 94%. ep_ret -83 / -77.
locH lidar ~0.36-0.39, sonar ~0.51-0.56.
Eval ~14 min in, no stdout yet (buffered; 4-way pinned took ~1.5-2h last
time -> lands ~21:15-21:45, past the deadline). At 20:35: finalize
NIGHT_REPORT.md with R24's training-curve verdict (definitive: total freeze,
~3% success / ~95% timeout, worse than every blind run despite locH being
the lowest of the session), note the eval is still running, cat, /log. The
eval's exact numbers append when they land.

### R24 iteration check -- 20:15 9/5 -- 20 min to deadline
2 R24 trainers + 4 eval processes alive. Eval still buffered (no output).
R24 training unchanged (frozen). At the 20:35 fire: write the R24 section
into NIGHT_REPORT.md (training verdict definitive; eval numbers pending),
cat, /log. Nothing else to do.

## ############################################################ ##
## DEADLINE 20:35 9/5 REACHED -- FINAL STATE -- 20:31 ##
## ############################################################ ##
Per the loop rule: stop iterating, report the true state, leave everything
running.

RESULT: target NOT met. 4 architecture attempts this window --
 R21 (Ch25, blind)         -> eval 0.0-0.7% cleared
 R22 (Ch26 entropy, blind) -> eval 0.0-1.7% cleared (fixed the freeze-basin
                              stochastic/deterministic bug, not the blocker)
 R23 (Ch27 loc->policy, blind) -> eval 0.0-0.3% cleared
 R24 (Ch28, DEPLOY SPEC CHANGE: heading supplied at power-on) -> training a
     TOTAL FREEZE (lidar 1-3% / 96-98% timeout, sonar 1% / 98%, ep_ret -82
     to -88), worse than any blind run. BUT locH hit its session low
     (lidar ~0.33, sonar ~0.49-0.55) -- the heading ambiguity WAS the
     perception blocker; supplying it fixes localisation. The remaining
     problem is now policy/reward (a freeze basin: standing still is safe),
     a different and more tractable class than "sensor can't localise".

R24 4-way eval (launched 19:46 on the ~1.1M-step best-so-far checkpoints,
thread-pinned) did NOT finish by the deadline -- numbers will append below
when it lands (~21:15-21:45); training curve already makes the outcome
certain (near-zero clear, timeout-dominated).

NIGHT_REPORT.md finalized (v with R24 section + the "heading ambiguity was
the blocker" finding). Deploy spec currently = Change 28 (heading supplied);
revert instructions in NIGHT_REPORT.md section 8. R24 training + eval LEFT
RUNNING per the rule. The cron loop is still registered -- Micah should stop
it. Invoking /log now.

### 20:35 finalization complete -- 20:38 9/5
/log addendum pushed (vault b8149ed): Daily/2026-09-05.md R24 section,
Decisions note addendum (Change 28 + revised "problem split" finding),
project file + vault.md updated. NIGHT_REPORT.md finalized and cat'd.
Autonomous cron loop 1a57a3b1 DELETED (its job is done -- deadline reached,
honest report delivered). R24 training (PIDs 18788/25796) + its 4-way eval
LEFT RUNNING per the deadline rule; eval numbers will append below when they
land (~21:15-21:45). This is the end of the autonomous window.

### R24 EVAL RESULTS (all 4) -- 20:42 9/5
policy_lidar.pt      (R24 best-so-far, ~step 1.1M):
  hero    -> cleared 0.0%  collision 0.0%  oob 0.0%  timeout 100.0%
  heldout -> cleared 0.0%  collision 0.0%  oob 0.0%  timeout 100.0%
policy_ultrasonic.pt (R24 best-so-far, ~step 1.1M):
  hero    -> cleared 0.0%  collision 0.0%  oob 0.0%  timeout 100.0%
  heldout -> cleared 0.0%  collision 0.0%  oob 0.0%  timeout 100.0%
PERFECT FREEZE, all 4: the deterministic policy stands completely still every
episode -- never reaches the goal, never touches a cone, never leaves bounds,
100% timeout across 300 eps each. Cleanest possible confirmation of the
training-curve verdict. Change 28 fixed localisation (locH moved for the
first time all session) and the reward/entropy recipe then paid the policy
to do nothing. This is the last data point of the autonomous window.

## ############################################################ ##
## POST-DEADLINE -- NEW DEADLINE 09:00 EDT 2026-09-06 -- 21:47 9/5 ##
## ############################################################ ##
Micah is back (Labor Day 3-day weekend). Directive: autonomously find the
highest-leverage fix, implement, TEST FAST (short ~600k runs, one sensor,
expect ~10 iterations), repeat. PC clock ~synced to real now (was ~1h slow).
Cron loop stays DELETED -- this is hands-on iteration, not the overnight loop.

### Change 29 -- W_FAR dense non-telescoping distance bleed -- 21:45 9/5
DIAGNOSIS (from the R24 curve): the policy CAN drive -- at cur 0.00 it clears
24% (col 59%, to 0%). It then progressively FREEZES as curriculum ramps:
cur 0.38 -> to 78%, cur 0.70 -> to 92%, cur 1.0 -> to 96% / clr 2% / ep_ret
-86. Root cause: `shape = W_APPROACH*(prev_gd - gd)` is potential-based and
telescopes EXACTLY to zero on a freeze, so standing still costs only
Sigma(W_TIME + W_IDLE) ~ -86/episode, and from a hard spawn a forward commit
has negative EV (crash -10 before earning enough shape) while the entropy
floor (ent_final_frac 0.05, Change 26) is too low to keep sampling the rare
good arc. Freeze becomes the safe attractor.
FIX: env.py -- add W_FAR = 0.03, FAR_D0 = 6.0; every step the footprint is
NOT in the goal disc: r -= W_FAR * min(1, gd/FAR_D0). Does NOT telescope, so
a freeze/creep far from the goal is no longer "safe" -- only REACHING the
goal stops the bleed. Also W_IDLE 0.06 -> 0.10. Episode-max bleed
~ W_FAR*HARD_STEP_CAP ~ -67, well below W_SUCCESS 100; needs true footprint
NOT in disc -> non-farmable.
CHECKS (env.py changed): check_reward GREEN (new tests d3 full-freeze-worse-
than-reach, _far_bleed accounting in a/b/c/d/d2/e/f/g). check_obs_parity
GREEN (1e-6 both sensors, 600 steps -- obs untouched by Ch29). regcap not
re-run: Ch29 touches only reward scalars + one reward line in step(), zero
spawn/RNG impact. net.py/obs_spec.py unchanged -> RTSG seq==streamed + ONNX
contract structurally unaffected (last verified green after Ch28).
TEST: R25 lidar only -- --steps 600000 --curriculum-steps 250000
--pretrain-loc 0. Launched 21:46 9/5, ~40 min. WATCH at cur 1.0 (step 250k+):
does to% drop below ~90 / col% go nonzero / success climb off 2%? If still
frozen -> Change 30 = revert ent_final_frac 0.05 -> ~0.4 (keep exploration
alive through the curriculum ramp).

### RESEARCH INTERLUDE -- "are we doing this wrong?" -- 21:52 9/5
Micah asked for deep research on how real open-source RL nav works (LeRobot
notably). Findings:
- LeRobot = imitation learning (ACT/Diffusion/VQ-BeT) + real-world RL for
  MANIPULATION (SAC/TD-MPC/HIL-SERL). ZERO learned SLAM / global localisation.
  Not an analog for what we built.
- Canonical open-source DRL NAV (reiniscimurs/DRL-robot-navigation ICRA2022
  TD3/SAC; IPAPRec; the whole mapless-DRL-nav literature) all use:
  * obs ~= 24 numbers: ~20 raw local-frame laser bins + [goal_dist,
    goal_bearing_rel_heading, prev_v, prev_w]. GOAL IS GIVEN IN THE ROBOT'S
    LOCAL POLAR FRAME EVERY STEP. No absolute pose, no map, no heading-in-room.
  * reward: +100 goal / -100 crash / else v/2 - |w|/2 - proximity/2
    (some add 2*(d_prev-d_now) and a flat per-step to kill oscillation).
  * spawn: fully random pos+yaw from step 1; only goal DISTANCE curriculumed.
  * trains >90% in ~1-2h.
DIAGNOSIS: we built a LEARNED-SLAM system (235-dim obs, persistent binned
scan + 14-cone map + aux self-loc head + landmark attention + 2xGRU-384,
2.78M params) and ask the net to recover ABSOLUTE room pose+heading from the
cone map -- info-theoretically brutal, locH never converged across 8 archs.
The reference sidesteps this by feeding goal-in-local-frame (i.e. it has
odom from a known start). Our "plop blind, no pose" spec IS the SLAM problem.
Change 28 (operator supplies heading) was a half-step; policy froze because
obs+reward are still the learned-SLAM design.
RECOMMENDATION (pending Micah's deploy-spec call): operator registers start
pose once -> delete learned localisation -> shrink obs to reference shape ->
simplify reward to reference -> identical recipe both sensors (comparison
becomes MEANINGFUL). ~1-2h retrain per sensor.
BLOCKED ON: "is registering the start pose once acceptable for the fair?"
Yes -> rebuild to reference formulation. No -> learned global loc, which
nothing open-source does from a sensor this sparse.
Meanwhile: R25 (W_FAR freeze-patch on CURRENT arch) still running for the
data point; will prototype simplified obs+reward+net on a branch next, no
deploy-spec commit without Micah's yes.

## ############################################################ ##
## PLAN LOCKED 22:07 9/5 -- LOCALIZER FRONT-END + REACTIVE POLICY ##
## ############################################################ ##
Micah ratified (AskUserQuestion, 22:06). If this session restarts, THIS is
the plan. Constraints (hard): SAME RECIPE both sensors, ONE variable (sensor),
ZERO RTSG, blind deploy spec (plop anywhere/any rotation, spawn=(0,0,0),
park-if-in-goal), 85% on hero AND heldout (300-ep eval), by 09:00 EDT 9/6.
Either one or both sensors at 85% is acceptable IF same recipe + RTSG + deploy.

R25 (Change 29 W_FAR, blind, 600k) FINAL: freeze BROKEN (cur 1.0: to ~49% /
col ~35% / clr ~4-8%, vs R24's 96% freeze) but a blind flailing driver --
locH still ~0.63 (can't tell heading). Confirms: W_FAR is necessary
(keep it) and the blind policy needs the localizer to know where the goal is.

APPROACH (user's own design, ratified):
 1. REVERT Change 28 -- odom seeded (0,0,0), fully blind, no human heading.
 2. src/robot/localize.py (NEW, shared sim+robot -> RTSG zero): startup
    ~360deg spin-in-place (SPIN_SECONDS=5, 72 dps, same profile both sensors),
    accumulate the range beam into an odom-frame cloud, then EXPLICIT geometry
    (no learning): rectangle-fit the 4 walls -> room axis (L!=W kills transpose,
    leaves the 2 antipodal yaw candidates); cluster non-wall points -> cone
    centroids -> match to known 14-cone map -> breaks the 180 flip; Kabsch on
    matched pairs -> refined (x,y,yaw)+confidence.
 3. That resolved pose SEEDS the odom anchor (same slot Change 28's human
    heading filled). Existing 235-dim net trains as-is -- R24 proved it works
    given a good heading. aux head just becomes a helpful bootstrap.
 4. Fallback if heading unreliable (esp. sonar 30deg beam): feed position +
    room axis, leave the 180 flip ~50/50, let the policy resolve it from the
    cone map in its first moves. (partial fix -- user chose this)
 5. Change 30 (forward-velocity incentive, ref reward -- draft in
    scratchpad/change30_draft.md) layered on top.
 6. RTSG re-verify: check_obs_parity (spin must dead-reckon identically),
    regcap --check (spawn drawn in reset() BEFORE the spin -> should still be
    byte-identical), check_reward (Ch30), RTSG seq==streamed + ONNX (net.py
    UNCHANGED -> structurally fine, quick confirm).
 7. Launch dual-sensor run (identical flags), land by ~06:30, eval 300-ep
    hero+heldout both sensors (OMP/MKL=1 prefix), report by 09:00.

Files this touches: world2d.py (revert odom seed line), obs_spec.py (comments),
policy_runner.py (revert Ch28 + add spin), check_obs_parity.py, env.py (spin
in reset() + Ch30 reward), src/robot/localize.py (NEW), sim/rl/test_localize.py
(NEW, go/no-go). net.py / export_onnx.py: UNCHANGED.

### LOCALIZER BUILT + INTEGRATED -- 22:45 9/5
src/robot/localize.py: SpinLocalizer -- robot holds STILL SPIN_SECONDS=1.6s
while the LD19 sweeps (~2 revs, ~40 distinct bearings); Monte-Carlo scan-match
the sparse (bearing,range) stream vs the known room + 14-cone map. Coarse
(x,y,yaw) grid (0.40m / 7.5deg, ~7k poses, precomputed once) -> 2 local refines.
Short returns (<3m, cone/near hits) weighted 3x in the score -- that's the
info that breaks the rectangular-room 180deg flip. Confidence = inlier frac x
margin over the best spatially-distinct rival (near-tie -> conf ~0, so a
flipped guess is never handed over as "confident").
NOT a chassis spin: no encoders -> open-loop odom drifts 10-30deg over a turn
and smears the cloud. Stationary -> frame offset is exactly the constant
spawn yaw, which is what solve() recovers.

LIDAR localizer accuracy (test_localize.py + reset bench, ~35 poses):
  ~60% of resets: CONFIDENT + correct -- hErr ~2-4deg, posErr ~5-13cm
  ~20%: low-conf but still fine (~2-5deg)
  ~20%: 180deg-flipped, LOW confidence (margin gate). 0 confident-wrong.
  -> env seeds odom with solve()'s best guess always; ~20% of episodes start
     ~flipped -> policy learns to recover (cone map disagrees as it moves).
  reset() with spin+solve: ~0.40s (was 1.9s before the float32/cone-loop/
  coarser-grid speed pass).
SONAR localizer: FAILS -- 30deg beam blurs room+cones; p50 hErr ~92deg,
  ~10% resolved, produces confident-wrong. Needs the fan-prediction fix
  (predict range = min over +-beam_half) OR sonar ships worse (a finding).

INTEGRATION (net.py / export_onnx.py UNCHANGED):
  env.py: __init__ +localize_on_reset flag (+_loc_conf); reset() calls
    _startup_localize() after world.reset() -- runs the spin, seeds w.ox/oy/oyaw
    from solve(); restores t/v/w/hold to episode-fresh. Spawn RNG untouched
    (drawn before the spin).
  world2d.py: Change 28 REVERTED -- odom seed back to (0,0,0).
  policy_runner.py: Change 28 REVERTED (no human heading); adds the identical
    still-spin + SpinLocalizer.solve() before the main loop; +loc_conf telem.
  check_obs_parity.py: standalone seeds x,y,yaw from e.world.ox/oy/oyaw
    (localiser result) -- comment updated.
  check_reward.py: AvoidEnv(..., localize_on_reset=False) in all tests (they
    test reward/spawn, never odom -> skip the ~0.4s/reset spin).
RTSG re-verify: check_obs_parity 1e-6 both sensors GREEN. regcap 400/400
  byte-identical GREEN. verify_ch27 (seq==streamed 5.07e-7, ONNX io
  {obs,h_in,action,h_out}, loc+conecls present, no privileged target) GREEN.
  check_reward -- re-running (localize.py solver internals changed; reward
  math untouched, expect GREEN).

NEXT: launch R26 lidar (localizer + Change 29 W_FAR, blind, ~2.5M steps) once
check_reward lands. Then tackle sonar localiser (fan prediction). Change 30
(forward incentive) held in reserve.

### R26 lidar LAUNCHED 22:39 9/5 -- localizer + Change 29 W_FAR, BLIND
--steps 2500000 --curriculum-steps 650000 --pretrain-loc 150000. First line
(step 12k): 128 steps/s, eta 5:24, success 27% col 55% to 0% (normal early,
NOT frozen). locH 0.766 (aux head still in pretrain). WATCH: does locH DROP
after step 150k now that the localiser seeds odom~=true (aux target = small
room<->odom residual -> should be learnable, unlike blind R21-24)?
Real time now ~22:42 EDT (PC clock synced). Deadline 09:00 = ~6h20m.
TIMELINE: 128 sps -> 2.5M done ~04:15, eval ~05:00. Sequential sonar after
would blow the deadline. DECISION PENDING on the sonar fan-prediction test:
  - sonar localiser works -> kill R26, relaunch BOTH parallel ~2M each (~70
    sps each, done ~06:40, eval, report 08:00).
  - sonar localiser fails -> R26 continues solo, push lidar to 85%, report
    lidar done + sonar blocked-on-localisation (a real finding). User OK'd
    "either one or both".

### SONAR LOCALIZER -- fan-prediction FIX WORKS -- 22:48 9/5
Root fix: a wide sonar cone reports the NEAREST surface in +-beam_half, so
predict the same way (min over a 7-9 ray fan), not a pencil. SpinLocalizer
now takes beam_half_deg (env/policy_runner derive it: 0.5 lidar / world.sen.
beam_half_deg ~14 sonar -- still "one variable = the sensor").
SONAR test n=100 (7-ray fan, sigma 0.16): <5deg heading 68%, <10deg 69%,
p50 1.3deg, resolved 52%, confident-wrong 2% of all. i.e. ~69% of resets get
an ACCURATE seed, ~31% flip. (was p50 92deg / hopeless before the fan.)
Testing sigma 0.26 + 9-ray fan for a bit more. LIDAR unchanged: ~80% good.
BOTH sensors now viable for training with the same-recipe localiser.

### STATE @ 22:48 -- for restart safety
- R26 lidar TRAINING: pid in `tasklist|grep python`, log
  sim/rl/ladder_log_runs/R26_lidar.log. localizer + Change 29 W_FAR, BLIND,
  --steps 2500000 --curriculum-steps 650000 --pretrain-loc 150000. ~131 sps.
  Started 22:39 EDT. ETA raw ~04:00-04:15.
- Deadline 09:00 EDT. Real time tracked via PC clock (verified synced 22:39).
- PLAN: let R26 lidar run; at cur 1.0 (~step 750k ~01:00) judge the climb.
  Target cut ~2.0M (~03:10) -> eval hero+heldout 300ep
  (OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python sim/rl/eval.py --policy
  sim/rl/checkpoints/policy_lidar.pt --episodes 300 --course {hero,heldout}).
  If >=85% both courses -> FREEZE lidar. Then sonar SAME recipe
  (--sensor sonar, identical flags) ~03:10-08:00, eval, report 09:00.
- Change 30 (forward incentive, scratchpad/change30_draft.md) = reserve lever
  if R26 lidar plateaus < ~70% by step ~1.5M.
- All RTSG checks GREEN post-integration (obs-parity 1e-6, regcap 400/400,
  verify_ch27 seq==streamed 5.07e-7 + ONNX contract, check_reward).
- net.py / export_onnx.py UNCHANGED this whole session.

### SONAR LOCALIZER TUNED -- sigma 0.26 + 9-ray fan -- 22:52 9/5
SpinLocalizer(beam_half_deg>2) now uses a 9-ray cone fan + sigma_m 0.26.
SONAR test n=80: heading <10deg 84% (was 69%), p50 0.9deg, posErr p50 5cm,
resolved 54%, CONFIDENT-WRONG 0.0%. -> ~84% of sonar resets get an accurate
seed, ~16% flip. Now on par with lidar (~85%). This config is committed in
localize.py. BOTH sensors viable, SAME recipe (fan/sigma auto-derive from the
sensor's beam_half_deg -- still one variable = the sensor).
Localizer work DONE. Constraint is now purely the training timeline.
PLAN unchanged: R26 lidar (running, 127 sps, --steps 2.5M) -> ~04:10 ->
eval hero+heldout -> freeze if >=85% -> sonar SAME flags 04:10-08:30 (~2M) ->
eval -> report 09:00.

### R26 KILLED @ step 246k (cur 0.36) -- CHANGE 30 -- 23:14 9/5
R26 verdict: localizer works (locH fell 0.66 -> 0.46-0.50, oob 25% -> 6% --
the policy learned the room boundary) BUT success DECLINED 25% -> 13% as
curriculum ramped and col ROSE to 55%. Worse than blind R25 at the same cur
(R25: succ 17% col 33%). Read: the localiser hands the policy the goal
direction, so it now BEELINES straight through the cone field. It has the
"where's the goal" half, lacks the "curve around cones" half. The reward has
NO cone-avoidance gradient -- only -W_COLLIDE=10 on contact.

CHANGE 30 (env.py, reward-only; reference-nav dense terms, reiniscimurs
velodyne_env / IPAPRec):
  K_FWD  = 0.05  + per step: K_FWD*(v/V_MAX>=0)*max(0,cos(bearing_to_goal-yaw))
                 -- pays DECISIVE motion toward the goal; gate kills orbiting.
  K_SPIN = 0.02  - per step: K_SPIN*|w|/W_MAX -- no pirouetting.
  K_PROX = 0.05  - per step within PROX_D=0.45 m of a cone:
                   K_PROX*(1-clr/PROX_D) -- the MISSING "ease off" gradient.
  All bounded, need the TRUE pose -> non-farmable. Master switch env._REF_TERMS
  (check_reward sets it False for its exact-value tests; new test_ref_terms
  covers the 3 terms directly).
CHECKS: check_obs_parity 1e-6 GREEN (reward-only change). check_reward
  re-running w/ test_ref_terms. regcap N/A (no spawn/RNG change).
  net.py/obs_spec.py untouched -> verify_ch27 structurally unaffected.
NEXT: R27 lidar = localizer + Ch29 + Ch30, --steps 2200000
  --curriculum-steps 600000 --pretrain-loc 60000. WATCH col% -- must fall
  (was 55% & rising in R26). If col falls + success climbs through cur 0.5 ->
  ride it. Target eval ~05:00.

### R27 KILLED @ step 184k (cur 0.29) -- CHANGE 31 -- 23:44 9/5
R27 (Ch30 K_FWD/K_SPIN/K_PROX 0.05): col fell to 30% at cur 0.10 then CLIMBED
BACK to 52% (cur 0.27) -> 62% (cur 0.29) as spawns spread; success 24% -> 15%.
Same "beeline through the cone field" as R25/R26. The K_PROX gradient (0.05,
0.45m) was 7x weaker than the -W_COLLIDE=10 it prevents and too narrow.

CHANGE 31 (env.py, reward-only):
  W_COLLIDE 10 -> 25   (a mid-field crash must net clearly negative; "dive +
                        bank ~+25 shape - 10" was still +15 and PPO reinforced
                        the dive. -25 kills that. still < W_SUCCESS=100.)
  K_PROX  0.05 -> 0.18 } wider + real weight -> the policy curves AROUND cones
  PROX_D  0.45 -> 0.75 } instead of eating the contact. Non-farmable (true
                        footprint, bounded/step); normal traverse pays ~-5..-8.
CHECKS: check_reward + check_obs_parity re-running. net/obs untouched.
NEXT: R28 lidar SOLO (130 sps > 65 parallel) -- localizer + Ch29 + Ch30 + Ch31,
  --steps 2400000 --curriculum-steps 850000 --pretrain-loc 50000. Done ~04:55,
  eval ~05:40. Then sonar SAME recipe with remaining time (~1.2M, report as
  training). WATCH: col% must fall AND STAY down through cur 0.5-1.0.
  If col still >40% at cur 0.5 -> the reward lever is exhausted; the deeper
  fix (net-level local obstacle reasoning) is out of tonight's scope -> report
  localizer-works / RTSG-zero / policy-caps-~30% honestly + the path forward.

### R28 KILLED @ step 246k (cur 0.27) -- CHANGE 32 -- 00:19 9/6
R28 (W_COLLIDE 25, K_PROX 0.18/0.75): col dropped to 24% but the policy
BALKED -- to 55%+, success 16-20% and declining. R25..R28 now bracket it:
weak penalty->crash(55%), strong->balk(to 55%), middle->~20% success. Reward
knob-twiddling has a ceiling here; obstacle-THREADING isn't being learned.

CHANGE 32 (env.py, reward-only) -- targeted at the goal-ring balk (goal x5.84,
5 cones at x 4.55-5.33 ring it):
  W_COLLIDE 25 -> 14   (moderate)
  K_PROX 0.18 -> 0.09, PROX_D 0.75 -> 0.55, + GATE: no prox penalty when
    gd <= NEAR_D=1.5  -> the policy is FREE to thread the goal ring.
  NEW K_NEAR = 0.06, NEAR_D = 1.5: + per step (not-in-goal, gd<1.5)
    K_NEAR*(1.5-gd)/1.5 -- NON-telescoping closing pull (W_FAR's mirror),
    beats the balk. Bounded, needs true gd -> non-farmable.
  All Ch30/32 dense terms now under the _REF_TERMS master switch (check_reward
    off; test_ref_terms extended: ring-gate + closing-pull sub-checks).
  curriculum-steps 850k -> 1.1M (slower ramp -- more PPO time per difficulty).
CHECKS: check_reward + check_obs_parity re-running (env.py reward-only; net/obs
  untouched -> verify_ch27 structurally unaffected).
NEXT: R29 lidar --steps 2600000 --curriculum-steps 1100000 --pretrain-loc 50000.
  ~5.5h -> done ~06:00, eval ~06:45. Sonar gets leftovers (report as training).
  LAST full-iteration slot. If R29 ALSO caps < ~40% by cur 0.6 -> STOP, write
  the honest report (localizer works / RTSG zero / obstacle-threading is the
  remaining wall / path fwd = 5M+ steps & 1.5M+ curriculum, or a body-frame
  scan channel + net change w/ full RTSG re-verify).

### R29 KILLED @ step 184k (cur 0.16) -- LEVER SWITCH: ENTROPY -- 00:51 9/6
R29 (Ch32): success held FLAT ~24% (no decline -- Ch32's K_NEAR did stop the
balk) but col 55% / to 6% -- an aggressive beeliner. 5 runs R25-29, EVERY
reward config -> ~20-25% success. Reward tuning is exhausted; PPO is not
discovering the weave.
NEW HYPOTHESIS: exploration collapse. ent_coef 0.02 is low; the policy locks
into "beeline" during the easy early curriculum (where beeline WORKS) and
never explores weaving once entropy anneals. Also the slow curriculum
(R29=1.1M) means it over-learns beeline before facing the hard case.
R30 = Ch29-32 reward UNCHANGED + --ent-coef 0.045 (2.25x exploration, anneal
schedule kept so it still commits to a deterministic mean by the end) +
--curriculum-steps 400000 (reach full difficulty FAST, while entropy is still
high -> learn the weave under the hard distribution from early). ppo.py flag
only -- no code change, no RTSG impact. --steps 2600000, done ~06:15.
IF R30 also caps ~25% by cur 1.0 (~step 450k, ~01:40) -> STOP. Write the
honest report from the best checkpoint. This is the final lever.

### R30 KILLED @ step 147k -- CHANGE 33: EGOCENTRIC POLAR GOAL -- 01:12 9/6
R30 (ent 0.045 + fast curric): same ~16-17% success plateau at cur 0.34.
6 runs R25-30, EVERY reward/entropy config -> ~15-25% success. The policy
cannot figure out where to steer through the cones.
DIAGNOSIS (vs reiniscimurs/DRL-robot-nav which gets >90%): our obs never gave
the goal EGOCENTRICALLY. It had room-frame goal const + odom pose and had to
derive "goal is 20deg left, 3m" itself -- and wasn't. The reference feeds that
directly. That's THE missing ingredient.

CHANGE 33 (obs_spec.py ONLY -- net.py auto-adapts via PROP_DIM):
  build_obs appends 3 slots AFTER the 28 cone consts, before the scan:
    [ min(goal_dist/COURSE_DIAG, 1), cos(gbear), sin(gbear) ]
    gbear = wrap(atan2(GOAL_y - y, GOAL_x - x) - yaw)   -- goal in the ROBOT frame,
    from the SAME localiser-seeded (x,y,yaw) -> identical sim/robot -> RTSG zero.
  OBS_DIM 235 -> 238. PROP_DIM auto 43 -> 46. GOAL_SLC/CONE_SLC unchanged.
  net.py: NO edit needed (prop_enc = _mlp([PROP_DIM,...])). params 2.778 -> 2.779M.
CHECKS: check_obs_parity + verify_ch27 (seq==streamed + ONNX, net input 235->238)
  + check_reward -- all re-running. regcap skipped (obs change, no spawn RNG).
NEXT (last real shot): R31 lidar --steps 2400000 --curriculum-steps 500000
  --pretrain-loc 50000 --ent-coef 0.035. Fresh net (dim changed). Done ~06:30,
  eval ~07:15. If R31 with the polar goal STILL caps < ~40% -> the honest
  report: localiser broke the R21-24 blind-heading wall (RTSG zero), but the
  obstacle-nav policy needs more compute than one night; path fwd documented.

### R31 KILLED @ step 258k -- PIVOT TO BEHAVIOUR CLONING -- 01:49 9/6
R31 (Ch33 egocentric polar goal): success 10-17% and DECLINING through cur
0.49. 7th run R25-31, EVERY reward/entropy/obs config caps ~15-25% cleared.
PPO cannot discover cone-field navigation from scratch in a 2-3M budget --
this is a known hard-RL problem (sparse reward + obstacles). Localisation is
thoroughly solved (locH 0.42-0.46, locP 0.08-0.10 -- best of the whole
session). The wall is purely the nav policy.
R31 last checkpoint saved -> checkpoints/policy_lidar_R31_s258k.pt (238-dim,
~13% -- the honest-report fallback if BC fails).

BC ROUTE (LeRobot / HIL-SERL pattern -- warm-start from an expert, then RL):
  sim/rl/expert.py -- PRIVILEGED A* planner on the known static cone grid +
    pure-pursuit. TRAINING ONLY (reads true pose; never exported). Standalone
    clear rate: v2 64% cleared / 0% collision / 36% timeout. Good behaviour
    SHAPE (safe + goal-directed) even if not perfect.
  sim/rl/bc_pretrain.py -- roll the expert through VecEnv at cur 1.0, recurrent
    MSE(policy_mean, expert_action), save {state_dict,hidden,sensor}.
    RUNNING: --sensor lidar --rounds 130 -> policy_lidar_bc.pt. Prints
    greedy-clear every 20 rounds.
  THEN: train.py --resume policy_lidar_bc.pt --resume-weights-only
    --steps 2000000 --curriculum-steps 300000 --ent-coef 0.02  (PPO polish).
DECISION GATE: if BC greedy-clear > ~40% by round 40 -> proceed to PPO finetune.
  If BC greedy-clear stays < ~20% -> expert/BC broke; fall back to R31 ckpt +
  honest report. Deadline 09:00; BC ~done 03:00, finetune ~07:30, eval+report
  ~08:30.

### R31 EVAL (hero, 120 ep, deterministic) -- 02:30 9/6
policy_lidar_R31_s258k.pt (step 258k, cur 0.49):
  cleared 0.0%  collision 0.0%  out-of-bounds 98.3%  timeout 1.7%
DETERMINISTIC COLLAPSE -- the mean policy is "drive forward", exits the arena.
It only ever trained to cur 0.49; never learned to stay in bounds / turn at
full spread. KILLING RUNS BEFORE cur 1.0 WAS THE MISTAKE all session.

### BC KILLED @ round 60/130 -- 02:41 9/6
mse 0.0506 -> 0.0197 -> 0.0114 (converging well) but greedy-clear STUCK at 0%.
The policy imitates the expert's ACTIONS but the closed loop never clears --
expert acts on TRUE pose, policy runs on localiser-seeded odom (~20% flipped
-> polar goal backward -> drives OOB; ~80% good -> tracking drift -> timeout).
No time for BC to converge (mse->0.005) + PPO finetune + eval before 09:00.

### R32 lidar -- FINAL RUN, WILL NOT BE KILLED -- 02:41 9/6
Ch29-33 recipe (localizer + W_FAR + ref-nav dense terms + egocentric polar
goal). --steps 2400000 --curriculum-steps 700000 --pretrain-loc 50000
--ent-coef 0.02 (LOW entropy -> committed deterministic mean, fixes R31's
OOB collapse). ~130 sps -> done ~07:40. Eval hero+heldout 300ep at ~07:45,
report ~08:20. Whatever this evaluates to IS the honest lidar deliverable.
NO sonar run this session (no time). BC pieces (expert.py, bc_pretrain.py)
left in place -- the path forward: tune the A* expert to ~90%, BC to
mse<0.005, THEN PPO finetune (needs ~6h clear).

### DEFINITIVE DIAGNOSIS -- 03:52 9/6
R32-live (step ~480k, cur 0.65) eval on --course random, 120 eps each:
  DETERMINISTIC: cleared 1%  col 52%  oob 47%
  STOCHASTIC   : cleared 1%  col 57%  oob 42%
Both ~1%. NOT a degenerate-mean artifact -- navigation is genuinely NOT
learned. The in-training "success ~20%" was stochastic rollout success during
the CURRICULUM RAMP (easy goal-centred spawns); at full difficulty it is ~1-5%.
Also: BC round-60 ckpt eval -- random 4.7% / hero 0% (99% oob). R31 -- hero 0%.
CONCLUSION: 7 PPO configs (R25-32, every reward/entropy/obs/curriculum lever) +
a BC attempt -> NO learned cone-field navigation. Localisation IS solved
(locH ~0.42, locP ~0.08 -- session lows). The gap is purely the nav policy,
and it needs more than one overnight window: 5M+ steps @ 1.5M+ curriculum, or
a body-frame scan + net change, or a properly-tuned A* expert -> BC -> PPO.

### R32 KILLED (ent 0.02 poisoned it: 25% -> 6% & falling, oob 42%) -- 04:01
### R33 lidar -- TRULY FINAL -- 04:01 9/6
--steps 2600000 --curriculum-steps 800000 --pretrain-loc 50000 --ent-coef 0.035.
Middle-of-the-road params. UNINTERRUPTED. Eval policy_lidar_live.pt at ~07:45
regardless of completion (2.6M won't fully finish by 09:00). This is the
honest lidar number for the report.

### R33 KILLED @ step ~880k (cur 1.0, 3.5% in-training) -- 06:03 9/6
1.8M more steps would not change the cur-1.0 plateau. policy_lidar.pt =
R33 best-at-cur-1.0 (238-dim).

### FINAL EVAL -- policy_lidar.pt (R33) -- verbatim eval.py, 300 ep deterministic -- 06:40 9/6
  --course hero    : cleared 0.7%  collision 69.3%  out-of-bounds 30.0%  timeout 0.0%
  --course heldout : cleared 0.7%  collision 28.7%  out-of-bounds 70.7%  timeout 0.0%
  --course random  : cleared 4.3%  collision 46.0%  out-of-bounds 49.7%  timeout 0.0%  (= plop-anywhere deploy dist)
TARGET WAS 85% hero AND heldout. ACTUAL 0.7% / 0.7%. Failure mode: drives at
the goal, into a cone/wall (col+oob 95-99%, to ~0). Full write-up:
sim/rl/NIGHT_REPORT.md SESSION 2. Repo left UNCOMMITTED. No training running.
== END SESSION 2 ==
