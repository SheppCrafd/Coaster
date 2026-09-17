# The course — hero cone course

Ported verbatim from an existing Isaac Sim cone-navigation task: the **same
generator** (`sim/course_generator.py`), the **same reward**, the **same
success/fail rules**, the **same randomised spawn**. `--hero` (seed 0) is the one
layout that gets physically built and that every real run uses.

> The 14 cone positions here are **known constants** the controller's navigator
> and scan-match tracker rely on (that's why a *different* layout, `--course
> heldout`, scores ~5% — not a deploy condition). `--course random` keeps this
> layout but randomises the spawn/rotation = the "plopped anywhere" test.
> `docs/how-it-works.md` (and `docs/iteration-history.md` for why).

![course map](course_map.png)

Regenerate the diagram + this spec:

```bash
python sim/render_course_map.py --hero --out docs/course_map.png
```

## Footprint

**20 ft × 12 ft** (6.096 m nav axis × 3.6576 m wide) — well over the 100 sq ft
minimum. Origin `(0,0)` = the corner at the **spawn end**, lateral-min side.
Measure **X** down the length (toward the goal), **Y** across the width.

Tape the rectangle down once. It never moves.

## End zone (fixed — never moves between runs)

Centre **X = 5.84 m (19′2″), Y = 1.83 m (6′0″)**, **0.91 m (3 ft) diameter**.
Far end, centred laterally. Paint/tape it once.

## Cones — 14 identical traffic cones

4 in (0.1016 m) base diameter, 9 in (0.2286 m) tall (shrunk 2026-09-11 from the
original 10in/18in build so a cone prints in one piece on a 250mm bed and stays
under 5in wide / 240mm tall; both the old and new sizes are inside the sim's
trained cone-size randomization range, so the policy didn't need retraining).
Colours on the map are IDs only; the real cones are all one colour. Place each
base centre on its mark and **draw around it on tape** so it always goes back
exactly.

The cones are 3D-printed — `hardware/generate.py` builds `hardware/stl/cone.stl`
(print × 14). The dimensions
above are the spec; the shape above the base is not a controlled variable.

| # | X | Y | | # | X | Y |
|--:|--:|--:|---|--:|--:|--:|
| 1 | 15′6″ (4.72) | 10′0″ (3.05) | | 8 | 3′7″ (1.09) | 8′2″ (2.49) |
| 2 | 10′9″ (3.28) | 10′2″ (3.10) | | 9 | 17′8″ (5.39) | 4′7″ (1.40) |
| 3 | 16′4″ (4.98) | 1′6″ (0.46) | | 10 | 8′1″ (2.46) | 9′9″ (2.97) |
| 4 | 16′5″ (5.00) | 6′5″ (1.96) | | 11 | 15′1″ (4.60) | 3′6″ (1.07) |
| 5 | 1′8″ (0.51) | 2′4″ (0.71) | | 12 | 7′1″ (2.16) | 2′7″ (0.79) |
| 6 | 12′0″ (3.66) | 4′11″ (1.50) | | 13 | 5′3″ (1.60) | 1′8″ (0.51) |
| 7 | 13′3″ (4.04) | 7′5″ (2.26) | | 14 | 6′5″ (1.96) | 7′8″ (2.34) |

(metres in parentheses). Machine-readable copy: `src/robot/course.py`.

## Spawn — blind, not fixed, not marked

**Not fixed, and deploy is BLIND.** The robot may start anywhere in the open
area ≥ 0.2 m clear of a cone or the end zone, facing **any** direction — the
generator randomises this per seed and the RL policy trained against the full
spread. `policy_runner` dead-reckons its odometry from a fixed power-on
reference `(0, 0, 0)`, not the true spawn pose — the robot has no wheel
encoders, and no known start pose either; it localises itself from the scan
against the known cone map. For the real 60 runs: no marked spawn points, no
heading jig, no run-order-sheet spawn column — just plop it anywhere and hit
go (`run_trial ... --controller policy`, no `--spawn` needed).

`--spawn X,Y,HEADING_DEG` still exists as an optional override (seeds
`policy_runner`'s odometry with a different reference point instead of blind
`(0,0,0)`) but is not part of the normal procedure any more.

## Reward (VESTIGIAL — a leftover from the retired RL training; the physical score is collision + clearance from video)

There is no training step any more (`docs/algorithm.md`), so nothing consumes
this reward. `sim/rl/env.py`'s gym-API `step()` still computes it (a leftover
from when it was a training environment), and `sim/rl/eval.py` ignores the
return value entirely. Kept here only as a historical record of what the
retired end-to-end/behaviour-cloning attempts optimized:

| term | value | weight |
|---|---|--:|
| approach | `prev_dist_to_goal − dist_to_goal` (potential shaping), **always kept, never refunded** — telescopes to net goalward progress; closed loop ≈ 0, stall-timeout negative, dominated by a success | 6.0 |
| success | one-shot, when the whole footprint has been inside the goal disc for 10 s | 100.0 |
| contact | one-shot at episode end — chassis rectangle touches a cone **or** a perimeter wall | −10.0 |
| time | every step (tiny; the real cost of stalling is the unrecovered approach shaping) | −0.002 |
| idle | every step nearly stopped **and not** in the goal disc — makes freezing the worst outcome | −0.06 |
| in-goal ratchet | each step `hold_steps` reaches a new episode max (caps at `hold_req × 0.40`) | +0.40 |
| enter | one-shot, first step the footprint is inside the goal disc this episode | +12.0 |
| hold-centring | every step the whole footprint is in the disc: `0.15·(1 − dist_to_centre/goal_r)` — dense, and what makes "plopped already in the goal" net-positive from step 1 | 0.15 |
| action smoothness | `−Σ(Δaction)²`, skipped on step 1 | 0.01 |

See `sim/rl/env.py` (the `W_*` constants) for the authoritative values.

## Success / fail

- **fail** — chassis rectangle contacts a cone
- **fail** — chassis rectangle contacts a perimeter wall (the sealed box; a
  per-side `wall_setback` out from the tape). Both fails cost `−10`; the banked
  approach shaping is **kept**, not refunded (an earlier refund-on-collision
  version taught the policy that approaching the goal was a trap).
- **success** — whole robot footprint (chassis rectangle) inside the 0.4572 m
  goal disc, **held 10 s**
- **timeout** — 65 s (30 s nominal travel allowance + the 10 s hold requirement + 25 s
  measured margin -- widening the beam-reactive safety standoffs to close a real
  collision made some approaches legitimately more cautious/slower, so the clock
  grows rather than the safety margin shrinking back to fit it), no result

## Simulation

- **`sim/rl/world2d.py`** — the RL training sim. Every training episode uses the
  **frozen hero layout** (`--course random` no longer generates); only one uniform
  cone size varies, widened by the curriculum. `--course heldout` runs
  `generate_course` over unseen seeds `[900k, 1M)` for a generalisation probe;
  `--course hero` is the canonical build. Cones are circles; the arena is a sealed
  coroplast box (walls all four sides, no clutter); the DR factors ride on top.
- **`sim/ros2_ws/.../worlds/arena.sdf`** — the Gazebo world, 14 cone cylinders +
  goal disc, generated by `python sim/gen_arena_sdf.py`.
