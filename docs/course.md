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

10 in (0.254 m) base diameter, 18 in (0.4572 m) tall. Colours on the map are IDs
only; the real cones are all one colour. Place each base centre on its mark and
**draw around it on tape** so it always goes back exactly.

The cones are 3D-printed from your own design — STLs go in
[`../hardware/cones/`](../hardware/cones/) (see the README there). The dimensions
above are the spec; the shape above the base is not a controlled variable.

| # | X | Y | | # | X | Y |
|--:|--:|--:|---|--:|--:|--:|
| 1 | 15′5″ (4.70) | 9′10″ (3.00) | | 8 | 3′9″ (1.14) | 8′0″ (2.44) |
| 2 | 10′9″ (3.28) | 10′0″ (3.05) | | 9 | 17′6″ (5.33) | 4′8″ (1.42) |
| 3 | 16′2″ (4.93) | 1′9″ (0.53) | | 10 | 8′2″ (2.49) | 9′7″ (2.92) |
| 4 | 16′3″ (4.95) | 6′5″ (1.96) | | 11 | 14′11″ (4.55) | 3′7″ (1.09) |
| 5 | 1′11″ (0.58) | 2′7″ (0.79) | | 12 | 7′2″ (2.18) | 2′9″ (0.84) |
| 6 | 12′0″ (3.66) | 4′11″ (1.50) | | 13 | 5′4″ (1.63) | 1′11″ (0.58) |
| 7 | 13′2″ (4.01) | 7′5″ (2.26) | | 14 | 6′6″ (1.98) | 7′7″ (2.31) |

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

## Reward (RL training only — the physical score is collision + clearance from video)

Built so no non-success trajectory nets a positive return (see `docs/rl.md` for
the full rationale):

| term | value | weight |
|---|---|--:|
| approach | `prev_dist_to_goal − dist_to_goal` (potential shaping), **always kept, never refunded** — telescopes to net goalward progress; closed loop ≈ 0, stall-timeout negative, dominated by a success | 6.0 |
| success | one-shot, when the whole footprint has been inside the goal disc for 0.5 s | 100.0 |
| contact | one-shot at episode end — chassis rectangle touches a cone **or** a perimeter wall | −10.0 |
| time | every step (tiny; the real cost of stalling is the unrecovered approach shaping) | −0.002 |
| idle | every step nearly stopped **and not** in the goal disc — makes freezing the worst outcome | −0.06 |
| in-goal ratchet | each step `hold_steps` reaches a new episode max (caps at `hold_req × 0.40`) | +0.40 |
| enter | one-shot, first step the footprint is inside the goal disc this episode | +12.0 |
| hold-centring | every step the whole footprint is in the disc: `0.15·(1 − dist_to_centre/goal_r)` — dense, and what makes "plopped already in the goal" net-positive from step 1 | 0.15 |
| action smoothness | `−Σ(Δaction)²`, skipped on step 1 | 0.01 |

See `sim/rl/env.py` (the `W_*` constants) for the authoritative values and
`sim/rl/check_reward.py` for the executable proof of every non-farmability
property below.

## Success / fail

- **fail** — chassis rectangle contacts a cone
- **fail** — chassis rectangle contacts a perimeter wall (the sealed box; a
  per-side `wall_setback` out from the tape). Both fails cost `−10`; the banked
  approach shaping is **kept**, not refunded (an earlier refund-on-collision
  version taught the policy that approaching the goal was a trap).
- **success** — whole robot footprint (chassis rectangle) inside the 0.4572 m
  goal disc, **held 0.5 s**
- **timeout** — 30 s, no result (shaping kept → return = bounded net progress toward the goal)

## Simulation

- **`sim/rl/world2d.py`** — the RL training sim. Every training episode uses the
  **frozen hero layout** (`--course random` no longer generates); only one uniform
  cone size varies, widened by the curriculum. `--course heldout` runs
  `generate_course` over unseen seeds `[900k, 1M)` for a generalisation probe;
  `--course hero` is the canonical build. Cones are circles; the arena is a sealed
  coroplast box (walls all four sides, no clutter); the DR factors ride on top.
- **`sim/ros2_ws/.../worlds/arena.sdf`** — the Gazebo world, 14 cone cylinders +
  goal disc, generated by `python sim/gen_arena_sdf.py`.
