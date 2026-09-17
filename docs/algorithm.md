# The algorithm — classical perception → localize → plan

> **This replaces `rl.md`.** There is no neural network, no training step, and
> no ONNX export anywhere in this pipeline any more. Every stage below is
> ordinary step-by-step code. Plain-language walkthrough:
> [`how-it-works.md`](how-it-works.md); every approach tried, including the
> retired NN hybrid and the disambiguating-test-move dead end, with results:
> [`iteration-history.md`](iteration-history.md).

## The pipeline, one control tick (~50 Hz target)

| stage | where | input | output |
|---|---|---|---|
| read the beam | `src/robot/sensors.py` | — | one `(bearing_deg, range_cm)` sample |
| classify wall vs. cone | `src/robot/perception.py` `classify_scan` | a rolling window of raw samples | wall segments + `(x, y, radius)` cone estimates, EGO frame |
| accumulate the cone map | `src/robot/perception.py` `ConeMap` | classified cone detections + current pose | a persistent room-frame `[(x, y, radius), ...]` list, seeded from the known course layout at t=0, growing with anything new |
| localize (once, at startup) | `src/robot/localize.py` `SpinLocalizer` | ~1.6 s of stationary beam samples | resolved `(x, y, yaw, confidence)` |
| localize (continuously, while driving) | `src/robot/localize.py` `TrackingLocalizer` | a rolling beam window | a small drift-correction transform, low-passed in |
| plan + steer | `src/robot/navigator.py` `Navigator` | pose + live cone list + raw beam | `(v, ω)` |

## Why the known cone map is used directly, not rediscovered blind

Two things are genuinely known ahead of time, and used as such: the room
rectangle (walls) and the 14-cone layout (`course.CONES_XY`, measured and
taped). Cone **positions** are known; that is different from telling the
robot **where it is** — it still has to work that out from geometry alone
(`course.py`'s frame doc; the vault has the original hard line on this: *"I am
not telling it where it is. It has to figure that out itself."*).

The known map earns its keep in two places:

1. **Breaking the room's 180° symmetry.** A wall-only rectangle is exactly
   symmetric under a 180° rotation about its centre — no scan-match against
   walls alone can ever tell "facing the goal" from "facing away from it," and
   critically, **no self-generated motion can break that tie either**: an
   attempt to resolve it with a short deliberate test-move was built, tested,
   and proved (both algebraically and numerically, to 1e-15) to be
   mathematically incapable of working — any hypothesis and its 180°-flipped
   twin predict *identical* ranges under any body-frame motion, because the
   ambiguity is a symmetry of the whole rectangle-plus-own-frame-motion group,
   not just the static scan. See iteration-history for the full writeup. The
   14 known cones are **not** placed symmetrically, so folding them into the
   same raycast map breaks the tie directly, during the match itself — this
   is exactly what `SpinLocalizer._predict` does (wall-or-cone-whichever-is-
   nearer, per ray, with close returns weighted up as the disambiguating
   signal).
2. **Seeding the planner.** `perception.ConeMap` is seeded with the full known
   layout at the start of every run, so the plan is provably collision-free
   against the whole course from step one — not just whatever's been driven
   past so far.

## What's still genuinely perceived, not known

`perception.classify_scan` and `ConeMap.feed` keep running every step,
classifying the live beam and folding anything new into the map — including
anything that ISN'T one of the 14 known cones. This is what makes the system
robust to (and testable against) the real-world stress conditions that
weren't part of the known course: a dropped prop, a shifted cone, fog,
dangling strings, anything geometrically new. The perception pipeline is
exercised for real in that phase, even though it's "redundant" against the
known-map baseline in a clean sim run.

`perception.classify_scan`'s method: cluster contiguous angular returns
(break on a bearing gap or a range jump); fit each cluster to both a straight
line and a circle; a long, flat, low-residual cluster is a wall, a short arc
whose width matches the known physical cone diameter and that bulges closer
than a line fit predicts is a cone; anything that fits neither cleanly is
left unclassified and only ever caught by the reactive layer below, never
planned around.

A partial/grazing view of a real cone (or a room corner's range
discontinuity) can still bias the circle fit into a plausible-looking but
wrong "new cone" call. `ConeMap.seed()` reconciles this against the known
map before trusting it: a live detection close enough to an already-known
cone snaps to it (adds a hit, never moves it) instead of spawning a
duplicate, and anything within `cone_wall_margin_m` (0.3 m) of a wall is
rejected outright — no legal cone can ever be that close. See
iteration-history's Session 5 for the failure mode this closed.

## The planner's guarantee, stated honestly

`Navigator` rebuilds its occupancy grid from the live cone list and replans
with A* **every single control step** (the grid is small — ~87×52 cells at
0.07 m resolution — so this is computationally trivial; there is no reason to
let the plan go stale on a timer). The plan is **provably collision-free
against every obstacle currently on the map** — which, since the map starts
seeded with the full known course, means provably collision-free against the
whole course from step one in a clean run. It is not a claim that nothing can
ever go wrong: a genuinely new, unclassified, or mis-sensed obstacle is only
caught by the beam-reactive layer (`Navigator`'s `_REACT_*` logic — a
last-resort speed/steer reflex driven off the raw beam, independent of the
map or the classifier). That layered honesty — guaranteed against the known
map, best-effort plus a reactive backstop against the unknown — is the actual
point of the current experiment: see `experiment-design.md`.

## Localization detail

`SpinLocalizer.solve()` does a brute-force Monte-Carlo scan match: a coarse
grid of `(x, y, yaw)` hypotheses over the whole room (~12k poses), each
scored by how well a raycast against the known map (walls + 14 cones)
predicts the measured returns, followed by two rounds of local refinement
around the best hit. Confidence folds in the inlier fraction and the margin
over the best spatially-distinct rival — a near-tie (the cone layout didn't
happen to break the symmetry cleanly from this vantage) reports low rather
than handing the navigator a confident wrong seed.

`TrackingLocalizer` runs continuously during the drive: the same scan-match
machinery, but bounded to a small box (±0.20 m / ±3°) around the current
correction, refined every 14 steps over a rolling ~1.6 s beam window. The
bounded box can only ever shave off dead-reckoning drift — it cannot reach
the room's mirrored end, so once startup localization has resolved the
correct orientation, it stays resolved for the rest of the run.

## Results

See `docs/how-it-works.md` for the plain-language numbers and
`docs/iteration-history.md` for the retirement of the NN hybrid and the
disambiguating-test-move dead end.
