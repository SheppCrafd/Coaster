# The algorithm: perception, localisation, planning

Every stage below is deterministic, hand-written code; there is no learned
component. The same modules run on the robot (`src/robot/policy_runner.py`) and
in the simulator (`sim/rl/eval.py`). Plain-language walkthrough:
[`how-it-works.md`](how-it-works.md). Approaches tried along the way:
[`iteration-history.md`](iteration-history.md).

## One control step (50 Hz target)

| Stage | Module | Input | Output |
|---|---|---|---|
| Read the beam | `sensors.py` | — | one `(bearing_deg, range_cm)` sample |
| Classify wall vs. cone | `perception.py` `classify_scan` | a rolling window of samples | wall segments and `(x, y, radius)` cone estimates, robot frame |
| Update the cone map | `perception.py` `ConeMap` | classified cones and the current pose | a persistent room-frame list of cones, seeded with the known layout and extended with anything new |
| Localise at startup | `localize.py` `SpinLocalizer` | ~1.6 s of samples taken while stationary | `(x, y, yaw, confidence)` |
| Correct drift while driving | `localize.py` `TrackingLocalizer` | a rolling window of samples | a small correction to the odometry pose |
| Plan and steer | `navigator.py` `Navigator` | pose, cone list, latest sample | speed and turn rate `(v, ω)` |

## Known versus perceived

Two things are known in advance: the room rectangle and the positions of the
14 cones (`course.CONES_XY`, measured and taped). The robot's own position is
not known; it has to work that out from its sensor readings.

The known cone layout is used in two places:

1. **Resolving the room's 180° symmetry.** A rectangle looks identical after a
   180° rotation, so matching a scan against the walls alone cannot tell
   "facing the goal" from "facing away". No motion the robot makes can break the
   tie either: any movement under one hypothesis produces exactly the readings
   the rotated hypothesis predicts for the same movement
   ([`iteration-history.md`](iteration-history.md) gives the proof and the
   numerical check). The cones are not placed symmetrically, so including them
   in the scan match resolves the ambiguity directly. `SpinLocalizer._predict`
   ray-casts each candidate pose against walls and cones together and weights
   close returns, which carry most of the cone information, more heavily.
2. **Seeding the planner.** `ConeMap` starts every run with the full known
   layout, so the first plan already avoids every cone on the course.

The classifier and cone map still run every step. Anything the classifier
recognises as a new cone, including an obstacle that is not one of the 14, is
added to the map and planned around. This is what the planned stress-test phase
([`experiment-design.md`](experiment-design.md) §11) exercises.

## Classification

`classify_scan` groups returns that are contiguous in bearing (breaking on a
bearing gap or a range jump) and fits each group with both a line and a circle.
A long, flat, low-residual group is a wall. A short arc whose width matches a
cone and that bulges toward the robot more than a line fit predicts is a cone.
Anything that fits neither is left unclassified: it is not planned around, and
only the reactive layer responds to it.

A partial or grazing view of a cone, or the range discontinuity at a room
corner, can bias the circle fit into a plausible but wrong cone. `ConeMap`
checks each detection against the known map before accepting it: a detection
close to a known cone is merged into it (adding a hit, never moving it), and
anything within 0.3 m of a wall is rejected, since no real cone is placed that
close.

## Planning

`Navigator` rebuilds its occupancy grid from the current cone list and replans
with A* every control step. The grid is about 87 × 52 cells at 7 cm, so this is
cheap, and the plan never goes stale. Each cone is inflated by its radius, the
robot's bounding radius about the turn centre (`footprint.bounding_radius`,
which includes the ultrasonic head's swept circle when that sensor is fitted),
and a safety margin.

The resulting path is collision-free against every obstacle on the map, which
from the first step includes the whole known course. It is not collision-free
against obstacles the map does not contain. For those, a reactive layer
(`Navigator`'s `_REACT_*` logic) reads the raw beam, independent of the map and
the classifier, and slows, stops, or steers away when something is close.
Following the path uses pure-pursuit steering toward a point a short distance
ahead, slowing for sharp turns and near the goal.

## Localisation

`SpinLocalizer.solve()` scores a coarse grid of about 12,000 `(x, y, yaw)`
hypotheses covering the whole room by how well a ray cast against the known map
(walls and cones) predicts the measured ranges, then refines around the best
hypothesis twice. Its confidence combines the fraction of readings that fit and
the margin over the best rival hypothesis in a different place. A near-tie
reports low confidence instead of committing to a possibly wrong pose.

Startup does not drive on a low-confidence pose. Below a confidence of 0.5
(`localize.STARTUP_CONF_MIN`; wrong poses score about 0.0-0.05, right ones about
0.9), the robot stays still and adds up to three more sweeps to the same match.
If that still isn't enough, it turns about 70° in place on the gyro, settles, and
scans again, up to twice, so the sensor samples the room along new bearings;
earlier solutions are carried through the turn by odometry and the most confident
one is kept. The gyro bias is measured once, before the first sweep, while the
robot is still. Simulator and robot run the identical sequence.

`TrackingLocalizer` runs the same scan match while driving, restricted to a
small window (±0.20 m, ±3°) around the current correction and refreshed every
14 steps over the last ~1.6 s of samples. The window is too small to reach the
room's mirror image, so once startup has resolved the orientation it stays
resolved. The same match quality feeds a speed governor
(`speed_cap_from_conf`) that slows the robot, to no less than 85% of normal
speed, while the match stays poor.

## Results

Simulated results and what they predict for the real runs are in
[`simulation.md`](simulation.md#results).
