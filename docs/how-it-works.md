# How it works

This document explains the project in layers. Each layer adds detail to the one
before it; stop at whichever depth you need. It uses plain language throughout.
The technical reference is [`how-it-works.md`](how-it-works.md).

---

## Layer 0: one sentence

A small wheeled robot is set down anywhere in a walled arena full of traffic
cones, facing any direction, with no information about where it is; it works out
its own position and drives between the cones to a goal circle without touching
anything. The experiment runs it with a spinning laser range-finder and then
with a spinning ultrasonic sensor, to measure which sensor does the job better.

---

## Layer 1: the short version

The robot has one spinning sensor on top. At every instant the sensor reports the
distance to the nearest object in the direction it is facing, and it sweeps that
direction around in a circle several times a second.

The same robot is run two ways:

- with a **laser range-finder** (an LDROBOT LD19, about $70), and
- with a **spinning ultrasonic sensor** (an HC-SR04 on a small turret, about $28
  in parts), which sends out a sound pulse and times the echo.

Everything else is identical: body, motors, speed, arena, and code. Only the
sensor changes.

The robot starts with no position information. It holds still for about a second
and a half while the sensor sweeps, compares the sweep with a floor plan of the
arena it was given in advance, and from that works out where it is and which way
it is facing. Then it drives to the goal.

The experiment counts how often each version reaches the goal without touching
a cone or a wall.

---

## Layer 2: the overview

### The arena

A 20 × 12 ft rectangle, walled on all four sides. Inside are **14 identical
traffic cones** at fixed, measured, taped-down positions, and a **goal circle**
3 ft across near the far end.

### What the robot knows, and what it doesn't

**Known in advance:** the shape of the arena, the position of every cone, and
where the goal is.

**Unknown:** where the robot has been placed and which way it is facing. There is
no start line and no alignment jig.

### The two jobs

1. **"Where am I?"** Turn the stream of distance readings into an estimate of
   position and heading, and keep that estimate accurate while moving.
2. **"How do I get there?"** Plan a path between the cones to the goal and
   follow it.

### Why this is hard

- The sensor looks in **one direction at a time**, so the robot never sees the
  whole arena at once. It has to combine readings taken a moment apart.
- A rectangular room looks **the same when rotated 180°**. The walls alone
  cannot tell the robot which end is which; only the cone layout can.
- The robot's estimate of its own motion **drifts**. Without correction, its
  position estimate is off by about a foot after driving the length of the
  course, which is enough to clip a cone near the goal.

### What is being compared

The laser's beam is about 1° wide and reflects off almost any surface at almost
any angle. The ultrasonic beam is a cone of sound roughly 15° to each side. Sound
reflects like light off a mirror, so it can glance off a cone's slanted face
instead of returning, and one wide beam can take in two cones at once. The
hypothesis is that the laser build will complete more runs without contact.

### Where the "intelligence" is

There is no neural network or other learned component. Two geometric methods do
the recognising:

- **Wall or cone?** A cluster of nearby readings is tested against two shapes: a
  straight line (a wall) and a circular arc the width of a cone (a cone).
  Whichever fits better wins.
- **Which way is forward?** The robot compares its sweep with the known cone
  layout at many candidate positions and headings. The layout is not symmetric,
  so a candidate facing the wrong way predicts a different pattern of cone
  echoes and scores worse.

Everything else (tracking position, correcting drift, planning, steering) is
ordinary step-by-step code.

---

## Layer 3: how each piece works

### The body

A two-wheel-drive chassis with a free caster at the front. It turns about the
rear axle by driving one wheel faster than the other. On top are the spinning
sensor and a Raspberry Pi 4 computer. The LiDAR module carries a small box of
steel nuts, so the robot weighs the same whichever sensor is fitted.

Two sensors track the robot's own motion:

- a **gyro**, which measures how fast the body is rotating, and
- **wheel encoders**, which count how far each wheel has turned.

Together they give a running estimate of position and heading.

### The two range sensors

Both report one number at a time: the distance to the nearest object in the
direction they currently face.

- **Laser:** a beam about 1° wide, accurate to a few centimetres, sweeping about
  ten times a second.
- **Ultrasonic:** a cone of sound about 15° to each side, sweeping about 1.25
  times a second. On the slanted side of a cone the echo returns from the point
  where the surface faces the sensor squarely, which can be lower on the cone
  than the sensor itself.

Each sensor also has a small blind slice pointing straight back at its own
mount: about 7.5° for the ultrasonic (the post that holds its angle encoder) and
a degree or two for the laser (where its cable exits). The simulator blanks the
same slices.

### Where am I, part one: the startup sweep

The robot does not move for about 1.5 seconds. It collects a ring of distance
readings, then asks, for a large grid of candidate positions and headings: *"If
I were here, facing this way, what would each reading be?"* It keeps the
candidate whose predictions best match what it measured.

Because the cone layout is part of the floor plan, the same search settles
which way is forward. From most positions the result is accurate to within a
few centimetres. From an unlucky spot with few cones in view, the match can come
back low-confidence rather than wrong. The robot then doesn't set off: it keeps
still and sweeps a few more times, and if it is still unsure, turns part of the
way round and looks again from the new angle. Only then does it drive, and
it still treats low confidence as a signal to drive more cautiously (see "The
confidence brake" below).

### The drift problem

While driving, the robot adds up its motion: "the wheels rolled this far and the
body turned this much, so I am now here." Small errors (a wheel slightly smaller
than assumed, a slight gyro bias) accumulate. Over the roughly 18-second drive
the estimate drifts by about a foot, more through turns. Near the goal, where
cones are close together, a foot of error is enough to steer into a cone.

### Where am I, part two: continuous correction

The robot never lets the drift build up. It keeps the last 1.6 seconds of
readings and, about three times a second, runs a small version of the startup
search: only positions within 20 cm and 3° of its current estimate. It
nudges its estimate toward the best match.

The search window is deliberately small. A full-room search from a partial sweep
often matches the wrong end of the near-symmetric room; a small window can only
ever correct small errors, so it cannot jump to the wrong end.

### How do I get there: planning and steering

1. **The planner** lays a grid over the arena, marks every cell too close to a
   known cone, a wall, or any obstacle detected along the way, and finds the
   shortest open path to the goal (the A* algorithm). It replans from scratch
   every control step.
2. **The steering** picks a point on the path a short distance ahead, steers
   toward it (pure pursuit), and slows for sharp turns and near the goal.

### The reactive guard

A small reflex watches only the live distance readings, not the map. If
something is very close ahead, it cuts speed; if something is close to one side,
it steers away. The planner already keeps clear of every known cone, so this
guard only matters if the position estimate slips.

### The confidence brake

The continuous correction also reports how well its estimate matches what the
sensor sees. When the match stays poor, the robot slows to no less than 85% of
normal speed, giving the correction time to re-lock. It can only slow the robot
down, never steer it.

### One control step (50 times a second)

1. Read one distance sample from the spinning sensor.
2. Update the motion estimate from the encoders and gyro.
3. Classify the reading as wall or cone, and add any new cone to the map.
4. Apply the continuous correction to get a trusted position and a confidence
   score.
5. Replan the path and choose a speed and turn rate, slower if confidence is low.
6. Let the reactive guard adjust for anything close right now.
7. Send the speed and turn rate to the motors.

---

## Layer 4: the simulator, and what keeps it honest

The controller was developed and tested in a simulator of this exact robot and
arena. A simulator is only useful if its results carry over to the real robot,
so it is built on three rules.

**1. The same code runs in both places.** The perception, localisation,
planning, and steering code, and the robot's outline, are single shared modules
that the simulator imports from the robot's own source (`src/robot/`). There is
no parallel reimplementation to drift apart.

**2. Every physical effect with a known value is modelled directly, not
approximated.** Examples:

- **Cone shape.** The printed cones taper from 101.6 mm at the floor to 30 mm at
  the top. The laser sees each cone at the radius it has at the beam's height
  (about 36 mm at 95 mm). The ultrasonic echo comes from the nearest point of
  the cone's surface inside its beam. Contact is tested part by part at each
  part's own height: the caster and wheels meet the cone near the floor, where it
  is widest.
- **The robot's outline.** The deck, both drive wheels, the caster, and, with
  the ultrasonic fitted, the full circle its spinning head sweeps.
- **Sensor positions.** Both sensors spin about the same axis, 88 mm ahead of
  the rear axle; the ultrasonic transducer orbits 40 mm from that axis.
- **Sensor resolution.** Wheel encoders report whole counts; the gyro reports
  whole 16-bit steps through its on-chip 44 Hz filter.
- **Self-occlusion.** Each sensor's blind slice is measured from the CAD and
  applied identically in the simulator and on the robot.

`hardware/verify_fit.py` checks that the simulator's geometry (outline, sensor
positions, cone taper, encoder resolution) matches the CAD parameters, and fails
if any of them drift.

**3. Everything that varies is randomised.** Values that differ between builds,
runs, or moments (sensor noise and dropout, motor strength, latency, battery
sag, floor friction, mounting tolerances, vibration) are drawn at random every
simulated run, across datasheet or estimated ranges. The robot never sees a
clean world.

### Results

All figures come from the simulator running the robot's own code, with every
randomised factor on.

| Test | LiDAR | Ultrasonic | What it measures |
|---|---|---|---|
| **Placed anywhere** (`--course random`) | **197/200 cleared (98.5%)**; 0 cone contacts, 2 wall contacts, 1 timeout (mean closest approach 17.0 cm) | **199/200 cleared (99.5%)**; 0 cone contacts, 0 wall contacts, 1 timeout (mean closest approach 17.7 cm) | The real protocol: started anywhere by the placement rule, any heading. This is the prediction for the 60 real runs. |
| **Fixed start** (`--course hero`) | **60/60 cleared** (mean closest approach 20.4 cm) | **60/60 cleared** (mean closest approach 20.4 cm) | One fixed start pose, as a reference. |
| **Different cone layout** (`--course heldout`) | ~5% | ~5% | A layout the robot was not given; measured before the Session 6 corrections. |

These were produced on 2026-10-02 with the printed parts' real outline and each
sensor's real data timing (the Layer 4 rules above). Both sensors
clear the fixed start every time and finish within 1 point of each other when
placed anywhere. The ultrasonic's ping thread pairs each range with the rotor
bearing at the moment of the ping, so the timing does not blur the map.

The "different cone layout" test uses a cone arrangement the robot was not given.
It fails almost every time because the planner and the localiser both rely on the
known, taped-down cone positions; handed the wrong map, they are working from
false information. The real arena has one fixed layout, so this is a deliberate
scope limit, not a defect.

### Limitations

- All results so far are from simulation.
- Several randomised ranges (gyro noise, motor response, ultrasonic beam width)
  come from datasheets or estimates, not measurements of the actual parts. They
  are measured on the built robot and the ranges narrowed to match.
  `python -m src.robot.calibrate` covers drive speed and trim, encoder counts and
  directions, the gyro's direction, both sensors' zero angles, and the turret's
  spin rate.
- A few effects depend on the finished arena and can only be measured there:
  how strongly the paper walls return an ultrasonic echo, whether the floor
  produces stray echoes, and how the caster behaves when the robot starts
  turning.
- The approach is tied to this arena and this cone layout, by design.
- The wall/cone classifier can be fooled by obstacles that are neither. Testing
  that deliberately is the planned second phase
  ([`experiment-design.md`](experiment-design.md) §11).

---

Further reading: the pipeline in technical detail is [`how-it-works.md`](how-it-works.md);
every approach tried, including a retired neural-network stage, is
[`iteration-history.md`](iteration-history.md); the physical build is
[`../BUILD.md`](../BUILD.md).

## Layer 5: technical reference

Every stage is deterministic, hand-written code with no learned component. The same
modules run on the robot (`src/robot/policy_runner.py`) and in the simulator
(`sim/rl/eval.py`).

### One control step (50 Hz target)

| Stage | Module | Input | Output |
|---|---|---|---|
| Read the beam | `sensors.py` | — | one `(bearing_deg, range_cm)` sample |
| Classify wall vs. cone | `perception.py` `classify_scan` | a rolling window of samples | wall segments and `(x, y, radius)` cone estimates, robot frame |
| Update the cone map | `perception.py` `ConeMap` | classified cones and the current pose | a persistent room-frame list of cones, seeded with the known layout and extended with anything new |
| Localise at startup | `localize.py` `SpinLocalizer` | ~1.6 s of samples taken while stationary | `(x, y, yaw, confidence)` |
| Correct drift while driving | `localize.py` `TrackingLocalizer` | a rolling window of samples | a small correction to the odometry pose |
| Plan and steer | `navigator.py` `Navigator` | pose, cone list, latest sample | speed and turn rate `(v, ω)` |

### Known versus perceived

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

### Classification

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

### Planning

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

### Localisation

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
