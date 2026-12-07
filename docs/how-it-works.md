# How it works

This document explains the project in layers. Each layer adds detail to the one before it. Stop at
whichever layer gives you enough. Layers 0 to 4 use plain language. Layer 5, at the end, is the
technical reference, and it uses the names of the files and the methods.

For a step-by-step walk from one sensor reading to the next wheel command, with pictures drawn by the real
code, see [one-step-explained.md](one-step-explained.md).

![One navigation-cycle overview](figures/step/00_the_loop.png)

---

## Layer 0: one sentence

A small wheeled robot is put down anywhere in a walled arena full of traffic cones, facing any
direction, without being told where it is. It works out where it is, then drives between the cones
to a target circle without touching anything. The platform supports the same task with either a
spinning laser distance sensor or a spinning ultrasonic sensor.

---

## Layer 1: the short version

The robot has one spinning sensor on top. At every moment, the sensor reports the distance to the nearest
object in the direction it is facing. It turns that direction round in a circle, several times a second.

The same robot is run two ways:

- with a **laser distance sensor** (an LDROBOT LD19, about $70), and
- with a **spinning ultrasonic sensor** (an HC-SR04 on a small turning head, about $28 in parts). It sends
  out a pulse of sound and times the echo.

Everything else is the same: the body, the motors, the speed, the arena and the program. Only the sensor
changes.

The robot starts without knowing where it is. It stands still for about a second and a half while the sensor
sweeps round. It compares the sweep with a floor plan of the arena that it was given in advance. From that, it
works out where it is and which way it is facing. Then it drives to the target.

The evaluation records whether each configuration reaches the target without touching a cone or wall.

---

## Layer 2: the overview

### The arena

A rectangle of 20 × 12 ft, with a wall on all four sides. Inside are **14 identical traffic cones** at fixed,
measured positions that are taped down, and a **target circle** 3 ft across near the far end.

### What the robot knows, and what it does not

**It knows in advance:** the shape of the arena, the position of every cone, and where the target is.

**It does not know:** where it has been put down, and which way it is facing. There is no start line and no
guide to line it up.

### The two jobs

1. **"Where am I?"** Turn the stream of distance readings into an estimate of where the robot is and which
   way it faces, and keep that estimate accurate while it moves.
2. **"How do I get there?"** Plan a path between the cones to the target, and follow it.

### Why this is hard

- The sensor looks in **one direction at a time**, so the robot never sees the whole arena at once. It has to
  combine readings taken a moment apart.
- A rectangular room looks **the same when you turn it half a turn (180°)**. The walls alone cannot tell the
  robot which end is which. Only the layout of the cones can.
- The robot's estimate of its own movement **drifts**. Without correction, its position is off by about a foot
  after driving the length of the course. That is enough to clip a cone near the target.

### What is being compared

The laser's beam is about 1° wide, and it bounces back off almost any surface at almost any angle. The
ultrasonic beam is a cone of sound, about 15° to each side. Sound bounces off a slanted surface like light off
a mirror. So it can glance off the sloping side of a cone instead of coming back, and one wide beam can take in
two cones at once. The prediction is that the laser version will finish more runs without touching anything.

### Where the "intelligence" is

There is no neural network or any other part that learns. Two methods that use shapes do the recognising:

- **Wall or cone?** A group of nearby readings is tested against two shapes: a straight line (a wall) and a
  curved arc the width of a cone (a cone). Whichever fits better wins.
- **Which way is forward?** The robot compares its sweep with the known cone layout, from many possible
  positions and directions. The layout is lopsided. So a guess that faces the wrong way predicts a different
  pattern of cone echoes, and it scores worse.

Everything else (tracking the position, correcting drift, planning, steering) is ordinary step-by-step code.

---

## Layer 3: how each piece works

### The body

A chassis with two driven wheels and a free caster wheel at the front. It turns around the rear axle by driving
one wheel faster than the other. On top are the spinning sensor and a Raspberry Pi 4 computer. The LiDAR module
carries a small box of steel nuts, so the robot weighs the same whichever sensor is fitted.

Two sensors track the robot's own movement:

- a **gyro**, which measures how fast the body is turning, and
- **wheel sensors** ("encoders"), which count how far each wheel has turned.

Together they give a running estimate of where the robot is and which way it faces.

### The two distance sensors

Both report one number at a time: the distance to the nearest object in the direction they currently face.

- **Laser:** a beam about 1° wide, accurate to a few centimetres, sweeping round about ten times a second.
- **Ultrasonic:** a cone of sound about 15° to each side, sweeping round about once a second. On the
  slanted side of a cone, the echo comes back from the point where the surface faces the sensor squarely. That
  point can be lower on the cone than the sensor itself.

Each sensor also has a small blind slice pointing straight back at its own mount. For the ultrasonic sensor it is
about 6° wide (the post that holds its angle sensor). For the laser it is a few degrees at most (where its cable
leaves it). The simulation blanks out the same slices.

### Where am I, part one: the start-up sweep

The robot stands still for about 1.5 seconds. It collects a ring of distance readings. Then, for a large grid of
possible positions and directions, it asks: *"If I were here, facing this way, what would each reading be?"* It keeps the
guess whose predictions best match what it measured.

The cone layout is part of the floor plan, so the same search also settles which way is forward. From most positions,
the result is right to within a few centimetres. From an unlucky spot with few cones in view, the match can come back
with low confidence rather than wrong. When that happens, the robot does not set off. It keeps still and sweeps a few
more times. If it is still unsure, it turns part of the way round and looks again from the new angle. Only then does
it drive. Even then it treats low confidence as a sign to drive more carefully (see "The confidence brake" below).

### The drift problem

While driving, the robot adds up its movements: "the wheels rolled this far and the body turned this much, so I am now
here." Small errors build up (a wheel a little smaller than assumed, a small constant error in the gyro). Over the
roughly 18-second drive, the estimate drifts by about a foot, and more through turns. Near the target, where the cones
are close together, a foot of error is enough to steer into a cone.

### Where am I, part two: continuous correction

The robot never lets the drift build up. It keeps the last 1.6 seconds of readings. About three times a second, it runs
a small version of the start-up search, but only over positions within 20 cm and 3° of its current estimate. It nudges
its estimate towards the best match.

The search area is small on purpose. A search of the whole room, from only part of a sweep, often matches the wrong end
of the nearly symmetrical room. A small area can only ever correct small errors, so it cannot jump to the wrong end.

### How do I get there: planning and steering

1. **The planner** lays a grid over the arena. It marks every square too close to a known cone, to a wall, or to any
   obstacle found along the way. Then it finds the shortest open path to the target (using a method called A*). It plans
   again from scratch on every step.
2. **The steering** picks a point on the path a short way ahead and steers towards it (a method called pure pursuit). It
   slows for sharp turns and near the target.

### The close-range safety layer

A small reflex watches only the live distance readings, not the map. If something is very close ahead, it cuts the
speed. If something is close to one side, it slows down but keeps the map-selected steering direction. The planner already keeps clear of every known cone, so this
safety layer only matters if the position estimate slips.

### The confidence brake

The continuous correction also reports how well its estimate matches what the sensor sees. When the match stays poor,
the robot slows down, but never below 85% of its normal speed. That gives the correction time to lock on again. It can
only slow the robot down. It can never steer it.

### One step of the control loop (50 times a second)

1. Read one distance reading from the spinning sensor.
2. Update the estimate of movement from the wheel sensors and the gyro.
3. Decide whether the reading is a wall or a cone, and add any new cone to the map.
4. Apply the continuous correction, to get a position to trust and a confidence score.
5. Plan the path again, and choose a speed and a turn rate (slower if confidence is low).
6. Let the safety layer adjust for anything close right now.
7. Send the speed and the turn rate to the motors.

---

## Layer 4: the simulation, and what keeps it honest

The program was developed and tested in a simulation of this exact robot and arena. A simulation is only useful if its
results carry over to the real robot. So it is built on three rules.

**1. The same code runs in both places.** The code that sees, finds its position, plans and steers, and the robot's
outline, are single shared modules. The simulation imports them from the robot's own code (`src/robot/`). There is no
second copy that could drift apart from the first.

**2. Every physical effect with a known value is modelled directly, not approximated.** For example:

- **The cone shape.** The printed cones narrow from 101.6 mm across at the floor to 30 mm across at the top. The laser
  sees each cone at the width it has at the height of the beam (about 70 mm across at 101 mm). The ultrasonic echo comes
  from the nearest point of the cone's surface inside its beam. Touching is tested part by part, at each part's own
  height. The caster and the wheels meet the cone near the floor, where it is widest.
- **The robot's outline.** The clear plate's real shape (everything on top of it stays inside it), the parts under the
  plate, both drive wheels and the caster. With the ultrasonic sensor fitted, it also includes the full circle that its
  spinning head sweeps.
- **The sensor positions.** Both sensors spin around the same axis, 83.5 mm ahead of the rear axle, 101 mm above the
  floor. The ultrasonic transducer circles 40 mm from that axis.
- **The sensor resolution.** The wheel sensors report whole counts. The gyro reports whole 16-bit steps, through its
  own 44 Hz smoothing filter.
- **The blind slices.** Each sensor's blind slice is measured from the 3D design and used the same way in the
  simulation and on the robot.

`hardware/verify_fit.py` checks that the simulation's sizes (the outline, the sensor positions, the cone shape and the
wheel-sensor resolution) match the 3D design. It fails if any of them drift apart.

**3. Everything that varies is randomised.** Some values differ from build to build, from run to run, or from moment to
moment: sensor noise and dropouts, motor strength, delays, battery sag, floor grip, mounting tolerances and vibration.
These are drawn at random for every simulated run, across ranges from datasheets or from estimates. The robot never sees a
clean world.

### Evaluation modes

The evaluator supports three standard-course modes. `--course random` samples valid unknown
starts on the mapped course; `--course hero` uses one fixed reference start; and `--course
heldout` exercises generated layouts as a stress test. The active navigation stack receives the
mapped course geometry, so held-out layouts are not a generalization benchmark. Use
[`simulation.md`](simulation.md) for the reproducible evaluation workflow.

### Limits

- The real-robot results (2026-12-03 for the LiDAR, 2026-12-06 for the ultrasonic) are in `data/runs.csv` on the Pi. The
  cones were 9 in for the LiDAR runs; for the ultrasonic runs a rolled cardboard tube in each top made them 12 in, for the
  tilted sonar beam. The LiDAR scans at about 10 cm, below the change.
- Several of the random ranges (gyro noise, motor response) come from datasheets or estimates, not from measuring the real
  parts (the ultrasonic beam widths are now measured). They are measured on the built robot, and the ranges are narrowed to match.
  `python -m src.robot.calibrate` covers the drive speed and trim, the wheel-sensor counts and directions, the gyro's
  direction, both sensors' zero angles, and the ultrasonic head's spin rate.
- A few effects depend on the finished arena and can only be measured there: how strongly the paper walls return an
  ultrasonic echo, whether the floor causes stray echoes, and how the caster behaves when the robot starts to turn.
- The method is tied to this arena and this cone layout, by design.
- The wall-or-cone sorter can be fooled by obstacles that are neither. Testing that on purpose is the planned second
  phase ([`experiment-design.md`](experiment-design.md), section 11).

---

The physical build is in [`../BUILD.md`](../BUILD.md).

## Layer 5: technical reference

Every stage is hand-written code that follows fixed rules, with no part that learns. The same modules run on the robot
(`src/robot/policy_runner.py`) and in the simulation (`sim/rl/eval.py`).

### One control step (aiming for 50 per second)

| Stage | Module | Input | Output |
|---|---|---|---|
| Read the beam | `sensors.py` | none | one `(direction in degrees, distance in cm)` reading |
| Tell walls from cones | `perception.py` `classify_scan` | a rolling window of readings | wall segments, and cone estimates `(x, y, radius)` in the robot's frame |
| Redraw and fit the course map | `perception.py` `WorldMap`, `FittedCourseMap` | the reading and corrected position | persistent room-frame dots, then fitted wall lines and equal-radius cone circles |
| Find the position at the start | `localize.py` `SpinLocalizer` | about 1.6 s of readings taken while standing still | `(x, y, heading, confidence)` |
| Correct drift while driving | `localize.py` `TrackingLocalizer` | a rolling window of readings | a small correction to the estimated position |
| Plan and steer | `navigator.py` `Navigator` | the position, fitted wall lines, fitted cone circles, newest reading | a speed and a turn rate `(v, ω)` |

### Known and perceived

Two things are known in advance: the rectangle of the room, and the positions of the 14 cones (`course.CONES_XY`, measured
and taped). The robot's own position is not known. It has to work that out from its sensor readings.

The known cone layout is used in two places:

1. **Settling the room's half-turn symmetry.** A rectangle looks the same after a half-turn (180°). So matching a scan against
   the walls alone cannot tell "facing the target" from "facing away". No movement the robot makes can break the tie either.
   Any movement under one guess produces exactly the readings that the turned guess predicts for the same movement.
   The rectangle's half-turn symmetry makes wall-only localization ambiguous. The cones are not placed
   symmetrically, so including them in the scan match settles the question directly. `SpinLocalizer._predict` casts rays from
   each guessed position against the walls and the cones together. It gives extra weight to short readings, which carry most
   of the cone information.
2. **The planner's map.** `FittedCourseMap` holds the full known layout, so the first plan already avoids every cone on the course.
   The planner uses that pre-made map exactly for the whole run: live readings never add, move or resize an obstacle. They only
   correct the position estimate (`TrackingLocalizer`) and feed the close-range safety layer.

The raw-dot map is redrawn on every step after the IMU-and-wheel pose correction. It is only a measurement record for RANGE 3D:
raw dots never go into the planner.

### Sorting walls from cones

`classify_scan` groups the readings that sit next to each other in direction (it starts a new group at a gap in direction or a
jump in distance). It fits each group with both a line and a circle. A long, flat group that fits a line closely is a wall. A short arc
whose width matches a cone, and that bulges towards the robot more than a line would, is a cone. Anything that fits neither is left
unclassified. It is not planned around, and only the close-range safety layer reacts to it.

A partial or grazing view of a cone, or the jump in distance at a corner of the room, can bend the circle fit into a believable but wrong
cone. The live planner does not turn those individual shape calls into obstacles. It waits for repeated room-frame dots, then fits the existing
course geometry only when the full dot cloud improves it. The raw-beam safety layer remains responsible for anything outside the fixed course map.

### Planning

`Navigator` rebuilds its grid of blocked squares from the fitted wall lines and cone circles and plans again with A* on every control step. The grid is about
87 × 52 squares of 7 cm, so this is cheap, and the plan never goes stale. Each cone is grown by its own radius, by the radius of a circle
around the whole robot about its turning centre (`footprint.bounding_radius`, which includes the ultrasonic head's swept circle when that
sensor is fitted), and by a safety margin.

The path that results avoids every obstacle on the map, which is the whole known course from the first step. (The map used to be
re-fitted to live sensor dots while driving; a misread dot could then add a phantom obstacle or shift a real one, so the planner now
keeps the pre-made map.) The close-range safety layer (the `_REACT_*` logic in `Navigator`) still reads the raw beam directly. It slows, stops, or
stops and turns away only in a close emergency. To follow the path, it steers towards a point a short way ahead (pure pursuit), and slows for sharp turns
and near the target.

### Finding the position

`SpinLocalizer.solve()` finds the `(x, y, heading)` whose predicted readings best match the measured ones. A prediction is a ray cast against
the known map (walls and cones) from where the sensor really was at that reading: 8.35 cm ahead of the axle, along the way the robot faced
at that moment (plus the ultrasonic transducer's 4 cm arm). It checks every guess in the room, every 5 cm and 2°, without scoring them all
one at a time (`scan_match.py`):

- **A range table.** The distance the sensor would read from every point of a 5 cm grid, in every direction (each degree, taking the
  nearest return across the beam), is worked out once per room and saved in `runs/cache/`. Scoring a guess is then 120 look-ups.
- **Branch and bound.** For one heading, every reading points a fixed way, so the table can say exactly the nearest and the farthest
  distance each reading could see from anywhere in a 40 cm square of guesses. That gives the best score any guess in the square could
  possibly get. A square that cannot beat the best score found so far is dropped whole; the rest are split into four, down to single guesses.

So the best guess on that lattice is never missed (`tests/test_scan_match.py` checks this against scoring every guess). The best few
distinct answers are then polished by exact ray casting, to 1 cm and 0.25°. Guesses that are impossible (the axle closer than 12 cm to a
cone's edge; the placement rule keeps it 20 cm away) are not considered.

The confidence is the share of readings within 22 cm of the best guess, times a penalty when the best rival scores within 15% of it. A
rival is a different place (more than 70 cm away) or the same place facing another way (more than 30° apart): near the middle of the room
the half-turn twin is almost the same spot. A near tie gives a confidence of about zero instead of committing to a position that may be wrong.

The start-up does not drive on a low-confidence position if it can help it. Below 0.70 (`localize.STARTUP_CONF_MIN`) the robot takes a
second sweep from the same spot. If it is still unsure, it turns 45° on the spot, measured by the gyro, settles, and sweeps again, up to 8
times. Every reading, including those taken while turning, goes into ONE start-up map at the pose the odometry gives it, and each solve
uses all of it. If it is still below 0.70 after the last turn, it drives on its best guess. The gyro's constant offset is measured once,
before the first sweep, while the robot is still. The simulation and the robot run exactly the same sequence.

`sim/rl/loc_stress.py` tests this start-up on its own, on many starts (including deliberately hard ones next to walls, in corners, next to
cones and near the middle), and sorts every wrong answer into a search miss (the true pose scores higher but was not found) or a genuine
ambiguity (the readings really do fit the wrong pose as well).

**The ultrasonic solves from the middles of its echo arcs** (`SpinLocalizer._arc_middles`, since 2026-12-06). A range-only
sensor with a wide beam hears a wall or a cone over a whole span of angles at almost the same distance, so on a map its readings
draw an *arc of a circle* around the robot, not the line of a wall. Only the middle of each arc points at the thing that
echoed. The start-up therefore groups each run of readings that are close in angle (12° or less apart) and in range (3 cm or
less) into an arc, keeps one reading at its middle, and matches those with a narrow beam. The echo model's beam widths are
measured on the real robot (wall 22°, cone 8°, `sonar_model.py`), not taken from the datasheet. On the real robot this turned
the start-up from settling on the room's mirror image to finding the start spot.

`TrackingLocalizer` runs the same scan match while driving, but only over a small area (±0.20 m and ±3°) around the current correction. It is
refreshed every 14 steps, over the last 1.6 s of readings or so. That area is too small to reach the room's mirror image, so once the start-up has
settled the direction, it stays settled. The control loop waits for each refresh, so its cost matters on the Pi 4: the ultrasonic's
echo model on every reading took 536 ms, and the first real run after the start-up fix ran at 12.9 updates a second instead of 50 and got
lost. The ultrasonic's refresh now uses every third reading and 10 cm steps (48 ms on the Pi; the LiDAR's takes about 225 ms). The
simulation steps a virtual clock, so it cannot see a stall like this: the real run's `controller ran at __ Hz` line is the check. The same match quality feeds a speed limit (`speed_cap_from_conf`). While the match stays poor, it slows
the robot, but never below 85% of its normal speed.
