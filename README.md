# LiDAR vs. ultrasonic: obstacle avoidance on one robot

A controlled experiment comparing two obstacle sensors on the same small robot:
a 360° time-of-flight **LiDAR** (LDROBOT LD19) and a 360° **spinning ultrasonic
turret** (an HC-SR04 on a servo-driven rotor). Both are spinning single-beam
scanners, so the only thing that changes between the two conditions is the
transducer.

> **Question.** How does sensor type affect an autonomous robot's ability to
> navigate a cone course without contact?
>
> **Hypothesis.** The LiDAR's narrow (~1°) light beam reflects off almost any
> surface. The ultrasonic sensor's wide (~15° half-angle) sound beam can glance
> off a cone's slanted face and can straddle two cones at once. The LiDAR build
> should therefore complete more runs without contact, with larger clearances.

## The experiment

- **One independent variable: the sensor.** The robot, code, speed, and course
  are identical for every run. The sensor module slides onto a shared front
  mount held by one screw.
- **One fixed course.** A 20 × 12 ft walled arena with 14 identical printed
  cones and a goal disc at the far end ([`docs/course.md`](docs/course.md)).
- **60 scored runs:** 30 per sensor, alternating sensor every run, scored blind
  from overhead video ([`docs/procedure.md`](docs/procedure.md)).
- **Blind start.** The robot is placed anywhere in the arena at any heading and
  must work out where it is before driving.

Full design, statistics plan, and threats to validity:
[`docs/experiment-design.md`](docs/experiment-design.md).

## How the robot drives

The controller is classical and deterministic; the same code runs on both
builds and in the simulator.

1. **Perceive.** A geometric classifier separates wall returns from cone returns
   in the spinning `(bearing, range)` stream.
2. **Localise.** At startup the robot spins in place and matches its scan
   against the known room and cone map. The cone layout is asymmetric, which
   also resolves the room's front/back ambiguity. A continuous scan match then
   corrects odometry drift for the rest of the run.
3. **Plan and steer.** An A* path, replanned every control step against the
   known and newly detected cones, is followed with pure-pursuit steering. A
   short-range reactive layer slows or stops the robot if the beam shows
   something close.

Plain-language walkthrough: [`docs/how-it-works.md`](docs/how-it-works.md).
Technical detail: [`docs/algorithm.md`](docs/algorithm.md). Every approach tried
along the way, with results: [`docs/iteration-history.md`](docs/iteration-history.md).

## Simulation

A 2-D simulator (`sim/rl/`) models the robot, both sensors, and the course from
the same dimensions the printed parts are built from (`hardware/params.py`),
and runs the robot's own perception, localisation, and navigation code. Every
physical effect with a known value is modelled directly: tapered cones seen at
the sensor's height, the ultrasonic head's swept circle, encoder and gyro
resolution, self-occlusion by the sensor mounts. Effects that vary between
builds or runs (sensor noise, motor gain, latency, battery sag, floor friction)
are randomised across datasheet or estimated ranges, to be narrowed once the
parts are measured.
`hardware/verify_fit.py` checks that the simulator's geometry matches the CAD.
Current results and how to reproduce them: [`docs/simulation.md`](docs/simulation.md)
and [`docs/commands.md`](docs/commands.md).

## Budget

**$297.05 delivered, against a $300 cap** for the robot, both sensors, and the
arena. Parts list with verified links and backups:
[`docs/bill-of-materials.md`](docs/bill-of-materials.md).

## Repository layout

```
BUILD.md                  step-by-step checklist from parts order to finished experiment
docs/
  experiment-design.md    question, variables, controls, statistics plan
  bill-of-materials.md    parts, prices, verified links
  build-guide.md          wiring, Raspberry Pi setup, subsystem tests
  wiring.html             wiring diagram and per-subsystem connection tables
  procedure.md            arena setup, per-run protocol, scoring
  course.md               the cone course: footprint, cone positions, goal, rules
  how-it-works.md         plain-language explanation of the whole system
  algorithm.md            perception, localisation, and planning in detail
  simulation.md           the simulator, what it models, and its results
  commands.md             commands to evaluate, view, and reproduce results
  iteration-history.md    approaches tried, with results
  safety.md               laser class, battery handling, moving-robot safety
hardware/
  params.py               every dimension of the robot, in one place
  generate.py             builds the printable STLs into hardware/stl/
  verify_fit.py           fit, clearance, and sim-vs-CAD checks -> FIT_REPORT.md
  stl/                    printable parts, including the course cones
src/robot/                code that runs on the robot's Raspberry Pi
  policy_runner.py        the deploy loop: perceive, localise, plan, drive at 50 Hz
  perception.py           wall/cone classification and the cone map
  localize.py             startup self-location and continuous drift correction
  navigator.py            A* planning, pure-pursuit steering, reactive layer
  footprint.py            the robot's outline, shared with the simulator
  course.py               the course's fixed numbers: cones, goal, bounds, timeout
  sensors.py              LiDAR and ultrasonic drivers behind one interface
  odometry.py             gyro heading and wheel-encoder speed
  calibrate.py            interactive calibration of every tunable constant
  run_trial.py            runs one trial and appends a row to data/runs.csv
sim/
  rl/world2d.py           the 2-D physics and sensor simulator
  rl/eval.py              runs the robot's pipeline for N simulated episodes
  rl/view_web.py          renders simulated episodes as an HTML playback page
  domain_randomization.py the randomised physical factors and their ranges
  ros2_ws/                Gazebo Harmonic + ROS 2 package (not yet updated for
                          the current controller)
analysis/analyze.py       statistics and charts from data/runs.csv
data/runs.csv             the run log
```

## Getting started

Work through [`BUILD.md`](BUILD.md) from Phase 0. Order the LiDAR first; it has
the longest shipping time.
