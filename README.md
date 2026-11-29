# LiDAR vs. ultrasonic: which sensor helps a robot avoid obstacles better?

This project tests two kinds of distance sensor on the same small robot:

- **LiDAR** measures distance with a spinning laser. The model here is the LDROBOT LD19.
- **Ultrasonic** measures distance with sound, like a bat. The model here is the HC-SR04,
  turned by a small motor so it can look all the way round, just as the LiDAR does.

Both sensors spin and measure one direction at a time. So the only thing that differs
between the two test conditions is how the sensor measures distance.

**Start here:** open [`BUILD.md`](BUILD.md) and work through it from Phase 0. It is a
checklist that takes you from ordering parts to a finished write-up, and it assumes no
experience. Order the LiDAR first, because it takes the longest to arrive.

## The experiment

- **Only one thing changes: the sensor.** The robot, the program, the speed and the course
  are the same for every run. A sensor module drops onto the front of the robot and is
  held by two clips, and its wiring plugs itself in, so swapping it needs no tools.
- **One fixed course.** Before scored data, choose and freeze either the 20 × 12 ft, 14-cone
  course or the 10 × 6 ft, 7-cone mini course. Both sensor conditions use the same one
  ([course procedure](docs/procedure.md#the-course), [mini-course guide](docs/mini-course.md)).
- **60 scored runs:** 30 for each sensor, switching sensor on every run. The runs are scored
  from video by someone who does not know which sensor was used
  ([`docs/procedure.md`](docs/procedure.md)).
- **The robot starts anywhere.** You put it down at any spot and any direction. It has to
  work out where it is before it drives.

The full plan, the maths for comparing the results, and the weak points of the design are in
[`docs/experiment-design.md`](docs/experiment-design.md).

## How the robot drives

The robot's program is written by hand, with fixed rules. It does not learn. The same program
runs on both sensors and in the computer simulation. Each time it updates (50 times a second),
it does three things:

1. **See.** It sorts the readings into "wall" and "cone".
2. **Know where it is.** At the start, the robot turns on the spot and compares what it sees
   with a stored map of the room and the cones. The cones are laid out in a lopsided pattern,
   so the robot can tell which way round the room is. While it drives, it keeps checking
   the map, so small errors in its wheel counts do not add up.
3. **Plan and steer.** It finds a path to the target that avoids the cones, and steers along
   it. It re-plans on every update. If something shows up very close, it slows down or stops.

A plain-English explanation, with the technical detail at the end:
[`docs/how-it-works.md`](docs/how-it-works.md). Every approach that was tried along the way,
with results: [`ITERATION_HISTORY.md`](ITERATION_HISTORY.md).

## The simulation

Before the real runs, a computer simulation predicts how each sensor will do. It models the
robot, both sensors and the course, using the same sizes as the printed parts
(`hardware/params.py`). It runs the robot's real program, not a copy. It includes every
physical effect with a known value, such as the cones' sloped sides at the height of the
sensor and the parts of the robot that block the view. Effects that vary from build to build
or run to run (sensor noise, motor strength, delays, battery sag, floor grip) are set to a
random value from a realistic range for each run. You narrow those ranges once the parts are
measured. The script `hardware/verify_fit.py` checks that the simulation's sizes match the
3D design.

Results and how to repeat them: [`docs/simulation.md`](docs/simulation.md) and
[`docs/build-guide.md`](docs/build-guide.md), section 9.

## Budget

The parts cost **$297.05 delivered, against a limit of $300**. That covers the robot, both
sensors, and the arena. The parts list, with checked links and backup choices, is in
[`docs/bill-of-materials.md`](docs/bill-of-materials.md).

## What is in this folder

```
BUILD.md                  the checklist: from ordering parts to a finished experiment
docs/
  experiment-design.md    the question, what is controlled, how the results are compared
  bill-of-materials.md    the parts, their prices, and checked links
  build-guide.md          setting up the Pi, wiring, testing each part, and the laptop commands
  wiring.html             the wiring diagram, with a table of connections for each part
  procedure.md            the arena and course, what to do on each run, scoring, and safety
  how-it-works.md         a plain-English explanation, then the technical detail
  simulation.md           what the simulation models, and its results
  (ITERATION_HISTORY.md, at the top level, holds every change and decision)
hardware/
  cad/sensorbot.scad      the design file for every printed part
  build_stl.py            turns the design file into printable parts (needs OpenSCAD)
  stl/                    the printable parts, including the course cones
  robot_assembled.glb     every printed part in place, for any 3D viewer
  params.py               the sizes the simulation and the exports use
  verify_fit.py           checks that the parts fit, and that the simulation matches the design
pi/                       scripts you run on the Raspberry Pi to set it up
src/robot/                the program that runs on the robot's Raspberry Pi
  policy_runner.py        the main loop: see, locate, plan, drive (50 times a second)
  perception.py           sorts readings into walls and cones, and keeps the cone map
  localize.py             works out where the robot is at the start, and while it drives
  navigator.py            plans the path, steers along it, and handles close obstacles
  footprint.py            the robot's outline, shared with the simulation
  course.py               the course's fixed numbers: cones, target, edges, time limit
  sensors.py              the LiDAR and ultrasonic drivers, behind one common interface
  sensor_timing.py        when each sensor's data arrives, shared with the simulation
  odometry.py             works out the robot's turning and speed from the turn sensor and the wheels
  calibrate.py            walks you through measuring every setting that needs tuning
  run_trial.py            does one run and adds a row to data/runs.csv
sim/
  rl/world2d.py           the 2-D simulation of the robot, the sensors and the course
  rl/eval.py              runs the robot's program through many simulated attempts
  rl/view_web.py          turns simulated attempts into a web page you can watch
  domain_randomization.py the random factors and their ranges
  ros2_ws/                an optional Gazebo check on Ubuntu (not yet updated for the current program)
analysis/analyze.py       the statistics and charts from data/runs.csv
data/runs.csv             the log of real runs
tests/                    checks that the code still works: python -m unittest discover -s tests
```
