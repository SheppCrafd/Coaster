# LiDAR vs. ultrasonic — autonomous robot obstacle avoidance

A physical experiment comparing two obstacle-detection sensors on **one identical
robot**: a 360° spinning time-of-flight **LiDAR** against a **spinning HC-SR04
ultrasonic turret**. Both are 360° spinning single-beam scanners; only the
transducer changes.

> **Research question.** How does sensor type — 360° LiDAR against a 360°
> spinning ultrasonic sonar — affect an autonomous robot's obstacle-avoidance
> performance?

> **Hypothesis.** The LiDAR uses a narrow (~1°) light beam that reflects off
> almost any surface at almost any angle. The ultrasonic sensor has a wide
> (~20–30°) sound beam that glances off the slanted face of a traffic cone
> (specular reflection) and can straddle two cones at once. So the LiDAR
> configuration should thread the 14-cone course with **more collision-free runs**
> and **larger clearances**.

**One independent variable: sensor type.** The robot, the controller, speed, and
the **hero cone course** — 20 × 12 ft, 14 identical traffic cones, a fixed
far-end goal disc ([`docs/course.md`](docs/course.md)) — are identical for every
run; only the sensor module bolted to the front mount changes. 30 runs per
sensor, 60 in total. The course, reward, and success/fail rules are ported
verbatim from an existing Isaac Sim cone-navigation task. A **Gazebo Harmonic +
ROS 2** package models the same robot and course as an optional cross-check; it
is not yet wired to the current classical controller (future work — its
`avoider_node.py` still targets the retired neural-net policy), so the headline
numbers come from the 2-D sim. See
[`docs/experiment-design.md`](docs/experiment-design.md) and
[`docs/simulation.md`](docs/simulation.md).

**The controller is fully classical — no neural network.** From the spinning
`(bearing, range)` beam: a geometric classifier separates wall returns from
cone returns; a startup scan-match against the known room rectangle + the
known 14-cone map resolves the robot's pose, INCLUDING the room's 180°
front/back ambiguity (the known cone layout isn't symmetric, so it breaks the
tie directly — no learned disambiguator needed); a continuous bounded
scan-match removes onboard odometry drift; an A* path plan, replanned every
control step against the live (known + newly detected) obstacle list, plus
pure-pursuit steering, drives. **Deployment is blind by design** — the robot
is placed anywhere in the arena, at any rotation, with no known start pose.
This is the fixed controller for all 60 scored runs; sensor type stays the
only independent variable. Full plain-language walkthrough:
[`docs/how-it-works.md`](docs/how-it-works.md); technical detail:
[`docs/algorithm.md`](docs/algorithm.md). A frozen hand-coded reflex
(`src/robot/avoidance.py`) is kept as an optional reference controller, scored
separately.

**Simulator results** (deterministic, full domain randomisation, hero course,
60 episodes/sensor): see [`docs/how-it-works.md`](docs/how-it-works.md) for
the current numbers. The second phase of the experiment applies real-world
effects neither sensor's classifier was built to expect (fog, a dangling
obstacle, an odd-shaped prop, and others — see
[`docs/experiment-design.md`](docs/experiment-design.md)) and compares how
much each sensor's success rate degrades — that comparative robustness is the
actual research question now, not raw clear-rate on the known course.

> **A neural network was tried, used briefly, and fully retired.** It once did
> one small job (resolving the front/back ambiguity); that job turned out to
> be doable directly from the known cone layout, with no training step. A
> classical fix for the SAME ambiguity was also tried and disproved (not just
> measured to fail) — driving a short test move can never break a symmetric
> room's 180° tie, for any choice of move, because the ambiguity is a symmetry
> of the whole room-plus-motion system. Full story, and everything else tried
> before that, with results and what survived:
> [`docs/iteration-history.md`](docs/iteration-history.md).

## Budget

Target: **under $300 total, for everything.**

| Cart | Delivered cost | Notes |
|---|---|---|
| Recommended ("safe under $300") | **~$276** | Raspberry Pi brain, LiDAR from AliExpress, ~$24 buffer under the ceiling |
| Lower-cost (Path B) | **~$185** | ESP32 instead of Pi — cheaper, harder, no on-robot data logging |

Full line items, links, and alternates: [`docs/bill-of-materials.md`](docs/bill-of-materials.md).

## Folder map

```
README.md                     you are here
docs/
  experiment-design.md        variables, hypotheses, controls, statistics plan
  bill-of-materials.md        parts list, prices, where to buy, cheaper options
  build-guide.md              wiring, mounting, Raspberry Pi setup, subsystem tests
  wiring_diagram.png          two-panel wiring diagram (power split + BCM pin map)
  wiring.html                 the diagram + full per-subsystem connection tables
  procedure.md                arena spec, per-run protocol, scoring rubric
  course.md                   the hero cone course: footprint, 14 cone positions, goal, spawn, reward, success/fail
  course_map.png              the course diagram (generated by sim/render_course_map.py --hero)
  simulation.md               which sim (2-D trainer + Gazebo Harmonic/ROS 2 cross-check), how to run and evaluate the algorithm
  how-it-works.md             layered plain-language explanation of the whole project
  iteration-history.md        every approach tried for the controller, chronological, with results + what survived
  algorithm.md                the classical pipeline: perception -> localize -> plan, technical detail
  safety.md                   laser class, battery handling, moving-robot safety
hardware/
  params.py                   ONE source of truth for every dimension (datasheet-backed)
  generate.py                 builds all printable STLs -> hardware/stl/
  verify_fit.py               checks fit/clearance/heights -> hardware/FIT_REPORT.md
  wiring_diagram.py           renders docs/wiring_diagram.png (matplotlib, no deps)
  _render_full.py             renders every STL from 14 angles (6 faces + 8 corners) -> hardware/_renders/, a visual fit check alongside verify_fit.py
  stl/                        the printable robot parts
  cones/                      user-supplied cone STLs (not generated or fit-checked)
data/
  runs.csv                    data-collection template (headers + example rows)
analysis/
  analyze.py                  loads runs.csv -> stats + charts
  requirements.txt            Python packages for the analysis (runs on the laptop)
src/robot/                    complete Pi code (no skeletons)
  lidar_ld19.py               LD19 driver: threaded reader, CRC-8, angle interpolation
  sensors.py                  LidarSensor / UltrasonicSensor -> read_stream(dt) -> (bearing_deg, range_cm) at 50 Hz
  motors.py                   Drive (gpiozero) -- forward / pivot / stop
  avoidance.py                decide() + run() -- the baseline reflex, FROZEN after pilot
  odometry.py                 IMU turn-rate + wheel-encoder motion estimate (Change 35)
  obs_spec.py                  shared room/goal/cone constants + the rolling range-scan bin/edge-score utility (a leftover name from the retired network's observation builder; still the one shared source of these constants)
  perception.py                classify_scan (wall vs. cone, geometric line/circle fit) + ConeMap (persistent known+detected obstacle list) -- SHARED sim + robot
  localize.py                  SpinLocalizer (startup self-locate against the known room + cone map, incl. the 180deg sign) + TrackingLocalizer (continuous drift correction + health score) + speed_cap_from_conf -- SHARED sim + robot
  navigator.py                the classical driver: A* replanned every step against the live cone list + pure-pursuit + beam-reactive guard + localisation-health speed governor -- SHARED sim + robot
  policy_runner.py            run the deploy pipeline on the robot at a 50 Hz target rate (perception + localize + navigator, no network)
  course.py                   frozen hero-course numbers: goal disc, bounds, 14 cone positions, in_goal / out_of_bounds
  run_trial.py                one trial -> one row in data/runs.csv  (--controller reflex|policy; --spawn is OPTIONAL, policy deploy is blind)
  calibrate.py                interactive: speed, trims, LiDAR & sonar offsets, spin rate
  requirements-pi.txt         pyserial / gpiozero / lgpio / smbus2 / numpy
sim/
  course_generator.py                  the same pure-NumPy cone-course generator as the original Isaac Sim task
  render_course_map.py                 --hero -> docs/course_map.png + a tape-measure build spec
  gen_arena_sdf.py                     the 14-cone Gazebo world from the hero course
  gen_urdf.py / lekiwi_bot.urdf        robot model (URDF, with Gazebo sensor blocks)
  gen_usd.py  / lekiwi_bot.usda        OpenUSD model (for Isaac Sim later)
  domain_randomization.py              the "fuzziness" factors for the real-to-sim study (shared by Gazebo + sim/rl)
  rl/                        >>> the 2-D trainer sim -- no training happens here any more, just physics + eval <<<
    world2d.py                fast 2D sim of the frozen hero cone course + full DR roll (sealed coroplast arena)
    env.py                    Gymnasium-shaped physics harness (obs/reward are gym-API leftovers from the retired hybrid, unused by eval.py)
    eval.py                   run the classical perception -> localize -> plan pipeline for N episodes (--course hero|random|heldout, --seed0 to shard across cores)
    view_web.py               bake N episodes into a self-contained HTML playback page (sensor sweep, classification, cone-map confidence) -- see docs/commands.md
    requirements-rl.txt       numpy / gymnasium (torch/onnx no longer needed -- no network)
  ros2_ws/src/lekiwi_sim/              >>> the Gazebo Harmonic + ROS 2 package <<<
    launch/arena.launch.py               gz sim + bridge + spawn + avoider, one command
    worlds/arena.sdf                     the 14-cone hero course (generated)
    lekiwi_sim/avoider_node.py           NOT YET updated for the classical pipeline (still targets the retired ONNX policy); never run in a live session. Needs rework before use.
  worlds/arena.wbt + controllers/      Webots -- LEGACY (pre-cone-course, not maintained)
```

## Start here

**[`BUILD.md`](BUILD.md)** — the full step-by-step checklist from an empty repo to
a finished experiment (Phases 0–7). Everything below is reference detail that
`BUILD.md` points into.

First three actions:
- [ ] Read `docs/experiment-design.md` and `docs/bill-of-materials.md`
- [ ] Place orders — **order the LiDAR first** (longest shipping)
- [ ] Work `BUILD.md` from Phase 0
