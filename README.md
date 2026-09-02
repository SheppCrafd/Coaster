# LiDAR vs. Ultrasonic — Autonomous Robot Obstacle Avoidance

A physical science-fair project comparing two obstacle-detection sensors on **one
identical robot**: a 360° spinning time-of-flight **LiDAR** vs. a
**spinning HC-SR04 turret** (both are 360° spinning scanners).

> **Research question.** How does sensor type (360° LiDAR vs. 360° spinning ultrasonic sonar
> sonar) affect an autonomous robot's obstacle-avoidance performance?

> **Hypothesis.** Because LiDAR uses a narrow (~1°) light beam that is largely
> unaffected by surface softness or approach angle, while an ultrasonic sensor has
> a wide (~20–30°) sound beam that loses signal on angled or sound-absorbing
> surfaces, the LiDAR configuration will complete **significantly more runs
> without a collision** and pass obstacles with a **larger clearance**.

**One independent variable: sensor type.** The robot, the controller, speed,
and a **single fixed obstacle course** are identical for every run — only the
sensor module bolted to the front mount changes. 30 runs per sensor = 60 total.
A **Gazebo Harmonic + ROS 2** simulation of the same robot + course adds domain
randomisation to predict the result and measure the real-to-sim gap. See
[`docs/experiment-design.md`](docs/experiment-design.md) and
[`docs/simulation.md`](docs/simulation.md).

**The controller is a recurrent RL policy** trained entirely on the laptop CPU,
consuming the 2-number `(bearing, range)` stream at 50 Hz and emitting `(v, ω)`
at 50 Hz. It is the fixed controller for all 60 graded runs — sensor type stays
the only independent variable. A frozen hand-coded reflex
(`src/robot/avoidance.py`) is kept as an optional out-of-competition sanity
reference. See [`docs/rl.md`](docs/rl.md).

## Budget

Target: **under $300 total, for everything.**

| Cart | Delivered cost | Notes |
|---|---|---|
| Recommended ("safe under $300") | **~$260** | Raspberry Pi brain, LiDAR from AliExpress, ~$40 buffer for a failed part |
| Lower-cost (Path B) | **~$185** | ESP32 instead of Pi — cheaper, harder, no on-robot data logging |

Full line items, links, and alternates: [`docs/bill-of-materials.md`](docs/bill-of-materials.md).

## Folder map

```
README.md                     you are here
LOG.md                        lab notebook — date-stamped build/run entries
docs/
  experiment-design.md        variables, hypotheses, controls, statistics plan
  bill-of-materials.md        parts list, prices, where to buy, cheaper options
  build-guide.md              wiring, mounting, Raspberry Pi setup, subsystem tests
  wiring_diagram.png          two-panel wiring diagram (power split + BCM pin map)
  wiring.html                 the diagram + full per-subsystem connection tables
  procedure.md                arena spec, fixed course, per-run protocol, scoring rubric
  simulation.md               which sim (Gazebo Harmonic + ROS 2), how to run it
  rl.md                       the RL policy: obs/action, network, training, real-to-sim checklist
  timeline.md                 6-week schedule with checkboxes
  safety.md                   laser class, battery handling, moving-robot safety
hardware/
  params.py                   ONE source of truth for every dimension (datasheet-backed)
  generate.py                 builds all printable STLs -> hardware/stl/
  verify_fit.py               checks fit/clearance/heights -> hardware/FIT_REPORT.md
  wiring_diagram.py           renders docs/wiring_diagram.png (matplotlib, no deps)
  stl/                        the printable parts
data/
  runs.csv                    data-collection template (headers + example rows)
analysis/
  analyze.py                  loads runs.csv -> stats + charts
  requirements.txt            Python packages for the analysis (runs on the laptop)
src/robot/                    complete Pi code (no skeletons)
  lidar_ld19.py               LD19 driver: threaded reader, CRC-8, angle interpolation
  sensors.py                  LidarSensor / UltrasonicSensor -> scan() -> [(angle, dist_cm), ...]
  motors.py                   Drive (gpiozero) -- forward / pivot / stop
  avoidance.py                decide() + run() -- the baseline reflex, FROZEN after pilot
  policy_runner.py            run the trained RL policy (ONNX) on the robot at 50 Hz
  run_trial.py                one trial -> one row in data/runs.csv  (--controller reflex|policy)
  calibrate.py                interactive: speed, trims, LiDAR & sonar offsets, spin rate
  requirements-pi.txt         pyserial / gpiozero / lgpio / smbus2 / numpy / onnxruntime
sim/rl/                       >>> the RL stack — trains on the laptop CPU, no GPU <<<
  world2d.py                  fast 2D kinematic sim + the full domain-randomisation roll
  env.py                      Gymnasium env: 5-number obs, 2-number action, reward
  net.py                      recurrent actor-critic (MLP enc -> GRU-128 -> pi/vf heads)
  ppo.py                      recurrent PPO with truncated BPTT (pure torch, no SB3)
  train.py / eval.py          train one policy per sensor / score it in sim
  export_onnx.py              .pt -> deterministic-actor .onnx for the robot
  requirements-rl.txt         torch (CPU) / numpy / gymnasium / onnx / onnxruntime
sim/
  gen_urdf.py / lekiwi_bot.urdf        robot model (URDF, with Gazebo sensor blocks)
  gen_usd.py  / lekiwi_bot.usda        OpenUSD model (for Isaac Sim later)
  domain_randomization.py              the 30 "fuzziness" factors for the real-to-sim study (shared by Gazebo + sim/rl)
  ros2_ws/src/lekiwi_sim/              >>> the Gazebo Harmonic + ROS 2 package <<<
    launch/arena.launch.py               gz sim + bridge + spawn + avoider, one command
    worlds/arena.sdf                     the fixed course
    lekiwi_sim/avoider_node.py           imports the REAL src/robot/avoidance.py
  worlds/arena.wbt + controllers/      Webots (secondary cross-check)
poster/
  board-outline.md            tri-fold board section-by-section
```

## Start here

**[`BUILD.md`](BUILD.md)** — the full step-by-step checklist from nothing to a
finished project at the fair (Phases 0–8). Everything below is reference detail
that `BUILD.md` points into.

First three actions:
- [ ] Read `docs/experiment-design.md` and `docs/bill-of-materials.md`
- [ ] Place orders — **order the LiDAR first** (longest shipping)
- [ ] Work `BUILD.md` from Phase 0
