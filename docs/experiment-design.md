# Experiment Design

## 1. Question

How does **sensor type** (360° time-of-flight LiDAR vs. a 360° spinning ultrasonic
sonar) affect an autonomous ground robot's **obstacle-avoidance
performance**?

## 2. Background (why this is worth testing)

Self-driving cars and robot vacuums must detect obstacles and steer around them.
Two common sensing approaches:

- **LiDAR** fires a narrow infrared laser pulse and times the reflection
  (time-of-flight). The LD19 module spins this beam in a full circle ~10 times per
  second with about **0.8° angular resolution** and ±45 mm accuracy from 0.02–12 m.
  Light reflects off almost any solid surface regardless of angle, and it is rated
  to work in up to 30,000 lux (bright indoor / shade).
- **Ultrasonic sonar** (HC-SR04) emits a ~40 kHz sound pulse and times the echo.
  The beam is wide — roughly a **20–30° cone** — and sound reflects *specularly*:
  a surface tilted more than ~15° from perpendicular bounces the echo away from
  the receiver, and soft/porous materials (foam, fabric) absorb the pulse.
  Published tests show measurement success on soft targets drops below 50% beyond
  ~1 m.

These physical differences predict *where* each sensor should fail. This
experiment measures whether those predicted failures actually change how well a
robot avoids things.

## 3. Hypotheses

**One independent variable only: sensor type.** Everything else is held constant
(§4), including a single fixed obstacle course that never changes between runs.

- **H1 (directional, primary).** With the identical robot, controller, speed, and
  course, the **LiDAR** configuration will complete significantly more runs
  without contact (lower collision rate) than the **ultrasonic** configuration.
- **H2 (directional, secondary).** The LiDAR configuration will pass obstacles
  with a larger **minimum clearance** and begin avoiding at a greater
  **reaction distance**.
- **H0 (null).** Sensor type has no effect:
  collision rate(LiDAR) = collision rate(ultrasonic) and
  mean clearance(LiDAR) = mean clearance(ultrasonic).

Significance level **α = 0.05**, fixed before any data is collected.

## 4. Variables

| Role | Variable | Levels / unit | How set or measured |
|---|---|---|---|
| **Independent (the only one)** | Sensor type | Categorical: `LiDAR`, `Ultrasonic` | Physically swap the sensor module on the shared mount; set `--sensor` flag |
| **Dependent (primary)** | Collision | 0 / 1 per run | Scored from overhead video, blind to sensor label |
| Dependent (secondary) | Success rate | % of runs with no contact | Derived from the collision column |
| Dependent (secondary) | Minimum clearance | cm | Overhead video + reference ruler in frame |
| Dependent (secondary) | Reaction distance | cm | Distance to the first obstacle at the frame the robot starts turning |
| Dependent (secondary) | Course completion time | s | Video timestamps |
| Dependent (diagnostic) | Scan latency | ms per scan | Logged by the robot |

### Controlled variables (held constant — everything that is not the sensor)

| Controlled | Value / method |
|---|---|
| Robot chassis, wheels, motors | One robot. The sensor module swaps on a shared 4-bolt mount; nothing else is touched |
| Robot mass | Weighed after each swap; ballast (coins in the printed `battery_clip` well) added so LiDAR-build mass = ultrasonic-build mass within ±10 g |
| Drive speed | Fixed PWM duty → target **0.25 m/s**; re-verified over a 1 m taped run at the start of every session |
| Controller | One recurrent **RL policy** architecture, consuming the identical 2-number `(bearing, range)` stream at 50 Hz and emitting `(v, ω)` at 50 Hz (§7, `docs/rl.md`). A separate policy is trained per sensor, then **both `.onnx` files are frozen** at the pilot tag and never retrained. Only `sensors.py` differs between conditions. A frozen hand-coded reflex (`avoidance.py`, STOP = 30 cm) is retained as an optional out-of-competition reference |
| Sensor height & aim | LiDAR scan plane **and** HC-SR04 acoustic axis both at **95 mm** above the floor (set by the printed mounts — see `hardware/`), on the robot centerline, facing straight ahead at rest |
| **Obstacle course** | **ONE fixed layout.** Same objects, same taped floor positions, same orientations, every single run. Defined in `docs/procedure.md` |
| Arena | 2.0 m × 2.0 m, matte hard floor, same room, same tape marks |
| Lighting | 300–500 lux, measured every session; runs paused if outside the band |
| Battery voltage | Motor pack **7.2–8.0 V**; measured before every run; recharge/swap when low |
| Start pose | Taped start mark + printed alignment jig |
| Operator | Same person releases the robot and starts recording every run |
| Trials | 30 per sensor = **60 runs** (see §5) |

## 5. The fixed course & run count

A single obstacle course, built once and taped down, used for **every** run:

- **Obstacle A** — cardboard box (~20 cm cube), face square to the robot's path,
  60 cm ahead of the start, on the centerline.
- **Obstacle B** — foam block / firm pillow (~25 cm), 120 cm ahead, offset 30 cm
  to the left.
- **Obstacle C** — rigid board (~25 cm) tilted 35° to the path, 160 cm ahead,
  offset 25 cm to the right.

The robot must get from the start line to the far edge. A, B, and C sit on its
natural route so it has to detect and steer around each. This mix deliberately
includes one easy target (flat box) and two that are hard for ultrasonic (soft,
angled) — but because the course is identical every run, **obstacle type is not a
variable**; it is a fixed property of the one course. The only thing that ever
changes between runs is which sensor is bolted on.

**Run count:** 30 runs per sensor, alternating sensor every run (§6) = **60 runs**.
30 per group gives usable power for the large collision-rate difference H1
predicts (e.g. detecting a shift from ~15% to ~55% at power ≈ 0.8).

### Simulation companion (see `docs/simulation.md`)

The same robot and course are rebuilt in **Gazebo Harmonic + ROS 2**. There the
experiment is run hundreds of times per sensor while **domain-randomising 30
factors** that are pinned in the physical test — sensor noise & dropout, ultrasonic
beam width / specular & absorption failures / multipath / ringing / servo speed wobble / encoder angle error
/ speed-of-sound-vs-temperature, LiDAR dropout on dark surfaces / rotor-speed
latency / mast tilt, chassis vibration, gear-cogging, a constant veer, latency
spikes, mount-height tolerance, and within-session battery/friction drift
(`docs/simulation.md`). Things that would only happen on a *broken* build (Pi
brown-outs, EMI from a bad ground, dead sensors) are deliberately left out.
Purpose: (1) a pre-registered prediction of the physical result, and (2) a
measured **real-to-sim gap** — how far the real 60 runs land from the simulated
distribution, and which randomised factor most moves the sim toward reality.

The RL policy is **trained** in a faster 2-D version of the same course
(`sim/rl/world2d.py`) that rolls the identical 30 factors plus 4–14 random
clutter boxes every episode, so the policy never sees a clean world. After
training, `sim/rl/eval.py` scores each frozen policy over ~300 randomised
episodes and ~100 `--pinned` (all-noise-off) episodes into
`sim/results/rl_eval.csv` — that file is the **pre-registered RL prediction**,
recorded in `LOG.md` before the real runs.

## 6. Reducing bias

- **Run order.** Do not run all LiDAR trials then all ultrasonic trials (battery
  age, floor dust, and time of day would confound the sensor). **Alternate the
  sensor every run** (L, U, L, U, …), flipping which sensor starts each session.
- **Blind scoring.** Save each run's video as `run_<id>.mp4` with the sensor
  *not* in the filename. A helper (or a lookup table you don't look at until
  scoring is done) holds the sensor↔id mapping. Score every video for
  collision / clearance / reaction distance, *then* join the sensor labels.
- **Frozen code + frozen weights.** After the Week 4 pilot, tag the repo
  (`git tag pilot-frozen`) and do not touch `avoidance.py`, the training code, or
  the two `policy_<sensor>.onnx` files again. Any retrain or edit = restart data
  collection.
- **Pre-registered analysis.** The statistics in §8 are decided now, before data
  exists, so results can't be reverse-engineered into significance.

## 7. The single controller (identical for both sensors)

Both sensors expose the **same 2-number stream** at 50 Hz — nothing else reaches
the controller:

```
read_stream(dt) -> (bearing_deg, range_cm)      one beam sample per 1/50 s
```

Both sensors are **360° spinning scanners**, so both produce this stream the same
way:

- **LiDAR** advances a *virtual* sweep bearing ~9°/step and returns the nearest
  point near that bearing from its rolling cloud (0° = straight ahead).
- **Ultrasonic** returns the real **AS5600** encoder angle of the rotor plus one
  HC-SR04 ping — the encoder gives the bearing the way the LD19 reports its own.

### 7.1 The policy (graded controller)

A recurrent neural network — MLP encoder → **GRU-128** → policy/value heads,
~180k parameters — trained by PPO entirely on the laptop CPU (`docs/rl.md`,
`sim/rl/`). Every 1/50 s it receives the 5-number observation

```
obs = [ bearing/180 , range/350 , prev_v , prev_ω , valid ]
```

and emits `action = [a₀, a₁] ∈ [-1,1]²`, mapped to `v = (a₀·0.5+0.5)·0.30 m/s`
and `ω = a₁·2.2 rad/s`. The GRU is the memory that fuses the sweeping single beam
into a scene estimate. **The network architecture, the observation layout, the
action mapping, and the 50 Hz rate are byte-identical for both sensors** — a
separate copy of the *weights* is trained per sensor and then frozen. This is the
core of the controlled-variables argument, and the board diagram: *same brain,
different eyes.*

### 7.2 The reflex (optional reference only)

`src/robot/avoidance.py` — three comparisons on the same stream, reduced to
front/left/right minima:

```
front, left, right = sectors(stream)        # front arc ±20°, sides 30–90°
if front > 30 cm:  go forward
else:              pivot toward the side with more room
```

Frozen at the pilot like everything else. Used only for a handful of
out-of-competition sanity runs ("does the learned policy beat three `if`s?"),
logged separately from the 60 graded runs so the one-variable design stays clean.

### 7a. Same architecture, NOT the same field of view

Both sensors now spin a full 360° and both report their own angle (LD19 in its
packet stream, the turret from the AS5600). What is **not** matched is the beam
physics — and that is deliberate: the beam geometry **is the mechanism the
independent variable acts through**, so equalising it would delete the experiment.

| Property | LD19 LiDAR | HC-SR04 spinning turret | Matched? |
|---|---|---|---|
| Mount height | 95 mm | 95 mm | **yes (controlled)** |
| Coverage | 360° | 360° | **yes (both spin)** |
| Data handed to the controller | one `(bearing, range)` sample per 1/50 s | one `(bearing, range)` sample per 1/50 s | **yes (controlled)** |
| Controller | frozen GRU-128 RL policy (per-sensor weights) | frozen GRU-128 RL policy (per-sensor weights) | **yes — same architecture** |
| Per-reading beam | ~0.1–0.5° pencil | ~±15° cone | no — this *is* the variable |
| Angular resolution | ~1° (~450 pts/rev) | ~18–36° (~16 pts/rev: 20 Hz ping ÷ 1.25 rev/s) | no — this *is* the variable |
| Full-scan time | ~0.1 s (10 Hz) | ~0.8 s (1.25 rev/s) | no — inherent to the sensor |
| Vertical FOV | ~0° (one plane) | ~±15° cone | no — inherent to the sensor |

The spinning turret makes the two sensors *architecturally identical* — the
comparison is now cleanly "same spinning-scanner robot, laser vs. sonar
transducer." Beam width, resolution, point density and scan latency are reported
as measured sensor properties (§8, §9), never hidden. "We built a ~$25 spinning
sonar and raced it against a $99 spinning LiDAR."

## 8. Data analysis (decided in advance)

All analysis is on the laptop with `analysis/analyze.py` (pandas + scipy +
matplotlib). One independent variable, two groups of 30 → simple two-group tests.

| Question (hypothesis) | Data | Test | Reported |
|---|---|---|---|
| Does sensor type affect whether the robot hits something? (H1) | `collision` 0/1, 30 vs 30 | 2×2 χ² test of independence (Yates); Fisher's exact as a check | χ², *p*, Cramér's V / odds ratio, 95% CI on the rate difference |
| Does LiDAR pass with more room? (H2) | `min_clearance_cm` | Welch two-sample *t*-test; Mann–Whitney U if Shapiro–Wilk rejects normality | mean diff, 95% CI, Cohen's *d* |
| Does LiDAR react sooner? (H2) | `reaction_dist_cm` | Welch *t* / Mann–Whitney | mean diff, 95% CI, Cohen's *d* |
| Diagnostic | `scan_latency_ms`, `time_s`, achieved control Hz | descriptive mean ± SD per sensor | table |
| Real-to-sim | real `collision` / `min_clearance_cm` vs. `rl_eval.csv` randomised + `--pinned` | overlay + mean-difference CI | how many σ the real result sits from the randomised-sim mean, per sensor |

**Power / limitations to state in the write-up.** 30 per group detects a large
collision-rate gap (≈15% → ≈55% at power 0.8) but not a small one — a
non-significant result means "no large effect found," not "no difference." Name
every uncontrolled factor: wheel slip, floor-dust build-up, battery sag inside the
7.2–8.0 V band, and the spinning turret making the ultrasonic scan slower (~0.8 s/rev vs ~0.1 s) (a real
property of the sensor as used — report the measured latency, don't hide it). The
result is specific to **this one course**; a different obstacle mix could shift it.

## 9. Threats to validity & how they're handled

| Threat | Handling |
|---|---|
| Ultrasonic turret spins slower (~1.25 rev/s) than the LiDAR (10 Hz) | Measure and report scan latency for both; discuss as an inherent trade-off |
| LiDAR blind zone (~2 cm) vs. HC-SR04 min range (~2 cm) | STOP threshold (30 cm) is far above both |
| Battery voltage drives motor speed | Voltage checked every run; narrow band; speed re-verified each session |
| Experimenter unconsciously "helps" the better sensor | Fixed release jig, same operator, blind video scoring, alternating sensor order |
| Result is tied to one specific course | Stated as a scope limit; the Gazebo companion (§5) varies the course to test robustness |
| One robot, one unit of each sensor | Acknowledged; a stronger study repeats with several units |
| RL policy overfits to the simulator | Trained across 30 randomised factors + random clutter, resampled every episode; recurrent net does implicit online system-ID; weights frozen at the pilot; the `--pinned` vs. randomised sim gap is reported alongside the real result |
| A better policy for one sensor could come from luck in training | Same architecture, hyperparameters, step budget and seed protocol for both sensors; report training curves for both on the board |

## 10. Expected outcome

If the hypotheses hold: the LiDAR configuration clears the course with few or no
contacts and a comfortable clearance at every obstacle; the ultrasonic
configuration handles the flat box but frequently clips the foam block and the
angled board, giving a significantly higher collision rate and smaller mean
clearance. A balanced conclusion also credits the ultrasonic sensor: ~15× cheaper,
lower power, no moving parts, and unaffected by lighting for this task. The Gazebo
companion is expected to over-predict the LiDAR's advantage (a clean sim has no
mud on the optical window, no wheel slip) — quantifying that gap is part of the
result.
