# Experiment design

> The controller is **fully classical — no neural network** — geometric
> wall/cone classification, a startup scan-match against the known room + cone
> map (which also resolves the 180° front/back sign directly, no learned
> disambiguator), a continuous drift-correcting scan-match, and A* + pure-pursuit.
> An earlier version used a small neural network for the 180° sign only; it has
> since been retired (see `docs/iteration-history.md`). It is still one fixed
> controller, frozen for all 60 runs and identical for both sensors, so the
> experimental design is unchanged. See `docs/how-it-works.md`.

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
| Robot chassis, wheels, motors | One robot (2WD + front caster). The sensor module swaps on a shared dovetail mount (slide + 1 retention screw); nothing else is touched |
| Robot mass | Weighed after each swap; ballast (coins in the printed `battery_clip` well) added so LiDAR-build mass = ultrasonic-build mass within ±10 g |
| Drive speed | Fixed PWM duty → target **0.25 m/s**; re-verified over a 1 m taped run at the start of every session |
| Controller | One **fully classical** controller (perception + localizer + navigator, §7, `docs/algorithm.md` — no neural network), consuming the identical 2-number `(bearing, range)` stream at 50 Hz and emitting `(v, ω)` at 50 Hz. Identical code for both sensors — no per-sensor training, so there is nothing to freeze but the code itself (frozen at the pilot tag, never edited after). Only `sensors.py` differs between conditions. A frozen hand-coded reflex (`avoidance.py`, STOP = 30 cm) is retained as an optional reference, scored separately |
| Sensor height & aim | LiDAR scan plane **and** HC-SR04 acoustic axis both at **95 mm** above the floor (set by the printed mounts — see `hardware/`), on the robot centreline, facing straight ahead at rest |
| **Obstacle course** | **ONE fixed layout** — the "hero" cone course: 20 × 12 ft footprint, **14 identical traffic cones** at generated positions, a fixed 3 ft goal disc at the far end. Built once, taped down, never moved. Ported from an existing Isaac Sim cone-navigation task; full spec `docs/course.md`, machine copy `src/robot/course.py` |
| Arena | 20 × 12 ft (6.10 × 3.66 m), matte hard floor, **walled solid on all four sides** at the tape line, same room, same tape marks — paper + printed corner brackets ($0, primary plan) or coroplast (tested fallback), see `docs/bill-of-materials.md` |
| Lighting | 300–500 lux, measured every session; runs paused if outside the band |
| Battery voltage | Motor pack **7.2–8.0 V**; measured before every run; recharge/swap when low |
| Start pose | **Blind, not controlled per-run** — the robot is plopped anywhere in the open area, any rotation, matching exactly what the policy trained against (no known start pose, no marked point). Not a confound: neither sensor's run gets to pick an easier starting pose, and the policy's whole job is to work from any of them |
| Operator | Same person releases the robot and starts recording every run |
| Trials | 30 per sensor = **60 runs** (see §5) |

## 5. The fixed course & run count

The **hero cone course** — the same generator, geometry, reward and success/fail
rules as an existing Isaac Sim cone-navigation task, built once and taped down,
used for **every** run. Full spec + diagram: `docs/course.md`.

- **Footprint** 20 ft × 12 ft (6.096 × 3.6576 m). Origin at the spawn-end corner,
  +X down the length toward the goal.
- **14 identical traffic cones** (4 in base dia, 9 in tall) at fixed generated
  positions — every cone base drawn around on tape so it returns exactly.
- **Goal disc** — fixed, far end, centred: X = 5.84 m, Y = 1.83 m, 3 ft diameter.
  Never moves.
- **Success** = the whole robot footprint inside the goal disc, **held 10 s**.
  **Fail** = touching any cone, or driving out of the footprint. **Timeout** 65 s
  (30 s nominal travel allowance + the 10 s hold requirement + 25 s measured margin
  for the wider beam-reactive safety standoffs).

Every cone is the same object, so **cone type is not a variable** — it is a fixed
property of the one course. The mechanism under test is beam **geometry**: the
LD19's ~0.8° pencil resolves the gaps between cones and updates ~10×/s; the
HC-SR04's ~20–30° cone reports only the nearest thing in a wide wedge and the
turret sweeps far slower, so the same gap is much harder to see and commit to.
The only thing that changes between runs is which sensor is bolted on. Start pose
is blind and uncontrolled — the robot is placed anywhere at any rotation — which
is a controlled condition in its own right: neither sensor's run gets an easier
starting pose.

**Run count:** 30 runs per sensor, alternating sensor every run (§6) = **60 runs**.
30 per group gives usable power for the large collision-rate difference H1
predicts (e.g. detecting a shift from ~15% to ~55% at power ≈ 0.8).

### Simulation companion (see `docs/simulation.md`)

_Optional / future work: the Gazebo package is not yet updated for the current
classical controller. The pre-registered prediction below comes from the 2-D trainer sim
(`sim/results/rl_eval.csv`); the Gazebo cross-check is a separate 3-D
confirmation, and can be added later._

The same robot and course are also modelled in **Gazebo Harmonic + ROS 2**. Once
wired, the experiment would run hundreds of times per sensor while
**domain-randomising the factors** that are pinned in the physical test — sensor
noise & dropout, LiDAR
multipath misreads (falsely-close) & faint cone grazing loss & rotor-speed
latency & mast tilt, ultrasonic beam width (min-of-cone) / multipath / ringing
dead-zone / servo speed wobble / encoder angle error /
speed-of-sound-vs-temperature, each sensor's small **self-occlusion arc** (the
sonar's AS5600 post ~7.5°, the LD19's ribbon sector — CAD-measured and nulled
identically in sim and on the robot), chassis vibration (spin folded in), motor
gain/lag, residual veer, the differential wheel-duty clip, latency spikes,
mount-height tolerance, and within-session battery/friction drift
(`docs/simulation.md`). Things that would only happen on a *broken* build
(Pi brown-outs, EMI from a bad ground, dead sensors) — and things that only exist
as sim artifacts (an odometry clock that doesn't match the physics clock,
specular dropout off a *curved* cone) — are deliberately left out.
Purpose, once wired: an independent 3-D check on the prediction and a second
estimate of the **real-to-sim gap** — how far the real 60 runs land from the
simulated distribution, and which randomised factor most moves the sim toward
reality.

The RL policy is **trained** in a faster 2-D version of the same course
(`sim/rl/world2d.py`) that rolls the same DR factors every episode (varying one
uniform cone size on the frozen hero layout; a sealed coroplast arena, no
clutter), so the policy never sees a clean world. After
training, `sim/rl/eval.py` scores each frozen policy over ~300 randomised
episodes and ~100 `--pinned` (all-noise-off) episodes into
`sim/results/rl_eval.csv` — that file is the **pre-registered RL prediction**,
recorded in your lab notebook before the real runs.

## 6. Reducing bias

- **Run order.** Do not run all LiDAR trials then all ultrasonic trials (battery
  age, floor dust, and time of day would confound the sensor). **Alternate the
  sensor every run** (L, U, L, U, …), flipping which sensor starts each session.
- **Blind scoring.** Save each run's video as `run_<id>.mp4` with the sensor
  *not* in the filename. A helper (or a lookup table you don't look at until
  scoring is done) holds the sensor↔id mapping. Score every video for
  collision / clearance / reaction distance, *then* join the sensor labels.
- **Frozen code.** After the pilot (Phase 5), tag the repo
  (`git tag pilot-frozen`) and do not touch `avoidance.py`, `perception.py`,
  `localize.py`, or `navigator.py` again. Any edit = restart data collection.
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

### 7.1 The controller (scored, and frozen for all 60 runs)

The controller is **fully classical — no neural network, no per-sensor
training**. Every control tick (~50 Hz): a geometric classifier (`classify_scan`
— cluster nearby returns, fit a line vs. a circle) separates wall hits from
cone-shaped hits; a persistent cone map, seeded from the known 14-cone layout
and extended with anything newly detected, feeds an A* path plan (replanned
every tick) + pure-pursuit steering. Pose comes from a startup Monte-Carlo
scan-match against the known room rectangle **and** the known 14-cone map —
the cone layout's asymmetry resolves the room's 180° front/back ambiguity
directly, in the same pass, with no separate learned disambiguator — followed
by a continuous bounded scan-match that removes onboard-odometry drift for the
rest of the run. End-to-end learned navigation, and later a from-scratch
learned disambiguator, were both tried and abandoned
(`docs/iteration-history.md`); the second was proved mathematically impossible
for this room shape, not just measured to fail.

**Deployment is blind**: the robot is placed anywhere, at any rotation, with no
known start pose. Its odometry starts from a fixed power-on reference
`(0,0,0)`, and it recovers its true pose by matching its scan against the
known room + cone map (see `docs/algorithm.md`). **The code is byte-identical
for both sensors** — there is nothing per-sensor to train or freeze separately,
because there is no training step at all; only `sensors.py` differs. This is
the core of the controlled-variables argument, and the board diagram: *same
brain, different eyes.*

### 7.2 The reflex (optional reference only)

`src/robot/avoidance.py` — three comparisons on the same stream, reduced to
front/left/right minima:

```
front, left, right = sectors(stream)        # front arc ±20°, sides 30–90°
if front > 30 cm:  go forward
else:              pivot toward the side with more room
```

Frozen at the pilot like everything else. Used only for a handful of reference
runs ("does the learned controller beat three `if` statements?"), logged
separately from the 60 scored runs so the one-variable design stays clean.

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
| Controller | frozen classical pipeline: perception + localizer + navigator, byte-identical code, no per-sensor weights | frozen classical pipeline: perception + localizer + navigator, byte-identical code, no per-sensor weights | **yes — identical code** |
| Per-reading beam | ~0.1–0.5° pencil | ~±15° cone | no — this *is* the variable |
| Angular resolution | ~1° (~450 pts/rev) | ~18–36° (~16 pts/rev: 20 Hz ping ÷ 1.25 rev/s) | no — this *is* the variable |
| Full-scan time | ~0.1 s (10 Hz) | ~0.8 s (1.25 rev/s) | no — inherent to the sensor |
| Vertical FOV | ~0° (one plane) | ~±15° cone | no — inherent to the sensor |

The spinning turret makes the two sensors *architecturally identical* — the
comparison is now cleanly "same spinning-scanner robot, laser vs. sonar
transducer." Beam width, resolution, point density and scan latency are reported
as measured sensor properties (§8, §9), never hidden. "A ~$25 spinning sonar against a ~$99 spinning LiDAR."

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
| Result is tied to one specific course | Stated as a scope limit — the real experiment is deliberately one fixed course, and the classical pipeline is deliberately given the known room + cone map for that course (it's testing sensing/avoidance, not mapping). A `--course random`/`--course heldout` eval against *unseen* generated layouts (no privileged map) is a separate generalisation probe, not a deploy condition — see `docs/algorithm.md` |
| Odometry drift (dead-reckoned pose, no encoders) | Present in sim too (same open-loop integration); the continuous `TrackingLocalizer` scan-match bounds it every step against the known map, and the 30 s course is short. A gross drift shows up as the robot missing the goal disc on video |
| Blind start pose could favour a sensor | Start pose is not chosen per run — the robot is placed anywhere, any rotation, for both conditions; the sensor is alternated every run, so no systematic pose advantage can accrue to either. The approximate start pose is noted from the overhead video as a covariate |
| One robot, one unit of each sensor | Acknowledged; a stronger study repeats with several units |
| Sim/real code divergence (RTSG) | The classical pipeline has no training step to overfit — it's plain, deterministic code, so this threat is really "does the sim run the same code the robot runs." Handled structurally: `sim/rl/eval.py` and `src/robot/policy_runner.py` share the same `perception.py` / `localize.py` / `navigator.py`, not parallel reimplementations; the sim/real gap is measured, not assumed, via `--pinned` (deterministic sim numbers) vs. the real pilot result |
| A better result for one sensor could come from an implementation quirk, not the sensor itself | Both sensors run the *identical* controller code, differing only in `sensors.py`'s read function — no per-sensor tuning, no separate code paths to introduce an asymmetric bug |

## 10. Expected outcome

If the hypotheses hold: the LiDAR configuration threads the 14 cones with few or
no contacts and reaches the goal disc most runs; the ultrasonic configuration
loses echoes off the slanted cone faces (specular reflection) and off the wide
beam catching two cones at once, so it clips cones more often and reaches the
goal less reliably — a significantly higher collision rate and smaller mean
clearance. A balanced conclusion also credits the ultrasonic sensor: the spinning
turret costs about a quarter of the LiDAR (~$25 against ~$99 — and the bare
HC-SR04 is ~$3), it draws less power, and it is unaffected by lighting for this
task. The `--pinned` sim is expected
to over-predict the LiDAR's advantage (a clean sim has no smudged window, no
wheel slip, no odometry drift) — quantifying that gap against the randomised sim
and the real runs is part of the result.

## 11. Phase 2 — real-world robustness stress test

Because the controller is now a deterministic classical pipeline (§7), it is
expected to reach (or come very close to) **100% on the known course, both
sensors** (§10 is about the known-course comparison; this phase is a different
question). Once that's confirmed, the more interesting experiment is: **how
much does each sensor's success rate degrade under conditions its wall/cone
classifier was never built to expect?** This is where the sensor-physics
difference (§7a) should actually show up, rather than in a comparison where
both already do well.

**Independent variable:** which of the conditions below is present (in
addition to sensor type). **Dependent variables:** same as §4 (collision rate,
clearance, completion time), measured per condition per sensor.

Proposed conditions to test, chosen to separately probe sensor physics and the
classifier's shape assumptions:

1. **Fog / mist / dust in the air** — scatters and attenuates the lidar beam;
   sound is essentially unaffected. Expected to hurt lidar specifically.
2. **Thin strings or wires dangling at scan height** — sub-beam-width; the
   lidar's narrow pencil beam may graze inconsistently (miss on some sweeps),
   the sonar's wide cone picks it up more reliably (or clips it more often).
3. **Mirror, glossy, or glass surfaces** — specular dropout for lidar (the
   beam bounces away, no return), multipath/phantom-long returns for sonar.
4. **Soft, sound-absorptive fabric (felt, foam board)** — dark-surface
   dropout for lidar, a weak/absent echo for sonar.
5. **Fine mesh or chain-link screen** — the lidar's narrow beam can pass
   through gaps (partial transparency); the sonar's wide beam tends to read
   it as a solid wall.
6. **A transient dynamic obstacle** (a foot, a pet) crossing the course —
   matches neither the wall nor the cone shape model; tests whether it's
   correctly left unclassified and caught by the beam-reactive layer instead
   of the planner.
7. **Ambient ultrasonic-band noise** (a fan, a speaker) — jams the sonar's
   return specifically; lidar is unaffected.
8. **Direct sunlight or a strong IR source** — can saturate the lidar
   receiver; not a sonar problem.
9. **A non-cone-shaped obstacle** (a box corner, a chair leg) — tests whether
   the classifier correctly falls back to "wall/unknown" instead of
   misclassifying it as a cone with a wrong radius.
10. **A local floor slope or ramp** — violates the flat-2D-plane assumption
    both sensors' geometry depends on; can make the beam miss a chassis-height
    obstacle or return a false-close floor hit.

Each condition gets its own small run count (not the full 30/sensor — this is
a diagnostic phase, not the headline comparison) with the SAME frozen
controller and course, one condition changed at a time. Report per-condition,
per-sensor success rate and collision rate; the interesting number is the
**degradation relative to the clean-course baseline**, not the absolute rate.
