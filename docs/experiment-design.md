# Experiment Design

## 1. Question

How does **sensor type** (360° time-of-flight LiDAR vs. sweeping ultrasonic
rangefinder) affect an autonomous ground robot's **obstacle-avoidance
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

- **H1 (directional).** The LiDAR-guided robot will have a significantly lower
  mean collision rate than the ultrasonic-guided robot.
- **H2 (interaction).** The performance gap between sensors will be largest for
  **soft** and **angled** obstacles and smallest for a **flat hard** obstacle.
- **H3.** The LiDAR-guided robot will begin its avoidance turn at a greater
  distance from the obstacle (larger "reaction distance") and pass with a larger
  minimum clearance.
- **H0 (null).** Sensor type has no effect: mean collisions(LiDAR) =
  mean collisions(ultrasonic), and mean clearance(LiDAR) = mean clearance(ultrasonic).

Significance level **α = 0.05**, chosen before any data is collected. Because five
obstacle types are each tested separately, a Bonferroni-corrected threshold of
**α = 0.01** (0.05 / 5) is also reported for the per-obstacle tests.

## 4. Variables

| Role | Variable | Levels / unit | How set or measured |
|---|---|---|---|
| **Independent** | Sensor type | Categorical: `LiDAR`, `Ultrasonic` | Physically swap the sensor; set `--sensor` flag |
| **Dependent (primary)** | Collision | 0 / 1 per run (→ collisions per 10-run block) | Scored from overhead video |
| Dependent (secondary) | Success rate | % of runs with no contact | Derived from collision column |
| Dependent (secondary) | Minimum clearance | cm | Overhead video + reference ruler in frame |
| Dependent (secondary) | Reaction distance | cm | Distance to obstacle at the frame the robot starts turning |
| Dependent (secondary) | Course completion time | s | Stopwatch / video timestamps |
| Dependent (diagnostic) | Scan latency | ms per full scan | Logged by the robot (LiDAR ≈ 100 ms; servo sweep ≈ measured) |

### Controlled variables (held constant)

| Controlled | Value / method |
|---|---|
| Robot chassis, wheels, mass | Same 4WD chassis for both conditions; ballast added so mass is equal after sensor swap (weigh on kitchen scale, record grams) |
| Drive speed | Fixed PWM duty → target **0.25 m/s**; verified over a 1 m taped run each session |
| Avoidance algorithm | Identical `avoidance.py`; only `sensors.py` differs. STOP threshold = **30 cm**, pivot time = fixed, free-space windows = fixed (see §7) |
| Sensor mounting height | LiDAR scan plane **and** HC-SR04 acoustic axis both at **70 mm** above floor, both on the robot centerline, both facing straight ahead at rest |
| Arena | 2.0 m × 2.0 m, matte hard floor, same room |
| Obstacle identity & position | 5 fixed layouts, marked on the floor with tape; same physical objects every session |
| Lighting | 300–500 lux, measured each session with a lux meter / phone app; runs paused if outside band |
| Battery voltage | Only run with motor pack at **7.2–8.0 V**; measured before every run; recharge/swap when it drops |
| Start pose | Taped start mark + alignment jig |
| Operator | Same person releases the robot and starts recording every run |
| Trials per cell | 10 |

## 5. Test matrix

Five obstacle types, chosen to probe the physics in §2:

| # | Obstacle | Property being probed | Prediction |
|---|---|---|---|
| 1 | Cardboard box, face perpendicular to path | Flat hard reference | Both sensors do well |
| 2 | Round plastic bottle (empty, ~7 cm dia.) | Curved hard — scatters both beams | Small LiDAR advantage |
| 3 | Foam block / firm pillow | Soft, sound-absorbing | Large LiDAR advantage |
| 4 | Rigid board tilted 30–45° to the path | Angled hard — deflects sound echo | Large LiDAR advantage |
| 5 | 15 mm wooden dowel (thin vertical pole) | Thin — tests angular resolution / narrow miss | Depends; report both |

Optional 6th if time allows: **matte-black panel** (tests LiDAR on low-reflectivity
surfaces — a known LiDAR weakness, good for a balanced conclusion).

### Core design

10 trials × 2 sensors × 5 obstacle types = **100 runs**.

### Extended design (if Week 5 has time)

Add a second **lighting** factor (bright ~500 lux vs. dim ~50 lux): 200 runs.
Expected result: neither sensor changes much — a clean demonstration that both are
light-independent, and a fair point in the ultrasonic sensor's favor.

## 6. Reducing bias

- **Run order.** Do not run all LiDAR trials then all ultrasonic trials (battery
  age, floor dust, and time of day would confound the sensor). Use the
  counterbalanced block order in `docs/procedure.md` and randomize obstacle order
  within each session with a die or `random.shuffle`.
- **Blind scoring.** Save each run's video as `run_<id>.mp4` with the sensor
  *not* in the filename. A helper (or a lookup table you don't look at until
  scoring is done) holds the sensor↔id mapping. Score every video for
  collision / clearance / reaction distance, *then* join the sensor labels.
- **Frozen code.** After the Week 4 pilot, tag the code (`git tag pilot-frozen`)
  and do not touch `avoidance.py` again. Any change = restart data collection.
- **Pre-registered analysis.** The statistics in §8 are decided now, before data
  exists, so results can't be reverse-engineered into significance.

## 7. The single avoidance algorithm (identical for both sensors)

Both sensors expose the same function:

```
scan() -> list of (angle_deg, distance_cm)   for angle_deg in ANGLES
ANGLES = [-90, -75, -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60, 75, 90]
```

- **LiDAR** builds this list by taking, for each target angle, the nearest
  measured point from the latest 360° cloud (0° = straight ahead).
- **Ultrasonic** builds this list by stepping the servo to each angle, firing the
  HC-SR04, and converting echo time to distance.

The avoidance logic then runs unchanged:

```
front  = min(distance for angle in [-20, +20])
if front > STOP_CM (= 30):
    drive forward at V
else:
    left_free  = mean(distance for angle in [+30 .. +90])
    right_free = mean(distance for angle in [-90 .. -30])
    pivot toward the freer side for PIVOT_MS
    re-scan
```

`STOP_CM`, `V`, `PIVOT_MS`, and the angle windows are constants shared by both
conditions. **This is the core of the "controlled variables" argument** and should
be a diagram on the board: *same brain, different eyes.*

## 8. Data analysis (decided in advance)

All analysis is done on the laptop with `analysis/analyze.py`
(pandas + scipy + matplotlib; statsmodels for ANOVA).

| Question | Data | Test | Reported |
|---|---|---|---|
| Does sensor type affect collisions overall? | collision (0/1), all 100 runs | χ² test of independence, sensor × collision (2×2), and sensor × obstacle-type on collision counts | χ², *p*, Cramér's V |
| Per obstacle type: fewer collisions with LiDAR? | collision (0/1), 20 runs/type | Fisher's exact test (2×2) | *p*, odds ratio; flag vs α=0.05 and α=0.01 |
| Does LiDAR give more clearance? | minimum clearance (cm) | Two-sample *t*-test per obstacle type (Welch); Mann–Whitney U if Shapiro–Wilk rejects normality | mean diff, 95% CI, Cohen's *d* |
| Is the gap bigger for soft/angled? (H2) | minimum clearance (cm) | Two-way ANOVA: sensor × obstacle type, test the **interaction** term | F, *p* for interaction; interaction plot |
| Reaction distance (H3) | reaction distance (cm) | Two-sample *t*-test per obstacle type | mean diff, 95% CI, Cohen's *d* |

**Power / limitations to state in the write-up.** With 10 runs per cell the
design can reliably detect only *large* effects (Cohen's *d* ≳ 1.3, or a shift
from ~10% to ~70% collision rate). Non-significant results therefore mean "no
large effect found," not "no difference." List every uncontrolled factor: wheel
slip, floor-dust accumulation, battery sag within the 7.2–8.0 V band, servo-sweep
latency making the ultrasonic robot effectively slower to react (this is a real
property of the sensor-as-used, not a flaw — report it, don't hide it), and the
small, non-random obstacle sample.

## 9. Threats to validity & how they're handled

| Threat | Handling |
|---|---|
| Ultrasonic servo sweep is slower than LiDAR's 10 Hz spin | Measure and report scan latency for both; discuss as an inherent trade-off; optionally cap LiDAR update rate to match |
| LiDAR close-range blind zone (~2 cm) vs. HC-SR04 min range (~2 cm) | STOP threshold (30 cm) is far above both |
| Battery voltage drives motor speed | Voltage checked every run; narrow allowed band; speed re-verified each session |
| Experimenter unconsciously "helps" the better sensor | Fixed release jig, same operator, blind video scoring |
| Only 5 obstacles — not the whole world | Framed explicitly as a screening study; conclusions limited to these categories |
| One robot, one of each sensor (no unit-to-unit variation) | Acknowledged; a stronger study would test 3 sensors of each type |

## 10. Expected outcome

If the hypotheses hold: LiDAR shows near-zero collisions across all obstacle
types; ultrasonic is comparable on obstacle #1, degrades on #2, and fails
frequently on #3 and #4, with a statistically significant sensor × obstacle-type
interaction on clearance. A balanced conclusion also notes ultrasonic's
advantages: ~15× cheaper, lower power, no spinning parts, and (from the optional
lighting factor) equally light-independent for this task.
