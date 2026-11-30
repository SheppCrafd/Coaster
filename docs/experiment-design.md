# The design of the experiment

The robot's program follows fixed rules and is identical for both sensors. Record the exact Git
revision for every benchmark set (see [`how-it-works.md`](how-it-works.md)).

Select one course profile before evaluation: the standard 20 by 12 ft course with 14 cones, or
the mini 10 by 6 ft course with 7 cones. Do not mix profiles in a result table. Unless a section
explicitly says otherwise, the details below describe the standard course; the mini dimensions,
coordinates, and marked start are in [`mini-course.md`](mini-course.md).

![Standard Coaster course map](figures/course_map.png)

## 1. The question

How does the **type of sensor** (a 360° laser distance sensor, "LiDAR", or a 360° spinning ultrasonic sound sensor, "sonar")
change how well a self-driving ground robot **avoids obstacles**?

## 2. Background (why this is worth testing)

Self-driving cars and robot vacuum cleaners must notice obstacles and steer round them. There are two common ways to sense them:

- **LiDAR** fires a narrow pulse of infrared laser light and times how long the reflection takes to come back ("time of flight").
  The LD19 module spins this beam in a full circle about 10 times a second. It has about **0.8° between readings**, and it is
  accurate to ±45 mm from 0.02 to 12 m. Light bounces off almost any solid surface whatever the angle, and the sensor is rated to
  work in up to 30,000 lux (bright indoor light, or shade).
- **Ultrasonic sonar** (the HC-SR04) sends out a pulse of sound at about 40 kHz and times the echo. The beam is wide, roughly a
  **30° cone** (about ±15°). Sound reflects like light off a mirror: a surface tilted more than about 15° from square-on bounces
  the echo away from the receiver. Soft or porous materials (foam, fabric) soak up the pulse. Published tests show that measuring
  soft targets succeeds less than half the time beyond about 1 m.

These physical differences predict *where* each sensor should fail. This experiment measures whether those predicted failures
really change how well a robot avoids things.

## 3. The hypotheses

(A hypothesis is a prediction that the experiment can prove wrong.)

**Only one thing changes: the type of sensor.** Everything else is kept the same (section 4), including a single fixed obstacle
course that never changes between runs.

- **H1 (the main prediction).** With the same robot, program, speed and course, the **LiDAR** version will finish significantly more
  runs without touching anything (a lower collision rate) than the **ultrasonic** version.
- **H2 (a second prediction).** The LiDAR version will pass obstacles with a bigger **smallest gap**, and will start to avoid them
  from a greater **reaction distance**.
- **H0 (the "nothing is different" prediction).** The type of sensor makes no difference: the collision rate of the LiDAR equals
  the collision rate of the ultrasonic version, and the average gap of the LiDAR equals the average gap of the ultrasonic version.

The test uses a significance level of **α = 0.05**, fixed before any data is collected. (That means a result counts as significant
if there is less than a 5% chance of seeing it when nothing is really different.)

## 4. The variables

| Role | Variable | Values or unit | How it is set or measured |
|---|---|---|---|
| **What we change (the only one)** | Type of sensor | Two choices: `LiDAR`, `Ultrasonic` | Swap the sensor module on the shared mount, and set the `--sensor` flag |
| **What we measure (main)** | Collision | 0 or 1 for each run | Scored from the overhead video, without knowing which sensor was used |
| What we measure (second) | Success rate | % of runs that stayed in the target circle for 10 s | The `outcome` column (`cleared`), scored from the video |
| What we measure (second) | Smallest gap | cm | Overhead video, with a ruler in the picture for scale |
| What we measure (second) | Reaction distance | cm | The distance to the first obstacle at the frame where the robot starts to turn |
| What we measure (second) | Time to finish the course | s | Time stamps in the video |
| What we measure (to diagnose problems) | Scan delay | ms for each scan | Logged by the robot |

### What we keep the same (everything that is not the sensor)

| What is kept the same | The value, or how |
|---|---|
| The chassis, wheels and motors | One robot (two driven wheels and a front caster). The sensor module swaps on a shared mount (press it straight down until both clips click; the wiring plugs itself in; no tools). Nothing else is touched. |
| The robot's weight | Weighed after each swap. Nuts in the LiDAR module's weight wells make the two builds weigh the same within ±10 g. |
| The driving speed | A fixed motor power gives a target of **0.25 m/s**. It is checked again over a 1 m taped line at the start of every session. |
| The program | One **fully rule-based** program (seeing, finding the position, and navigating; section 7, and `docs/how-it-works.md`; no neural network). It receives the same stream of 2 numbers (direction, distance) at 50 per second, and sends out the speed and the turn rate 50 times a second. The code is identical for both sensors; record the evaluated revision with the results. Only the sensor driver in `sensors.py` differs between the two conditions. `avoidance.py`, which stops at 30 cm, is an optional simple reference controller and is scored separately. |
| The sensor height and aim | The LiDAR's scanning level **and** the HC-SR04's sound axis are both **101 mm** above the floor (set by the printed mounts; see `hardware/`), on the robot's centre line, facing straight ahead when at rest. |
| **The obstacle course** | **ONE fixed layout**, the standard cone course: a 20 × 12 ft area, **14 identical traffic cones** at generated positions, and a fixed 3 ft target circle at the far end. It is built once, taped down, and never moved. The full description is in `docs/procedure.md#the-course`, and the copy the computer reads is `src/robot/course.py`. |
| The arena | 20 × 12 ft (6.10 × 3.66 m), a smooth hard matte floor, with a **solid wall on all four sides** along the tape line, in the same room with the same tape marks. The walls are paper held by printed corner brackets ($0, the main plan) or coroplast (the tested fallback); see `docs/bill-of-materials.md`. |
| The lighting | 300 to 500 lux, measured every session. Runs are paused if it goes outside that range. |
| The battery voltage | The motor pack at **7.2 to 8.0 V**, measured before every run. Recharge or swap it when low. |
| Where the robot starts | **Not told, and varied**: put down anywhere with the rear axle at least 20 cm from every cone, wall, and the edge of the target, facing any direction (`docs/procedure.md#the-course`). The simulation chooses starts by the same rule. This does not bias the result, because the sensor alternates on every run, so neither sensor gets systematically easier starts. |
| The operator | The same person puts the robot down and starts the recording on every run. |
| The number of trials | 30 for each sensor, so **60 runs** in all (see section 5). |

## 5. The fixed course, and how many runs

One cone course, built once and taped down, is used for **every** run. The full description and a drawing are in
`docs/procedure.md#the-course`.

- **The outline** is 20 ft × 12 ft (6.096 × 3.6576 m). The origin is at the start-end corner, and +X runs along the length towards the target.
- **14 identical printed cones** (4 in across at the base, 9 in tall, narrowing to 30 mm across at the top) at fixed positions. You draw round
  each base on the tape, so it goes back exactly.
- **The target circle** is fixed at the far end, in the middle: X = 5.84 m, Y = 1.83 m, 3 ft across. It never moves.
- **Success** means the whole outline of the robot is inside the target circle, **held for 10 s**. **Failure** means touching any cone or wall.
   There is a **time out** at 120 s of driving: a normal trip of 30 s, plus the 10 s hold, plus extra room for the careful approaches that the
  close-range safety layer causes.

Every cone is the same object, so **the type of cone is not a variable**. It is a fixed property of the one course. The mechanism being tested
is the **shape of the beam**. The LD19's thin pencil of light (about 0.8°) can see the gaps between cones and updates about 10 times a second. The
HC-SR04's cone of about 30° reports only the nearest thing anywhere in a wide wedge, and its head sweeps round far more slowly. So the same gap is
much harder for it to see and to commit to. The only thing that changes between runs is which sensor is fitted. The start positions vary by the rule
above, and alternating the sensor on every run stops either one from getting systematically easier starts.

**How many runs:** 30 runs for each sensor, alternating the sensor on every run (section 6), so **60 runs**. Thirty in each group gives a usable chance
of detecting the big difference in collision rate that H1 predicts (for example, a change from about 15% to about 55% with a power of about 0.8; "power"
is the chance of detecting a difference that is really there).

### The simulation as a companion

Before any real runs, the simulation ([`simulation.md`](simulation.md)) runs the same program hundreds of times for each sensor, using the real rule for
where the robot starts, with every physical factor that varies from build to build and run to run drawn at random. Its predicted success rate,
collision rate and gaps are recorded as the prediction made in advance. After the real runs, the comparison shows how far reality
lands from the simulated results, and which modelled factor explains the difference. Faults that mean the robot is broken rather than imperfect (the Pi
restarting, bad grounds, a dead sensor) are deliberately not modelled.

## 6. Reducing bias

- **The order of the runs.** Do not run all the LiDAR trials and then all the ultrasonic trials. (Battery age, floor dust and the time of day would
  then be mixed up with the sensor.) **Switch sensor on every run** (L, U, L, U, ...), and change which sensor starts each session.
- **Scoring without knowing the sensor.** Save each run's video as `run_<id>.mp4`, with the sensor *not* in the file name. A helper (or a lookup table
  that you do not look at until scoring is finished) holds the list of which sensor went with which run number. Score every video for collision,
  gap and reaction distance, *then* join the sensor labels.
- **Frozen code.** Before collecting benchmark data, tag the project (`git tag release-eval`) and do not modify `avoidance.py`, `perception.py`, `localize.py`
  or `navigator.py` again. Any change means starting the data collection again.
- **Analysis decided in advance.** The statistics in section 8 are decided now, before any data exists, so the results cannot be bent afterwards to look
  significant.

## 7. The single program (identical for both sensors)

Both sensors give the program the **same stream of 2 numbers**, 50 times a second. Nothing else reaches it:

```
read_stream(dt) -> (direction in degrees, distance in cm)      one beam reading every 1/50 s
```

Both sensors are **360° spinning scanners**, so both produce this stream in the same way:

- The **LiDAR** moves a *pretend* sweep direction on by about 9° each step. It returns the nearest point near that direction from its rolling store of
  readings (0° is straight ahead).
- The **ultrasonic** sensor returns the real angle of the turning head, from the **AS5600** angle sensor, plus one HC-SR04 ping. The angle sensor gives the
  direction the same way the LD19 reports its own.

### 7.1 The main program (scored, and frozen for all 60 runs)

The program is **fully rule-based: no neural network, and no training for each sensor**. On every control step (about 50 a second):

1. A shape-based sorter (`classify_scan`, which groups nearby readings and fits a line and a circle) separates wall readings from cone-shaped readings.
2. A lasting map of cones, which starts from the known 14-cone layout and is extended with anything newly found, feeds a path plan (A*, planned again on every step)
   and steering that aims at a point just ahead on the path (pure pursuit).
3. The robot's position comes from a search at the start. It tries many possible positions against the known room rectangle **and** the known 14-cone map. The lopsided
   cone layout settles which end of the room is which (the 180° front-or-back question) directly, in the same pass, with no separate learned part. After that, a
   continuous search over a small area removes the drift in the robot's own position counting for the rest of the run.

The deployed controller is rule-based and deterministic.

**The robot is never told where it starts.** It is put down anywhere, facing any direction. Its own position counting starts from a fixed reference of `(0, 0, 0)` at
power-on, and it finds its true position by matching its scan against the known room and cone map (`docs/how-it-works.md`). **The code is identical for both
sensors**; only the sensor driver in `sensors.py` differs. This is the heart of the argument that everything else is kept the same: same program, different sensor.

### 7.2 The simple reference program (optional, for reference only)

`src/robot/avoidance.py` makes three comparisons on the same stream, after reducing it to the smallest distances in front, to the left, and to the right:

```
front, left, right = sectors(stream)        # the front zone is ±20°, the sides are 30 to 90°
if front > 30 cm:  go forward
else:              turn towards the side with more room
```

Record the evaluated revision alongside its results. It is used for only a handful of reference runs (to see how much the full program adds over three
comparisons), logged separately from the 60 scored runs.

### 7a. The same design, but NOT the same field of view

Both sensors spin a full 360°, and both report their own angle (the LD19 in its data packets, the head from the AS5600). What is **not** matched is the physics
of the beam. That is deliberate. The shape of the beam **is the mechanism through which the changed variable acts**, so making it equal would remove the experiment.

| Property | LD19 LiDAR | HC-SR04 spinning head | Matched? |
|---|---|---|---|
| Mounting height | 101 mm | 101 mm | **Yes (kept the same)** |
| Coverage | 360° | 360° | **Yes (both spin)** |
| The data given to the program | one `(direction, distance)` reading every 1/50 s | one `(direction, distance)` reading every 1/50 s | **Yes (kept the same)** |
| The program | the frozen rule-based program: seeing, position finding, navigating; identical code; nothing trained for each sensor | the frozen rule-based program: seeing, position finding, navigating; identical code; nothing trained for each sensor | **Yes: identical code** |
| The beam for each reading | a thin pencil of about 0.1 to 0.5° | a cone of about ±15° | No: this *is* the variable |
| Angle between readings | about 1° (about 450 points a turn) | about 18 to 36° (about 20 points a turn: 20 pings a second divided by 1.0 turns a second) | No: this *is* the variable |
| Time for one full scan | about 0.1 s (10 Hz) | about 1.0 s (1.0 turns a second, measured) | No: part of the sensor |
| Up-and-down view | about 0° (one level) | a cone of about ±15° | No: part of the sensor |

The spinning head makes the two sensors the same in design: the same spinning-scanner robot, with a laser or an ultrasonic transducer. The beam width,
resolution, number of points and scan time are reported as measured properties of the sensors (sections 8 and 9). In cost, it is a spinning ultrasonic head at
about $28 against a LiDAR at about $70.

## 8. Analysing the data (decided in advance)

All the analysis is done on the laptop with `analysis/analyze.py` (using pandas, scipy and matplotlib). There is one thing that changes and two groups of 30, so the
tests are simple ones that compare two groups.

| Question (hypothesis) | Data | Test | What is reported |
|---|---|---|---|
| Does the type of sensor change whether the robot hits something? (H1) | `collision`, 0 or 1, 30 against 30 | A 2×2 χ² (chi-squared) test of independence (with Yates's correction), and Fisher's exact test as a check | χ², *p*, Cramér's V and the odds ratio, and a 95% confidence interval (the range the true value probably lies in) for the difference in rates |
| Does the LiDAR pass with more room? (H2) | `min_clearance_cm` | A Welch two-sample *t*-test, or the Mann–Whitney U test if the Shapiro–Wilk test shows the data are not normally spread | the difference in the means, its 95% confidence interval, and Cohen's *d* (the size of the difference) |
| Does the LiDAR react sooner? (H2) | `reaction_dist_cm` | Welch *t*-test or Mann–Whitney | the difference in the means, its 95% confidence interval, and Cohen's *d* |
| To diagnose problems | `scan_latency_ms`, `time_s`, the achieved steps per second | the average ± the spread for each sensor | a table |
| Real compared with simulation | the real `collision` and `min_clearance_cm` against `rl_eval.csv` (random, and `--pinned`) | an overlay, and a confidence interval for the difference in the means | how many standard deviations the real result lies from the average of the randomly varied simulation, for each sensor |

**Test strength and scope limits.** Thirty in each group can detect a large gap in collision rate (about 15% against about 55% at a
power of 0.8), but not a small one. A result that is not significant means "no large effect was found", not "no difference". Name every factor that was not controlled: wheel
slip, a build-up of floor dust, battery sag inside the 7.2 to 8.0 V band, and the spinning head making the ultrasonic scan slower (about 0.8 s a turn against about 0.1 s). That
last one is a real property of the sensor as it is used, so report the measured delay and do not hide it. The result applies to **this one course**. A different mix of obstacles
could change it.

## 9. Threats to a fair result, and how each is handled

| Threat | How it is handled |
|---|---|
| The ultrasonic head turns more slowly (about 1.0 turns a second) than the LiDAR (10 Hz) | Measure and report the scan delay for both, and discuss it as a trade-off that comes with the sensor |
| The LiDAR's blind zone (about 2 cm) against the HC-SR04's shortest range (about 2 cm) | The stopping distance (30 cm) is far above both |
| Battery voltage changes the motor speed | The voltage is checked on every run, the allowed band is narrow, and the speed is checked again every session |
| The experimenter unconsciously "helps" the better sensor | A fixed way of putting the robot down, the same operator, scoring the videos without knowing the sensor, and alternating the sensor order |
| The result is tied to one particular course | This is stated as a limit on what the project covers. The real experiment is deliberately one fixed course, and the rule-based program is deliberately given the known room and cone map for that course (it tests sensing and avoiding, not mapping). An evaluation with `--course random` or `--course heldout` on *unseen* generated layouts (with no map handed over) is a separate test of how well it generalises, not a condition of the real experiment. See `docs/how-it-works.md`. |
| Drift in the robot's own position counting (from the gyro and the wheel sensors) | It is modelled in the simulation using the same sensors' resolution and error. The continuous `TrackingLocalizer` scan match keeps it in check against the known map. A large drift would show on the video as the robot missing the target circle. |
| The start position, which the robot is not told, could favour one sensor | The start position is not chosen separately for each run: the robot is put down anywhere, in any direction, for both conditions, and the sensor alternates on every run. So neither sensor can gain a systematic advantage from the start position. The approximate start position is noted from the overhead video as an extra thing to check. |
| One robot, and one unit of each sensor | This is acknowledged. A stronger study would repeat the work with several units. |
| The simulation does not match the robot | The simulation imports the robot's own `perception.py`, `localize.py`, `navigator.py` and `footprint.py`. `hardware/verify_fit.py` checks that its sizes equal the 3D design. The remaining factors that have not been measured are listed in `BUILD.md`, section 3.4, and are measured on the built robot. The gap that remains is measured by comparing the real results with the prediction. |
| A better result for one sensor could come from a quirk in how it is implemented, not from the sensor itself | Both sensors run the *identical* program code, and differ only in the read function in `sensors.py`. There is no tuning for each sensor and no separate code path where a lopsided bug could creep in. |

## 10. The expected outcome

If the hypotheses hold: the LiDAR version threads through the 14 cones with few or no touches and reaches the target circle on most runs. The ultrasonic version loses
echoes off the slanted faces of the cones (the mirror-like reflection) and off the wide beam catching two cones at once. So it clips cones more often and reaches the target less
reliably. That would show up as a significantly higher collision rate and a smaller average gap. A balanced conclusion also gives the ultrasonic sensor credit. The spinning head
costs well under half as much as the LiDAR (about $28 against about $70, and the bare HC-SR04 is about $3), it uses less power, and the lighting does not affect it. The `--pinned`
simulation (with no random variation) is expected to over-predict the LiDAR's advantage, because a clean simulation has no smudged window, no wheel slip and no drift in the position
counting. Measuring that gap against the randomly varied simulation and against the real runs is part of the result.

## 11. Phase 2: a stress test of robustness in the real world

If both sensors clear nearly every run on the known course, the main comparison will show little difference. A follow-up question then becomes more useful: **how much does each sensor's
success rate fall under conditions that its wall-or-cone sorter was not built to expect?** This is where the difference in the sensors' physics (section 7a) should really show, rather than in a
comparison where both already do well.

**What we change:** which of the conditions below is present (as well as the type of sensor). **What we measure:** the same as in section 4 (collision rate, gap, time to finish), measured for
each condition and each sensor.

The proposed conditions to test were chosen to probe the physics of the sensors and the shape assumptions of the sorter separately:

1. **Fog, mist or dust in the air.** It scatters and weakens the laser beam, and sound is hardly affected. Expected to hurt the LiDAR in particular.
2. **Thin strings or wires hanging at the scanning height.** They are thinner than the beam. The LiDAR's narrow pencil may graze them unevenly (missing on some sweeps). The sonar's wide cone picks them
   up more reliably (or clips them more often).
3. **Mirrors, shiny surfaces or glass.** The LiDAR loses the return (the beam bounces away). The sonar gets ghost echoes that read too long.
4. **Soft fabric that soaks up sound (felt, foam board).** The LiDAR loses the return from a dark surface, and the sonar gets a weak echo or none.
5. **A fine mesh or chain-link screen.** The LiDAR's narrow beam can pass through the gaps (it partly sees through). The sonar's wide beam tends to read it as a solid wall.
6. **A moving obstacle** (a foot, a pet) that crosses the course. It matches neither the wall shape nor the cone shape. This tests whether it is correctly left unsorted and caught by the
   close-range safety layer instead of by the planner.
7. **Background noise in the ultrasonic range** (a fan, a speaker). It jams the sonar's return in particular. The LiDAR is not affected.
8. **Direct sunlight or a strong infrared source.** It can overload the LiDAR's receiver. It is not a problem for the sonar.
9. **An obstacle that is not cone-shaped** (the corner of a box, a chair leg). This tests whether the sorter correctly falls back to "wall or unknown", instead of calling it a cone with a wrong
   radius.
10. **A local slope or ramp in the floor.** It breaks the assumption of a flat 2-D plane that both sensors' geometry depends on. It can make the beam miss an obstacle at the height of the chassis, or
    return a false close reading off the floor.

Each condition gets its own small number of runs (not the full 30 for each sensor, because this is a diagnostic phase and not the main comparison). It uses the SAME frozen program and course, and
changes one condition at a time. Report the success rate and the collision rate for each condition and each sensor. The interesting number is the **fall compared with the clean-course baseline**,
not the absolute rate.
