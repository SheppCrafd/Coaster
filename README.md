# LiDAR vs. Ultrasonic — Autonomous Robot Obstacle Avoidance

A physical science-fair project comparing two obstacle-detection sensors on **one
identical robot**: a 360° spinning time-of-flight **LiDAR** vs. a sweeping
**ultrasonic** rangefinder.

> **Research question.** How does sensor type (360° LiDAR vs. sweeping ultrasonic
> sonar) affect an autonomous robot's obstacle-avoidance performance?

> **Hypothesis.** Because LiDAR uses a narrow (~0.8°) light beam that is largely
> unaffected by surface softness or approach angle, while an ultrasonic sensor has
> a wide (~20–30°) sound beam that loses signal on angled or sound-absorbing
> surfaces, the LiDAR-guided robot will have **significantly fewer collisions and
> a larger safe stopping margin**, and the gap will be **largest for soft and
> angled obstacles**.

The robot's "brain" (avoidance algorithm, speed, chassis, motors) is held
constant. Only the sensor and the code that reads it change. See
[`docs/experiment-design.md`](docs/experiment-design.md) for the full method.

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
  procedure.md                arena spec, obstacle set, per-run protocol, scoring rubric
  timeline.md                 6-week schedule with checkboxes
  safety.md                   laser class, battery handling, moving-robot safety
data/
  runs.csv                    data-collection template (headers + example rows)
analysis/
  analyze.py                  loads runs.csv -> stats + charts
  requirements.txt            Python packages for the analysis (runs on the laptop)
src/robot/
  sensors.py                  shared Scan interface + LiDAR and Ultrasonic classes
  motors.py                   motor + drive helpers
  avoidance.py                the ONE avoidance algorithm both sensors feed
  run_trial.py                entry point:  python run_trial.py --sensor lidar
poster/
  board-outline.md            tri-fold board section-by-section
```

## Status / next action

- [ ] Read `docs/experiment-design.md` and `docs/bill-of-materials.md`
- [ ] Place orders — **order the LiDAR first** (longest shipping)
- [ ] Follow `docs/timeline.md` from Week 1
