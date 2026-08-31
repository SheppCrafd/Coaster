# Procedure

This is the run-day protocol. Follow it the same way every session so the only
thing that changes between runs is what you *want* to change (the sensor and the
obstacle).

---

## Arena

- **2.0 m × 2.0 m** square on a matte hard floor (not carpet — wheel slip). Mark
  the outline with painter's tape.
- **Start zone:** a tape "T" on one edge, centered. The robot's rear axle sits on
  the crossbar, nose pointing at the opposite edge. Use a set-square or a taped
  jig so heading is the same every time (±2°).
- **Reference ruler:** tape a 30 cm ruler flat on the floor just inside one
  corner, fully visible to the overhead camera. Every clearance measurement is
  scaled from it.
- **Camera:** phone on a tripod (or shelf) directly above the arena center,
  landscape, whole arena in frame, 1080p/60fps if available (60 fps makes
  reaction-distance scoring easier). Same position every session — mark the tripod
  feet with tape.

## Obstacle set (buy/collect once, reuse forever)

| # | Object | Spec | Placement |
|--:|---|---|---|
| 1 | Cardboard box | ~20 cm cube, closed | Face square to the robot's path |
| 2 | Plastic bottle | 500 mL, empty, label off | Standing upright |
| 3 | Foam block / firm pillow | ~20–30 cm, no hard backing | Standing, broad face to robot |
| 4 | Rigid board | clipboard / plastic cutting board, ~20–30 cm | Tilted **35°** to the path, held by a bookend |
| 5 | Wooden dowel | **15 mm** diameter, ~30 cm tall, in a small stand | Vertical |

Photograph each obstacle next to a ruler and save to `docs/photos/`.

## Layouts

Five fixed obstacle positions inside the arena, each marked with a taped cross and
a label. One obstacle in the arena per run (the type under test goes on the marked
spot for that layout).

```
   +---------------------------+   edge opposite start
   |        (C)         (D)     |
   |                            |
   |            (E)             |
   |                            |
   |   (A)              (B)     |
   |                            |
   |            [ T ]           |   start zone
   +---------------------------+
```

- A: 60 cm ahead, 30 cm left of centerline
- B: 60 cm ahead, 30 cm right
- C: 130 cm ahead, 40 cm left
- D: 130 cm ahead, 40 cm right
- E: 90 cm ahead, on centerline

Rotate which layout each obstacle type uses across sessions (record it) so a
single spot's quirks (a floor seam, a glare patch) don't ride along with one
obstacle type.

## Lighting

- Overhead room lights on, blinds set for **300–500 lux** measured at arena
  center with your phone light-meter app (name the app in `LOG.md`).
- If doing the extended lighting factor: "dim" = one lamp, **~50 lux**; measure
  and record every session.

---

## Per-run checklist

1. **Battery:** measure motor-pack voltage. Must be **7.2–8.0 V**. If lower, swap
   to the charged pair and put the low pair on the charger.
2. **Config:** set the obstacle for this run on its layout mark. Confirm the
   sensor build matches the block schedule below.
3. **Mass check** (first run of each session): weigh the robot; confirm it matches
   the recorded target within ±10 g; adjust ballast.
4. **Speed check** (first run of each session): 1 m taped run, expect ~4.0 s.
5. Place robot in the start jig.
6. Start the overhead video. Say the run ID out loud (it's on the audio track).
7. Launch: `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --obstacle <#> --layout <A-E> --run <NN>`
8. Let it run until it (a) reaches the far edge, (b) collides, or (c) hits the
   30 s timeout. Hit the kill switch / key to stop.
9. `run_trial.py` prompts for anything it can't measure itself; it appends the row
   to `data/runs.csv`.
10. Stop the video. Reset robot to start. Next run.

Do **10 runs per (sensor, obstacle type)** = 100 runs core.

## Block order (counterbalanced)

Run in **sessions of 20** (one obstacle type, both sensors, alternating). Flip
which sensor starts each session.

| Session | Obstacle | Order within session |
|--:|--:|---|
| 1 | 1 | L U L U L U L U L U  U L U L U L U L U L |
| 2 | 2 | U L U L U L U L U L  L U L U L U L U L U |
| 3 | 3 | L U … |
| 4 | 4 | U L … |
| 5 | 5 | L U … |

(L = LiDAR build, U = Ultrasonic build.) Swapping the sensor every run is more
work but removes battery-drift and time-of-day bias — worth it. If a full sensor
swap between every run is impractical, do runs in sub-blocks of 5 and note it as a
limitation.

---

## Scoring rubric (done later, from video, sensor label hidden)

For each run record:

| Field | Definition | How |
|---|---|---|
| `collision` | **1** if any part of the robot contacts the obstacle or moves it; **0** otherwise. A run where the robot never gets within 40 cm of the obstacle (missed it entirely) is **excluded** and re-run. | Watch full video |
| `min_clearance_cm` | Smallest gap between robot's nearest point and the obstacle during the pass. If `collision=1`, record `0`. | Step to the closest frame; measure against the reference ruler (count pixels, scale) |
| `reaction_dist_cm` | Distance from robot nose to obstacle at the first frame the robot visibly changes heading to avoid it. Blank if it never reacts. | Frame-step; measure |
| `time_s` | Start-of-motion to far-edge crossing (or to collision). | Video timestamps |
| `notes` | Anything unusual: wheel slip, double-back, oscillation, sensor obviously lost the obstacle. | — |

Score **every** video first. Only after all scoring is done, join the
sensor↔run-ID key and add the `sensor` column. Then run `analysis/analyze.py`.

## Pilot gate (end of Week 4)

Before real data collection you must have:
- [ ] 5 clean runs per sensor with no code changes needed
- [ ] Scan latency measured for both sensors, written down
- [ ] Speed reproducible to ±0.3 s over 1 m
- [ ] Video scoring tried on 3 pilot runs by two people, clearances agree within 2 cm
- [ ] `avoidance.py` committed and tagged `pilot-frozen`

If any box is unchecked, fix it before collecting data you'll have to throw away.
