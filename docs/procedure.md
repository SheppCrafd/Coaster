# Procedure

This is the run-day protocol. Follow it identically every run so the **only** thing
that ever changes is the sensor bolted on the front mount. The obstacle course is
built once and never moved.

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

## The fixed obstacle course (build once, tape down, never move)

Three obstacles, always the same objects in the same spots and orientations. All
positions are from the **start line**, along the robot's straight-ahead heading
(+ahead) and across it (+left).

| ID | Object | Spec | Position (ahead, across) | Orientation |
|--:|---|---|---|---|
| A | Cardboard box | ~20 cm cube, closed, taped shut | 60 cm ahead, 0 cm | One face square to the robot's path |
| B | Foam block / firm pillow | ~25 cm, no hard backing | 120 cm ahead, 30 cm **left** | Broad face toward the robot |
| C | Rigid board | clipboard / cutting board, ~25 cm tall | 160 cm ahead, 25 cm **right** | Tilted **35°** to the path, held upright by a bookend |

- Draw around each object's base with a permanent marker on painter's tape so it
  goes back in exactly the same place if bumped.
- Photograph the whole course from the start line and from above, with a ruler in
  frame, and save to `docs/photos/`. Re-shoot if anything is ever moved.
- **Do not change the course after the pilot.** If an obstacle is destroyed,
  replace it with an identical one and note it in `LOG.md`.

## Lighting

- Overhead room lights on, blinds fixed. Measure **300–500 lux** at the course
  centre with a phone light-meter app (name the app in `LOG.md`); pause runs if
  it drifts outside the band. Same lighting for every run.

---

## Per-run checklist

1. **Course check:** every obstacle is on its taped outline, right orientation.
2. **Battery:** motor-pack voltage **7.2–8.0 V**. If lower, swap to the charged
   pair and charge the low pair.
3. **Sensor:** confirm the correct module (LiDAR mast **or** sonar turret) is bolted to the front mount for this run's slot in the order below.
4. **Mass check** (first run of each session, and after every sensor swap): weigh
   the robot; match the recorded target within ±10 g; add/remove coins in the
   ballast well.
5. **Speed check** (first run of each session): 1 m taped run, expect ~4.0 s.
6. Place the robot in the start jig.
7. Start the overhead video. Say the run ID out loud.
8. Launch (RL policy = the graded controller):
   `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --policy sim/rl/checkpoints/policy_<sensor>.onnx --session N --run <NN>`
   (the optional out-of-competition reflex runs drop `--controller policy`; log them separately)
9. Let it run until it (a) crosses the far edge, (b) collides, or (c) hits the
   30 s timeout. Kill switch to stop.
10. `run_trial.py` prompts for what it can't measure; it appends the row to
    `data/runs.csv`.
11. Stop the video. Reset the robot to the start. Next run.

**60 runs total: 30 LiDAR + 30 ultrasonic.**

## Run order

Alternate the sensor every run. Do it in **6 sessions of 10** (5 L + 5 U each),
flipping which sensor starts:

| Session | Order (L = LiDAR mast, U = sonar turret) |
|--:|---|
| 1 | L U L U L U L U L U |
| 2 | U L U L U L U L U L |
| 3 | L U L U L U L U L U |
| 4 | U L U L U L U L U L |
| 5 | L U L U L U L U L U |
| 6 | U L U L U L U L U L |

Swapping the module every run is the price of removing battery-drift and
time-of-day bias — do it. Each swap = 4 bolts on the shared front mount + a mass
re-check (step 4).

---

## Scoring rubric (done later, from video, sensor label hidden)

For each run record:

| Field | Definition | How |
|---|---|---|
| `collision` | **1** if any part of the robot contacts or moves **any** of the three obstacles during the run; **0** if it reaches the far edge untouched. | Watch full video |
| `min_clearance_cm` | Smallest gap between the robot's nearest point and **any** obstacle across the whole run. If `collision=1`, record `0`. | Step to the closest frame; measure against the reference ruler |
| `reaction_dist_cm` | Distance from the robot's nose to **obstacle A** (the box) at the first frame the robot visibly turns to avoid it. Blank if it never reacts. | Frame-step; measure |
| `time_s` | Start-of-motion to far-edge crossing (or to collision). | Video timestamps |
| `notes` | Anything unusual: wheel slip, double-back, oscillation, sensor obviously lost the obstacle. | — |

Score **every** video first. Only after all scoring is done, join the
sensor↔run-ID key and add the `sensor` column. Then run `analysis/analyze.py`.

## Pilot gate (end of Week 4)

Before real data collection you must have:
- [ ] Both `policy_<sensor>.onnx` trained, evaluated in sim, copied to the Pi; `run_trial --controller policy` holds ~50 Hz
- [ ] 5 clean runs per sensor with the RL policy, no code or weight changes needed
- [ ] Scan latency measured for both (LiDAR ~0.1 s/scan; turret ~0.8 s/rev) and the turret spin re-verified at ~1.25 rev/s
- [ ] Speed reproducible to ±0.3 s over 1 m
- [ ] Video scoring tried on 3 pilot runs by two people, clearances agree within 2 cm
- [ ] `avoidance.py`, the training code, and both `policy_<sensor>.onnx` committed and tagged `pilot-frozen`

If any box is unchecked, fix it before collecting data you'll have to throw away.
