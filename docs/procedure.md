# Procedure

This is the run-day protocol. Follow it identically every run so the **only** thing
that ever changes is the sensor bolted on the front mount. The obstacle course is
built once and never moved.

> The controller is fully classical — no neural network
> (`docs/how-it-works.md`, `docs/iteration-history.md`) — but the arena and
> protocol here are unaffected. Deploy is fully blind: place the robot anywhere,
> at any rotation, with no marked spawn. There is no model file to point the
> run command at.

---

## Arena

- **20 ft × 12 ft** (6.096 × 3.6576 m) rectangle on a matte hard floor (not
  carpet — wheel slip). Tape the outline. Origin `(0,0)` = the spawn-end /
  lateral-min corner; **X** runs the 20 ft length toward the goal, **Y** the 12 ft
  width.
- **Walls:** solid on all four sides, right at the tape line, tall enough to be
  in the sensor plane (≥ 20 cm). The policy localises off these walls — the
  sim assumes they're present on every side, no gaps. No other objects in the
  arena. Material: coroplast (plastic-cardboard) is the tested, known-good
  option shown here; paper + 4x printed `wall_corner_bracket` is the actual
  primary plan (keeps the whole build under $300) *if* it passes the required
  ultrasonic-reflectivity test — see `docs/bill-of-materials.md` "Arena —
  walls" and `BUILD.md` §1.7b before committing to either.
- **Goal disc:** far end, centred — X = 5.84 m (19′2″), Y = 1.83 m (6′0″),
  **3 ft diameter**. Tape/paint it once. Never moves.
- **Spawn:** none marked — deploy is **blind**. The robot may be plopped
  anywhere in the open area (≥ 0.2 m clear of a cone or the goal), any
  rotation; the policy localises itself from the scan against the known cone
  map. No heading jig, no run-order-sheet spawn column.
- **Reference ruler / scale:** tape a 30 cm ruler flat in a corner, visible to
  the camera. Clearance is scaled from it.
- **Camera:** phone on a tripod / high shelf, whole 20 × 12 ft course in frame,
  1080p/60fps. Same position every session — mark the tripod feet.

## The fixed cone course (build once, tape down, never move)

The **hero cone course** — full spec, feet-inches table and diagram in
[`docs/course.md`](course.md) / `docs/course_map.png`; machine copy
`src/robot/course.py`. Regenerate the diagram with
`python sim/render_course_map.py --hero --out docs/course_map.png`.

- **14 identical traffic cones** — 4 in base diameter, 9 in tall — one colour.
  Place each base centre on its marked X/Y and **draw around the base on tape** so
  it always returns exactly.
- Photograph the whole course from a corner and from above, ruler in frame, into
  `docs/photos/`. Re-shoot if anything moves.
- **Do not change the course after the pilot.** A crushed cone is replaced with an
  identical one; note it in your lab notebook.

## Lighting

- Overhead room lights on, blinds fixed. Measure **300–500 lux** at the course
  centre with a phone light-meter app (name the app in your lab notebook); pause runs if
  it drifts outside the band. Same lighting for every run.

---

## Per-run checklist

1. **Course check:** every one of the 14 cones is on its taped outline.
2. **Battery:** motor-pack voltage **7.2–8.0 V**. If lower, swap to the charged
   pair and charge the low pair.
3. **Sensor:** confirm the correct module (LiDAR mast **or** sonar turret) is bolted to the front mount for this run's slot in the order below.
4. **Mass check** (first run of each session, and after every sensor swap): weigh
   the robot; match the recorded target within ±10 g; add/remove coins in the
   ballast well.
5. **Speed check** (first run of each session): 1 m taped run, expect ~4.0 s.
6. **Spawn:** plop the robot anywhere in the open area, any rotation — deploy
   is blind, no marked point or heading jig needed.
7. Start the overhead video. Say the run ID out loud.
8. Launch (the classical controller is the scored one):
   `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run <NN>`
   (the optional reference reflex runs drop `--controller policy`; log them separately)
9. Let it run until it (a) is fully inside the goal disc and holds ~10 s, (b)
   touches a cone, (c) drives off the taped footprint, or (d) hits the 30 s
   timeout. Kill switch to stop.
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
| `collision` | **1** if any part of the robot contacts or moves **any** of the 14 cones during the run; **0** otherwise. | Watch full video |
| `min_clearance_cm` | Smallest gap between the robot's nearest point and the **nearest cone** across the whole run. If `collision=1`, record `0`. | Step to the closest frame; measure against the reference ruler |
| `reaction_dist_cm` | Distance from the robot's nose to the **first cone it must avoid** at the first frame it visibly turns for that cone. Blank if it never reacts. | Frame-step; measure |
| `time_s` | Start-of-motion to the goal-disc hold (or to the fail). | Video timestamps |
| `notes` | **Start with the outcome word** — `cleared` / `cone` / `off-course` / `timeout` — then anything unusual: wheel slip, spiralling, oscillation, odometry visibly off (missed the disc), sensor obviously lost a cone. | Watch full video |

Score **every** video first. Only after all scoring is done, join the
sensor↔run-ID key and add the `sensor` column. Then run `analysis/analyze.py`.

## Pilot gate (end of Phase 5)

Before real data collection you must have:
- [ ] Both sensors evaluated in sim at 100% on `hero`; `run_trial --controller policy` holds ~50 Hz on the Pi
- [ ] 5 clean runs per sensor with the classical controller, no code changes needed
- [ ] Scan latency measured for both (LiDAR ~0.1 s/scan; turret ~0.8 s/rev) and the turret spin re-verified at ~1.25 rev/s
- [ ] Speed reproducible to ±0.3 s over 1 m
- [ ] Video scoring tried on 3 pilot runs by two people, clearances agree within 2 cm
- [ ] `avoidance.py`, `perception.py`, `localize.py`, `navigator.py` committed and tagged `pilot-frozen`

If any box is unchecked, fix it before collecting data you'll have to throw away.
