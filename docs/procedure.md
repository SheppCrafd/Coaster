# Procedure

The run-day protocol. Follow it the same way every run, so that the only thing
that changes is the sensor module on the front mount. The course is built once
and never moved.

---

## Arena

- **Floor:** a 20 ft × 12 ft (6.096 × 3.6576 m) rectangle on a hard, matte floor.
  Carpet causes wheel slip. Tape the outline. The origin `(0, 0)` is the corner
  at the start end on the low-Y side; X runs the 20 ft length toward the goal and
  Y runs the 12 ft width.
- **Walls:** on all four sides, standing on the tape line, at least 20 cm tall so
  they cross the 95 mm sensor plane. The robot localises against these walls,
  and the simulator assumes them on every side with no gaps. Nothing else stands
  in the arena.
  - Planned material: a paper roll held at each corner by a printed
    `wall_corner`. **Before building the full perimeter, test one paper
    panel with the HC-SR04** (`BUILD.md` step 1.7b). If the echo is weak or erratic,
    use coroplast instead (`docs/bill-of-materials.md`, "Arena").
- **Goal disc:** 3 ft in diameter, centred at X = 5.84 m (19′2″),
  Y = 1.83 m (6′0″). Tape or paint it once.
- **Scale reference:** a 30 cm ruler taped flat in one corner, in view of the
  camera. Clearances are measured against it.
- **Camera:** a phone on a tripod or high shelf with the whole course in frame,
  recording at 1080p and 60 fps. Mark the tripod feet so it returns to the same
  position every session.

## The course

One fixed course is built and used for every run. Its layout comes from
`sim/course_generator.py` (seed 0 of the "hero" configuration), rounded to whole
inches for building. The same numbers are in `src/robot/course.py`, which the
robot and the simulator both read.

![course map](course_map.png)

Regenerate the diagram:

```bash
python sim/render_course_map.py --hero --out docs/course_map.png
```

### Building it

- **14 identical printed cones**, placed with each base centre on its mark. Draw
  around each base on the tape so a displaced cone goes back exactly.
- Photograph the course from a corner and from above, with the ruler in frame,
  into `docs/photos/`. Re-photograph if anything moves.
- **Do not change the course after the pilot.** Replace a damaged cone with an
  identical print and note it in the lab notebook.

### Footprint

**20 ft × 12 ft** (6.096 m × 3.6576 m). The origin `(0, 0)` is the corner at the
start end, on the low-Y side. **X** runs down the length toward the goal; **Y**
runs across the width. The outline is taped once and never moves; the arena
walls stand on the tape line on all four sides.

### Goal

A disc **3 ft (0.914 m) in diameter**, centred at **X = 5.84 m (19′2″),
Y = 1.83 m (6′0″)**: the far end, centred across the width. Tape or paint it
once.

### Cones

14 identical printed cones (`hardware/stl/cone.stl`, rendered from
`hardware/cad/sensorbot.scad` by `hardware/build_stl.py`):

- **101.6 mm (4 in) across at the base, 30 mm across at the open top,
  228.6 mm (9 in) tall.**
- The taper is part of the specification: at the 95 mm sensor height a cone is
  about 72 mm across, and the simulator models the sensors seeing exactly that.
- All one colour. The colours on the map are labels only.

Place each cone's base centre on its mark and draw around the base on the tape,
so a displaced cone goes back exactly.

| # | X | Y | | # | X | Y |
|--:|--:|--:|---|--:|--:|--:|
| 1 | 15′6″ (4.72) | 10′0″ (3.05) | | 8 | 3′7″ (1.09) | 8′2″ (2.49) |
| 2 | 10′9″ (3.28) | 10′2″ (3.10) | | 9 | 17′8″ (5.38) | 4′7″ (1.40) |
| 3 | 16′4″ (4.98) | 1′6″ (0.46) | | 10 | 8′1″ (2.46) | 9′9″ (2.97) |
| 4 | 16′5″ (5.00) | 6′5″ (1.96) | | 11 | 15′1″ (4.60) | 3′6″ (1.07) |
| 5 | 1′8″ (0.51) | 2′4″ (0.71) | | 12 | 7′1″ (2.16) | 2′7″ (0.79) |
| 6 | 12′0″ (3.66) | 4′11″ (1.50) | | 13 | 5′3″ (1.60) | 1′8″ (0.51) |
| 7 | 13′3″ (4.04) | 7′5″ (2.26) | | 14 | 6′5″ (1.96) | 7′8″ (2.34) |

Metres in parentheses.

### Start placement

There is no marked start point and no heading jig. For each run the operator
places the robot so that the **midpoint of its rear axle is at least 20 cm from
every cone's base edge, from every wall, and from the edge of the goal disc**,
at any heading. The robot starts with no knowledge of where it is: its odometry
begins at `(0, 0, 0)` and it localises itself against the known room and cone
map before driving. The simulator samples start poses by the same rule.


### Outcome of a run

- **Success:** the robot's whole outline stays inside the goal disc for 10 s.
- **Fail, cone:** any part of the robot touches a cone.
- **Fail, wall:** any part of the robot touches an arena wall.
- **Timeout:** no success within 80 s of the robot starting to drive (after its
  startup self-location).

The robot's outline is the deck, both drive wheels, the caster, and, with the
ultrasonic sensor fitted, the circle its spinning head sweeps
(`src/robot/footprint.py`). On the real robot, contact is scored from the
overhead video ([`procedure.md`](procedure.md)).

### In the simulator

`sim/rl/eval.py --course random` runs this course with start poses drawn by the
placement rule above: the prediction for the real runs. `--course hero` uses one
fixed start pose as a reference. `--course heldout` generates different cone
layouts from unseen seeds; since the robot is given this course's map, it is
expected to fail there, and it serves only as a stress test. The Gazebo world
`sim/ros2_ws/src/lekiwi_sim/worlds/arena.sdf` is generated from the same layout
by `python sim/gen_arena_sdf.py`.

## Lighting

Overhead lights on, blinds in a fixed position. Measure **300–500 lux** at the
course centre with a phone light-meter app (record which app). Pause if the
reading leaves that band.

---

## Per-run checklist

1. **Course:** all 14 cones are on their outlines.
2. **Battery:** motor pack at **7.2–8.0 V**. If lower, swap in the charged pair
   and charge the other.
3. **Sensor:** the correct module for this run (see run order) is on the
   mount, the latch clicked home and the harness plugged in.
4. **Mass** (first run of each session and after every sensor swap): weigh the
   robot and match the recorded target within ±10 g by adding or removing nuts
   in the LiDAR module's ballast box.
5. **Speed** (first run of each session): drive the 1 m taped line; it should take
   about 4.0 s.
6. **Placement:** set the robot down with the **midpoint of its rear axle at least
   20 cm from every cone's base edge, every wall, and the goal disc's edge**, at
   any heading. Vary the position and heading from run to run; there is no marked
   start point.
7. Start the video and say the run ID aloud.
8. Start the run:
   `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN`
   (Runs of the optional reference reflex omit `--controller policy` and are
   logged separately.)
9. The robot holds still for about 1.6 s to localise, then drives. The run ends
   when it (a) holds inside the goal disc for 10 s, (b) touches a cone, (c)
   touches a wall, or (d) reaches the 80 s timeout. Use the kill switch to stop
   it in any other situation.
10. Answer `run_trial.py`'s prompts; it appends the row to `data/runs.csv`.
11. Stop the video. Pick the robot up for the next run.

**60 runs in total: 30 LiDAR and 30 ultrasonic.**

## Run order

Alternate the sensor every run, in **6 sessions of 10** (5 of each), switching
which sensor starts each session:

| Session | Order (L = LiDAR, U = ultrasonic) |
|--:|---|
| 1 | L U L U L U L U L U |
| 2 | U L U L U L U L U L |
| 3 | L U L U L U L U L U |
| 4 | U L U L U L U L U L |
| 5 | L U L U L U L U L U |
| 6 | U L U L U L U L U L |

Alternating every run keeps battery level, floor dust, and time of day from
lining up with one sensor. A swap needs no tools (unplug the harness, press the
latch, slide the module off and the other on) plus the mass check in step 4.

---

## Scoring (from video, with the sensor label hidden)

For each run record:

| Field | Definition | How |
|---|---|---|
| `outcome` | How the run ended: `cleared` (whole robot held inside the goal disc for 10 s), `collision` (touched a cone), `out_of_bounds` (touched a wall), `timeout`, or `localization_failed` (never started driving). | Watch the whole video |
| `collision` | **1** if any part of the robot touches or moves any cone during the run, otherwise **0**. | Watch the whole video |
| `min_clearance_cm` | The smallest gap between the robot and the nearest cone over the run; `0` if `collision` is 1. | Step to the closest frame; measure against the ruler |
| `reaction_dist_cm` | Distance from the robot's front to the first cone it must avoid, at the first frame it visibly turns for that cone. Blank if it never turns for one. | Step frames; measure |
| `time_s` | From the start of motion to the start of the successful hold, or to the failure. | Video timestamps |
| `notes` | Anything unusual: wheel slip, circling, oscillation, a pose visibly off (missed the disc), a cone the sensor clearly lost. | Watch the whole video |

Score every video before looking up which sensor each run used. Then join the
sensor key, add the `sensor` column, and run `analysis/analyze.py`.

## Pilot gate (end of Phase 5)

Before collecting data:

- [ ] The simulator predictions for both sensors are recorded in the lab notebook
  ([`simulation.md`](simulation.md)), and `run_trial --controller policy` holds
  about 50 Hz on the Pi.
- [ ] 5 clean pilot runs per sensor, with no code changes needed.
- [ ] Scan period measured for both sensors (LiDAR about 0.1 s per revolution,
  turret about 0.8 s) and the turret speed confirmed at about 1.25 rev/s.
- [ ] Speed reproducible to ±0.3 s over 1 m.
- [ ] Video scoring tried on 3 pilot runs by two people, with clearances agreeing
  within 2 cm.
- [ ] `perception.py`, `localize.py`, `navigator.py`, and `avoidance.py`
  committed and tagged `pilot-frozen`.

Fix anything unchecked before collecting data; otherwise the data may have to be
discarded.

---

## Safety

### Laser (LD19 LiDAR)

- The LD19 is a **Class 1 laser product** (905 nm infrared, pulsed): eye-safe
  under all normal conditions of use. No eye protection is needed.
- Do not open the module, look into the aperture from close range, or run it
  with the housing open.
- The beam is invisible. Treat it as on whenever the LiDAR has power.

### Batteries (18650 lithium-ion)

- Use **protected button-top cells** from a reputable seller and a lithium-ion
  charger. Never charge lithium-ion cells on a NiMH charger.
- Never short the terminals. Carry and store cells in a case, not loose.
- Stop using a pack at **6.4 V** (3.2 V per cell), even if the robot still moves.
- Charge on a hard, non-flammable surface, and not unattended overnight.
- If a cell gets hot, swells, or smells sweet or chemical: stop, move it outdoors
  away from anything flammable, and avoid the fumes.
- Stop the robot with the kill switch in the battery's positive lead, not by
  grabbing the wheels.

### Moving robot

- Clear the floor of feet, pets, and cables before a run. The robot is slow
  (0.25 m/s) but will drive into an ankle.
- Test on the floor, not on a table.
- Keep fingers clear of the wheels and gears when the robot is powered.

### Workshop

- Solder in a ventilated area with a stand; avoid the flux smoke and wash your
  hands afterwards.
- Keep small parts (screws, jumper ends) away from young children and pets.

### Data-collection sessions

- Sessions are long and repetitive; take breaks so attention stays sharp.
- Two people during filming: one runs the robot, one watches the far side and
  the kill switch.
