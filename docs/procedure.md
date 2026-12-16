# Procedure: the course and each run

This document describes how the scored runs were actually done: the arena, the course, the steps of each run, how
runs were judged, and safety. The aim was to keep everything the same except the sensor module. Where the real
procedure differs from the original plan, this document says so, and the differences are listed together at the end
under "Limits of this procedure".

---

## The arena

- **Course used.** Every scored run used the **mini course**: a 10 ft × 6 ft rectangle with **7 cones** and a 3 ft
  target circle. (The program also has a full-size 20 ft × 12 ft, 14-cone course; it was designed and simulated but
  not used for the scored runs. Its layout is at the end of this document.)
- **Floor.** A hard, smooth floor. Carpet makes the wheels slip.
- **Coordinates.** **X** is measured along the 10 ft length towards the target, and **Y** across the 6 ft width,
  from the low-X, low-Y corner.
- **Walls.** **Paper** walls on all four sides, standing on the tape line, at least 20 cm tall so they reach the
  101 mm height at which the sensors look. The robot works out where it is by looking at these walls, and the
  simulation assumes walls on every side with no gaps. Nothing else stood in the arena.
- **Photos.** The course was photographed after it was built.

## The course

![mini course map](figures/mini_course_map.png)

To redraw the map from the exact coordinates the code uses, run this on the laptop:

```powershell
python sim/render_course_map.py --mini --out docs/figures/mini_course_map.png
```

### The target

A circle **3 ft (0.914 m) across**, with its centre at **X = 2.794 m (9 ft 2 in), Y = 0.914 m (3 ft)**.

### The cones

Seven identical cones, printed from `hardware/stl/cone.stl` (made by `hardware/build_stl.py` from
`hardware/cad/sensorbot.scad`).

- Each cone is **101.6 mm (4 in) across at the bottom, 30 mm across at the open top, and 228.6 mm (9 in) tall.**
  At the 101 mm sensor height a cone is about 70 mm across, and the simulation uses exactly that.
- **For the ultrasonic runs only, a rolled cardboard tube was pushed into each cone's open top** so it stands 12 in
  (305 mm) tall. The sonar is tilted down, and a 9 in cone was too short for its beam. The cone body below the tube
  is unchanged, so the LiDAR (scanning at about 10 cm) would see the same cone either way. The LiDAR runs used the
  cones without tubes.
- **Each cone's base was outlined on the tape**, so a knocked cone went back to exactly the same place.

| # | X | Y |
|--:|--:|--:|
| 1 | 0.66 m (2 ft 2 in) | 0.41 m (1 ft 4 in) |
| 2 | 1.09 m (3 ft 7 in) | 1.37 m (4 ft 6 in) |
| 3 | 1.37 m (4 ft 6 in) | 0.73 m (2 ft 5 in) |
| 4 | 1.71 m (5 ft 7 in) | 1.43 m (4 ft 8 in) |
| 5 | 2.06 m (6 ft 9 in) | 0.38 m (1 ft 3 in) |
| 6 | 2.36 m (7 ft 9 in) | 1.31 m (4 ft 4 in) |
| 7 | 2.57 m (8 ft 5 in) | 0.34 m (1 ft 1 in) |

The uneven zig-zag blocks the start's direct line to the target, so the robot has to plan a route.

### Where the robot starts

Every run started from the **marked mini start: X = 0.686 m, Y = 1.651 m, facing +X** (towards the target).
The robot is not told this. It treats its starting spot as `(0, 0)`, compares what it sees with the stored map of
the room and cones, and only then starts to drive.

### How a run ends

- **Cleared.** The whole robot stays inside the target circle for 10 seconds.
- **Collision.** Any part of the robot touches a cone.
- **Out of bounds.** Any part of the robot touches a wall.
- **Time out.** The robot has not succeeded after 120 seconds of driving (counted from when it starts to drive).
- **Localization failed.** The robot never worked out where it was, so it never drove.

The robot's outline for these rules is the clear plate (everything on top stays inside its edge), the parts under
it, both drive wheels, the caster, and, when the ultrasonic sensor is fitted, the circle its spinning head sweeps
out (`src/robot/footprint.py`). Outcomes were judged **live, by watching the run**.

If the robot stops itself (for example the stall check after it pushes against a wall), **wait about 10 s before
pressing Ctrl-C.** The program can take a moment to close the live view, and the run's row is saved only after that.
If a row is lost anyway, its numbers are in `runs/logs/coaster.log` and can be added by hand, with a note saying so.

### In the simulation

The same course and start run in the simulator with `--mini-course`:

```bash
python sim/rl/eval.py --sensor lidar --mini-course --episodes 1 --pinned --view
```

`--view` opens RANGE 3D on port 8080, drawing the mini walls, seven cones, target, and the real robot model.

---

## Calibration (once, before the scored runs)

- The robot's speed was checked **once**, during calibration, by driving the 1 m taped line (target about 4.0 s at
  0.25 m/s). It was not re-checked at the start of each session.
- Odometry, the sonar angle offset and the motor trims were calibrated, and the values were saved on the robot.

## What was done on every run

1. **Course.** Check every cone is on its outline (and, for ultrasonic runs, has its tube).
2. **Battery.** Check the motor battery reads **7.2 to 8.0 V**, and swap in the charged pair if it is lower. The
   reading is recorded with each run (`battery_v_start`).
3. **Sensor.** Check the right module is on the front mount, with both clips clicked.
4. **Put the robot down** on the marked mini start, facing +X.
5. **Say the run number out loud.**
6. **Start the run.** On the Pi:
   `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN --mini-course`
7. **Watch.** The robot stays still while it works out where it is, then drives. The run ends by one of the outcomes
   above. In any other situation, stop it with the kill switch.
8. **Answer the questions** `run_trial.py` asks. It adds the run to `data/runs.csv`.
9. Pick the robot up for the next run.

**There were 44 scored runs: 22 with the LiDAR and 22 with the ultrasonic sensor.** The number 22 per sensor was set
before data collection began.

## The order of the runs

All 22 LiDAR runs were done first, then all 22 ultrasonic runs (on a later day, after the cone tubes were added).
The sensors were not alternated.

## What was recorded

For every run, `data/runs.csv` holds the sensor, the battery voltage, the robot's mass, the outcome, whether it hit a
cone (`collision`), the time, the scan delay, and notes. The smallest gap to a cone (`min_clearance_cm`) and the
reaction distance (`reaction_dist_cm`) were **not** measured; those columns are blank. The lighting column was not
measured either.

---

## Limits of this procedure

These are honest differences from the original plan. Each one is something that could affect the comparison, apart
from the sensor itself:

- **Not alternated.** All LiDAR runs came before all ultrasonic runs, so battery age, floor dust, time of day and the
  operator's practice could line up with one sensor.
- **Different cone heights.** The ultrasonic runs had 12 in tubes in the cones and the LiDAR runs did not. This was
  needed for the sonar to see the cones at all, and the cone shape at the LiDAR's height is the same.
- **One fixed start.** Every run started from the same spot and direction, so the result applies to that start, not
  to starts anywhere in the arena.
- **Judged live, not from video.** There was no overhead camera, no ruler for scale, and no blind scoring: the person
  judging each outcome knew which sensor was fitted.
- **No gap or reaction-distance measurements.** Only the outcome and collision were scored.
- **Lighting not measured.** The LiDAR is rated for normal indoor light, and sound is not affected by light.
- **Weight not matched.** The robot's mass was logged (975 g and 990 g appear in the data), but the two modules were
  not trimmed to within 10 g of each other.
- **Speed checked once,** at calibration, not every session.
- **No trial-run checklist.** There were no separate validation runs before the scored runs, and no second person
  scoring the same runs to check agreement.
- **One robot, one unit of each sensor, one small course.** A stronger study would repeat this with more units and
  more layouts.

---

## Safety

### The laser (LD19 LiDAR)

- The LD19 is a **Class 1 laser product** (infrared, 905 nm, pulsed). It is safe for the eyes in all normal use. You
  do not need eye protection.
- Do not open the module, look into its window from close up, or run it with the case open.
- You cannot see the beam. Treat it as on whenever the LiDAR has power.

### Batteries (18650 lithium-ion cells)

- Use **protected button-top cells** from a reputable seller, and a charger made for lithium-ion cells. Never charge
  them on a charger made for NiMH cells.
- Never let the two ends of a cell touch each other through metal. Carry and store cells in a case, not loose.
- Stop using a pair of cells at **6.4 V** (3.2 V per cell), even if the robot still moves.
- Charge on a hard surface that cannot burn, and do not leave them charging overnight.
- If a cell gets hot, swells up, or smells sweet or chemical: stop, take it outside away from anything that can burn,
  and do not breathe the fumes.
- To stop the robot, use the kill switch in the battery's plus wire. Do not grab the wheels.

### The moving robot

- Before a run, clear the floor of feet, pets and cables. The robot is slow (0.25 m/s), but it will drive into an
  ankle.
- Test on the floor, not on a table.
- Keep your fingers away from the wheels and the gears when the robot is powered.

### The workshop

- Solder in a room with fresh air, and use a stand for the iron. Avoid the smoke from the flux, and wash your hands
  afterwards.
- Keep small parts, such as screws and wire ends, away from young children and pets.

### Data-collection sessions

- Two people were present for the runs: one ran the robot, and the other watched and kept a hand on the kill switch.
- The sessions are long and repetitive. Take breaks so you stay alert.

---

## The full-size course (designed, not used for the scored runs)

The program and simulator also include a 20 ft × 12 ft course with 14 cones and a 3 ft target centred at
X = 5.84 m, Y = 1.83 m. Its layout comes from `sim/course_generator.py` (the "hero" layout, seed 0) and is stored in
`src/robot/course.py`. It was not built for the scored runs.

![course map](figures/course_map.png)

| # | X | Y | | # | X | Y |
|--:|--:|--:|---|--:|--:|--:|
| 1 | 15′6″ (4.72) | 10′0″ (3.05) | | 8 | 3′7″ (1.09) | 8′2″ (2.49) |
| 2 | 10′9″ (3.28) | 10′2″ (3.10) | | 9 | 17′8″ (5.38) | 4′7″ (1.40) |
| 3 | 16′4″ (4.98) | 1′6″ (0.46) | | 10 | 8′1″ (2.46) | 9′9″ (2.97) |
| 4 | 16′5″ (5.00) | 6′5″ (1.96) | | 11 | 15′1″ (4.60) | 3′6″ (1.07) |
| 5 | 1′8″ (0.51) | 2′4″ (0.71) | | 12 | 7′1″ (2.16) | 2′7″ (0.79) |
| 6 | 12′0″ (3.66) | 4′11″ (1.50) | | 13 | 5′3″ (1.60) | 1′8″ (0.51) |
| 7 | 13′3″ (4.04) | 7′5″ (2.26) | | 14 | 6′5″ (1.96) | 7′8″ (2.34) |
