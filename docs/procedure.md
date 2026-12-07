# Procedure: setting up the course and doing each run

This document describes the arena, run procedure, video scoring, and safety requirements. Keep
the procedure consistent so that the sensor module is the only changing condition. Build the
selected course once and keep its geometry fixed.

---

## The arena (the test area)

- **Floor.** Use a hard, smooth, matte floor. Carpet makes the wheels slip. Mark a rectangle of
  20 ft × 12 ft (6.096 m × 3.6576 m) with tape. We call one corner the start corner, and give
  positions as two numbers: **X** is the distance along the 20 ft length towards the target, and
  **Y** is the distance across the 12 ft width. The point `(0, 0)` is the start-end corner on the
  low-Y side.
- **Walls.** Put a wall on all four sides, standing on the tape line. Each wall must be at least
  20 cm tall, so it reaches the 101 mm height at which the sensors look. The robot works out where
  it is by looking at these walls, and the simulation assumes walls on every side with no gaps.
  Nothing else may stand in the arena.
  - The planned wall material is a roll of paper, held at each corner by a printed
    `wall_corner`. **Before you build the whole wall, test one sheet of paper with the HC-SR04.**
    The test is step 1.7 in `BUILD.md`. If the echo is weak or jumpy, use coroplast (corrugated
    plastic sheet) instead. See "Arena" in `docs/bill-of-materials.md`.
- **Ruler.** Tape a 30 cm ruler flat in one corner, where the camera can see it. You measure all
  the gaps against it.
- **Camera.** Put a phone on a tripod, or on a high shelf, with the whole course in view. Film at
  1080p and 60 frames a second. Mark where the tripod legs stand, so the camera is in the same place
  every session.
- **Lighting.** Turn the overhead lights on, and keep the blinds in the same position. Measure
  **300 to 500 lux** at the middle of the course with a light-meter app on your phone, and write
  down which app you used. Pause if the reading goes outside that range.

## The course

You build one fixed course and use it for every run. Its layout comes from
`sim/course_generator.py` (the "hero" layout, seed 0), rounded to whole inches so it is easy to
build. The same numbers are in `src/robot/course.py`, which the robot's program and the simulation
both read.

![course map](figures/course_map.png)

To redraw the map, run this on your laptop:
```powershell
python sim/render_course_map.py --hero --out docs/figures/course_map.png
```

### The target

The target is a circle (a "disc") **3 ft (0.914 m) across**, with its centre at **X = 5.84 m
(19′2″), Y = 1.83 m (6′0″)**. That is the far end, in the middle of the width. Mark it once with
tape or paint.

### The cones

There are 14 identical cones. You print them from `hardware/stl/cone.stl`, which
`hardware/build_stl.py` makes from `hardware/cad/sensorbot.scad`.

- Each cone is **101.6 mm (4 in) across at the bottom, 30 mm across at the open top, and 228.6 mm
  (9 in) tall.**
- The slope matters. At the 101 mm height of the sensors, a cone is about 70 mm across, and the
  simulation treats the sensors as seeing exactly that.
- Print all cones in one colour. The colours on the map are only labels.
- **For the ultrasonic runs (since 2026-12-06), push a rolled cardboard tube into each cone's open top** so it
  stands 12 in (305 mm) tall. The sonar is tilted down, and a 9 in cone was too short for its beam. The cone body
  is unchanged below the tube, so the LiDAR (scanning at about 10 cm) sees the same cone either way.

Put the middle of each cone's base on its mark, and draw around the base on the tape. If a cone is
knocked, it then goes back to exactly the same place. The table gives X and Y for each cone, with
the metric value in brackets (metres):

| # | X | Y | | # | X | Y |
|--:|--:|--:|---|--:|--:|--:|
| 1 | 15′6″ (4.72) | 10′0″ (3.05) | | 8 | 3′7″ (1.09) | 8′2″ (2.49) |
| 2 | 10′9″ (3.28) | 10′2″ (3.10) | | 9 | 17′8″ (5.38) | 4′7″ (1.40) |
| 3 | 16′4″ (4.98) | 1′6″ (0.46) | | 10 | 8′1″ (2.46) | 9′9″ (2.97) |
| 4 | 16′5″ (5.00) | 6′5″ (1.96) | | 11 | 15′1″ (4.60) | 3′6″ (1.07) |
| 5 | 1′8″ (0.51) | 2′4″ (0.71) | | 12 | 7′1″ (2.16) | 2′7″ (0.79) |
| 6 | 12′0″ (3.66) | 4′11″ (1.50) | | 13 | 5′3″ (1.60) | 1′8″ (0.51) |
| 7 | 13′3″ (4.04) | 7′5″ (2.26) | | 14 | 6′5″ (1.96) | 7′8″ (2.34) |

### After building it

- Photograph the course from a corner and from above, with the ruler in view. Save the photos in
  `docs/photos/` (create the folder). Take new photos if anything moves.
- **Do not change the course after data collection begins.** If a cone is damaged, print an identical
  one, swap it in, and record it with the run data.

### Where the robot starts

There is no marked start point and no guide for the direction. On every run, put the robot down
so that **the middle of its rear axle is at least 20 cm from the base of every cone, from every
wall, and from the edge of the target**. Put it at any direction you like, and vary the spot and the
direction from run to run.

The robot starts knowing nothing about where it is. It treats its starting spot as `(0, 0)`,
then compares what it sees with the stored map of the room and cones, and only then starts to
drive. The simulation chooses its start spots by the same rule.

### How a run ends

- **Success.** The whole robot stays inside the target circle for 10 seconds.
- **Fail: cone.** Any part of the robot touches a cone.
- **Fail: wall.** Any part of the robot touches a wall.
- **Time out.** The robot has not succeeded after 120 seconds of driving. The 120 seconds start
  after the robot has worked out where it is.

The robot's outline for these rules is the clear plate (everything on top of it stays inside its
edge), the parts under it, both drive wheels, the caster, and, when the
ultrasonic sensor is fitted, the circle that its spinning head sweeps out
(`src/robot/footprint.py`). On the real robot, you decide whether it touched something by
watching the video from above.

If the robot stops itself (for example the stall check after it pushes against a wall), **wait about 10 s before
pressing Ctrl-C.** The program can take a moment to close the live view, and the run's row is saved only after that.
If a row is lost anyway, its numbers are in `runs/logs/coaster.log` and can be added by hand, with a note saying so.

### In the simulation

`sim/rl/eval.py --course random` runs this course with start spots chosen by the rule above. This
is the prediction for the real runs. `--course hero` uses one fixed start spot as a reference.
`--course heldout` makes different cone layouts from seeds the program has not seen. The robot is
given this course's map, so it is expected to fail there, and the test is only a stress test. The
Gazebo world `sim/ros2_ws/src/lekiwi_sim/worlds/arena.sdf` is made from the same layout by
`python sim/gen_arena_sdf.py`.

### Mini practice course

For indoor practice, RANGE 3D demos, or a controlled comparison when space is tight, the program
also has a **10 by 6 ft** mini course. It uses seven of the same printed cones and the same 3 ft
target circle. Its uneven zig-zag blocks the marked start's direct line to the goal, so the robot
has to plan a route.

If you choose this as the evaluation course, use it for **every scored LiDAR and ultrasonic run**.
Do not combine its results with runs on the 20 by 12 ft course: those are different course
conditions. Write down the choice before collecting scored data, keep the seven cones taped to
these marks, and describe the smaller arena as a limit on what the result proves.

Measure X along the 10 ft length and Y across the 6 ft width, from the low-X, low-Y corner. Put the
target centre at **X = 2.794 m (9 ft 2 in), Y = 0.914 m (3 ft)**. Put the seven cone centres here:

![mini course map](figures/mini_course_map.png)

Regenerate the drawing from the exact code coordinates with:

```powershell
python sim/render_course_map.py --mini --out docs/figures/mini_course_map.png
```

| # | X | Y |
|--:|--:|--:|
| 1 | 0.66 m (2 ft 2 in) | 0.41 m (1 ft 4 in) |
| 2 | 1.09 m (3 ft 7 in) | 1.37 m (4 ft 6 in) |
| 3 | 1.37 m (4 ft 6 in) | 0.73 m (2 ft 5 in) |
| 4 | 1.71 m (5 ft 7 in) | 1.43 m (4 ft 8 in) |
| 5 | 2.06 m (6 ft 9 in) | 0.38 m (1 ft 3 in) |
| 6 | 2.36 m (7 ft 9 in) | 1.31 m (4 ft 4 in) |
| 7 | 2.57 m (8 ft 5 in) | 0.34 m (1 ft 1 in) |

The marked mini start is **X = 0.686 m, Y = 1.651 m, facing toward +X**. It has the same relative
X/Y position as the standard-course reference start. Use this same marked start
for every mini-course scored run; it keeps the two sensor conditions fair and makes the small
course repeatable. Run it in the simulator with `--mini-course`, and on the Pi with the same option:

```bash
python sim/rl/eval.py --sensor lidar --mini-course --episodes 1 --pinned --view
python -m src.robot.run_trial --sensor lidar --controller policy --session practice --run 01 --mini-course --view
```

`--view` opens RANGE 3D on port 8080. It automatically draws the mini walls, seven cones, target,
and the real robot model when `--mini-course` is active.

---

## What to do on every run

1. **Course.** Check that every cone is on its marked outline: 14 for the standard course or 7
   for the mini course.
2. **Battery.** Check the motor battery reads **7.2 to 8.0 V**. If it is lower, swap in the charged
   pair and charge the other pair.
3. **Sensor.** Check the right module for this run is on the front mount (see "The order of the
   runs" below), and that both of its clips clicked.
4. **Weight.** At the first run of each session, and after every sensor swap, weigh the robot. It
   must match the recorded target within 10 g. Add or remove nuts in the LiDAR module's weight box
   to adjust it.
5. **Speed.** At the first run of each session, drive the 1 m taped line. It should take about 4.0 s.
6. **Put the robot down.** Follow the rule in "Where the robot starts".
7. **Start the video,** and say the run number out loud.
8. **Start the run.** On the Pi, type
   `python -m src.robot.run_trial --sensor <lidar|ultrasonic> --controller policy --session N --run NN`
   (use `lidar` or `ultrasonic`, and your session and run numbers). Runs of the simple reference
   program leave out `--controller policy` and are recorded separately.
9. **Watch.** The robot stays still for about 1.6 s while it works out where it is, and then drives.
   The run ends when it (a) stays in the target for 10 s, (b) touches a cone, (c) touches a wall, or
   (d) reaches the 120 s limit. In any other situation, stop it with the kill switch.
10. **Answer the questions** that `run_trial.py` asks. It adds the run to `data/runs.csv`.
11. **Stop the video,** and pick the robot up for the next run.

**There are 60 runs in total: 30 with the LiDAR and 30 with the ultrasonic sensor.**

## The order of the runs

Switch sensor on every run. Do 6 sessions of 10 runs, with 5 runs of each sensor in a session. Change
which sensor starts each session:

| Session | Order (L = LiDAR, U = ultrasonic) |
|--:|---|
| 1 | L U L U L U L U L U |
| 2 | U L U L U L U L U L |
| 3 | L U L U L U L U L U |
| 4 | U L U L U L U L U L |
| 5 | L U L U L U L U L U |
| 6 | U L U L U L U L U L |

Switching every run stops battery level, floor dust and time of day from lining up with one sensor.
A swap needs no tools: push the tops of both clips forward, lift one module off, and press the other
straight down until both clips click. Its wiring plugs itself in. Then do the weight check (step 4).

---

## Score the videos without knowing the sensor

Record the following for every run:

| Field | What it means | How to find it |
|---|---|---|
| `outcome` | How the run ended: `cleared` (the whole robot stayed in the target for 10 s), `collision` (touched a cone), `out_of_bounds` (touched a wall), `timeout`, or `localization_failed` (never started to drive) | Watch the whole video |
| `collision` | **1** if any part of the robot touches or moves a cone during the run. Otherwise **0**. | Watch the whole video |
| `min_clearance_cm` | The smallest gap between the robot and the nearest cone during the run. Write `0` if `collision` is 1. | Step through to the closest frame, and measure against the ruler |
| `reaction_dist_cm` | The distance from the front of the robot to the first cone it has to avoid, at the first frame where it visibly turns for that cone. Leave it blank if it never turns for one. | Step through frame by frame and measure |
| `time_s` | The time from the start of movement to the start of the successful hold, or to the failure | Use the video's time stamps |
| `notes` | Anything unusual: wheel slip, circling, shaking, a start spot that looked wrong, or a cone the sensor clearly missed | Watch the whole video |

Score every video **before** you look up which sensor each run used. Then add the sensor list and the
`sensor` column, and run `analysis/analyze.py`.

## The trial-run checklist (the end of Phase 5)

Check every box before you start collecting the real data:

- [ ] The simulation's predictions for both sensors are recorded with the evaluation data
      ([`simulation.md`](simulation.md)), and `run_trial --controller policy` holds about 50 updates a
      second on the Pi.
- [ ] 5 clean validation runs for each sensor, with no code changes needed.
- [ ] You have measured how long one scan takes for each sensor (the LiDAR about 0.1 s per turn, the
      ultrasonic head about 1.0 s), and checked the head turns at about 1.0 turns a second.
- [ ] The robot's speed repeats to within 0.3 s over 1 m.
- [ ] Two people have each scored the same 3 trial videos, and their clearance numbers agree within 2 cm.
- [ ] `perception.py`, `localize.py`, `navigator.py`, and `avoidance.py` are committed and tagged
      with the evaluation revision (for example, `release-eval`).

Fix anything that is not ticked before you collect data. Otherwise you may have to throw the data away.

---

## Safety

### The laser (LD19 LiDAR)

- The LD19 is a **Class 1 laser product** (infrared, 905 nm, pulsed). It is safe for the eyes in all
  normal use. You do not need eye protection.
- Do not open the module, look into its window from close up, or run it with the case open.
- You cannot see the beam. Treat it as on whenever the LiDAR has power.

### Batteries (18650 lithium-ion cells)

- Use **protected button-top cells** from a reputable seller, and a charger made for lithium-ion
  cells. Never charge them on a charger made for NiMH cells.
- Never let the two ends of a cell touch each other through metal. Carry and store cells in a case, not loose.
- Stop using a pair of cells at **6.4 V** (3.2 V per cell), even if the robot still moves.
- Charge on a hard surface that cannot burn, and do not leave them charging overnight.
- If a cell gets hot, swells up, or smells sweet or chemical: stop, take it outside away from anything
  that can burn, and do not breathe the fumes.
- To stop the robot, use the kill switch in the battery's plus wire. Do not grab the wheels.

### The moving robot

- Before a run, clear the floor of feet, pets and cables. The robot is slow (0.25 m/s), but it will drive
  into an ankle.
- Test on the floor, not on a table.
- Keep your fingers away from the wheels and the gears when the robot is powered.

### The workshop

- Solder in a room with fresh air, and use a stand for the iron. Avoid the smoke from the flux, and
  wash your hands afterwards.
- Keep small parts, such as screws and wire ends, away from young children and pets.

### Data-collection sessions

- The sessions are long and repetitive. Take breaks so you stay alert.
- Use two people for filming: one runs the robot, and the other watches the far side and the kill switch.
