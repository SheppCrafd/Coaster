# From a spinning sensor to the next wheel command

This page follows the robot's program through every step, from a distance reading coming off the
spinning sensor to the power sent to the wheels, in plain words and with pictures.

**Every picture here comes from the robot's real code.** `docs/figures/scripts/make_step_figures.py` runs the same
`navigator.py`, `perception.py` and `localize.py` files that the Pi runs, on one simulated run (LiDAR,
seed 10000), and draws what each step produced. Nothing is a hand-drawn sketch. If the code changes, run the
script again and the pictures change with it:

```
.venv-rl\Scripts\python.exe docs/figures/scripts/make_step_figures.py
```

**One note before we start: which part turns?** Two things on the robot spin, and only one of them is told what
to do on every step.

- **The sensor head.** The LiDAR spins by itself. The ultrasonic sensor sits on a small servo (an FS90R) that
  is switched on at one fixed speed at start-up and simply keeps turning. The program never changes it while
  driving.
- **The two drive wheels.** These are what the program decides, 50 times a second: how much power each wheel
  gets. That is the "next turn" this page ends with.

---

## The whole loop at a glance

![The eight steps of one loop, repeated 50 times a second](figures/step/00_the_loop.png)

Before the loop starts, there is a one-off start-up stage where the robot works out where it is (Part A below).
After that, the same eight steps run every 1/50 of a second until the run ends (Part B).

---

## Part A: once, at the start: "where am I?"

The robot is put down anywhere, facing any way, and is not told where it is. It does know the room exactly: a
6.1 × 3.66 m rectangle, the position of all 14 cones, and where the goal circle is.

### A1. Stand still and look around

For 1.6 seconds the robot doesn't move, and collects distance readings in every direction as the sensor sweeps
round. Each reading is a pair: *which direction* and *how far*. Turn each pair into a dot ("go this far in this
direction") and you get a rough picture of the room from the robot's point of view:

![The start-up sweep as dots around the robot, for both sensors](figures/step/02_startup_sweep.png)

The LiDAR (left) sees all the way to the walls, so its dots trace out parts of the rectangle, with a few nearer
dots where cones are in the way. The ultrasonic sensor (right) only reaches about 4 m, and its wide beam reports
the *nearest* thing anywhere in a 30°-wide cone, so most of its dots are nearby cones.

At this point the robot still doesn't know where these dots are in the room. They're only "around me".

### A2. The guessing game

Now the robot asks, for thousands of possible spots and directions: *"If I were standing here, facing this way,
what would each of my readings have been?"* For each guess it traces a straight line from that spot, in the
direction of each reading, out to the first wall or cone the line would hit. That's what the reading *should*
have been. Then it compares that with what it actually measured:

- a guess whose predictions are close to the real readings scores high;
- a guess whose predictions are way off scores low.

It checks every guess in the whole room, every 5 cm and every 2°. Doing that one guess at a time would be slow,
so it uses two tricks: a table of what the sensor would read from every spot (worked out once, ahead of time), and
a search that looks at a whole 40 cm square of guesses at once and throws it away if not even its best possible
guess could beat the best found so far. So it never misses the best guess. Then it polishes the best few answers
to within 1 cm and a quarter of a degree.

![Score of every spot in the room. Bright means a good match](figures/step/03_guess_scores.png)

The bright patch is where the readings make sense. The white × is the best guess, and the green circle is where
the robot really was. In this run the guess was about 12 cm off, and right to within half a degree on direction.

**Why the cones matter.** A plain rectangle looks the same after you turn it half a turn. Without the cones, a
guess at the cyan + (the same spot reflected through the room's centre, facing the opposite way) would explain
the wall readings exactly as well, and the robot couldn't tell which end of the room it was at. The cones aren't
laid out symmetrically, so the twin guess predicts cone readings that don't match, and it stays dark. Short
readings (likely cones) count 6 times more in the score for exactly this reason.

**How sure is it?** The robot's confidence combines two things: how many readings agree with the best guess,
and how far that guess beats the best guess *somewhere else* in the room (or at the same spot, facing another
way). A near tie means "I can't tell", so the robot reports almost no confidence instead of a confident wrong
answer. If it's unsure, it takes a second sweep, then turns 45° on the spot and looks again, up to 8 times,
adding everything it sees to one start-up map. It wants 0.70 before it sets off.

> Code: `localize.py` (`SpinLocalizer`), called from `policy_runner._resolve_startup_pose`.

---

## Part B: every 1/50 of a second, until the run ends

The pictures in this part are all from the same moment: step 120 of the run (2.4 s after setting off), when the
robot was squeezing past a cone.

### Step 1. One reading

![What a single reading is, for each sensor](figures/step/01_one_reading.png)

The program receives **one** reading per step: a direction and a distance. The two sensors produce it
differently, but hand it over in exactly the same form, so everything after this step is identical for both.

**LiDAR (LD19).** The laser head spins about 10 times a second by itself and streams packets of 12
measurements each over a serial wire. The driver files every measurement into one of 360 boxes, one per degree,
replacing whatever was there. Each step, the program moves a "pretend beam" on by 9° (450° per second) and
asks: *what's the nearest thing stored within 4° of this direction?* That gives one reading per step, the same
kind of reading the ultrasonic sensor gives, so the two sensors are compared fairly.

**Ultrasonic (HC-SR04).** A background loop, separate from the main program, repeats this every 30 ms or so:

1. Read the head's angle from a magnetic angle sensor (an AS5600) under the spinning head.
2. Send a short click of sound.
3. Time how long the echo takes to come back.
4. Distance = time × speed of sound (343 m/s) ÷ 2. It's divided by 2 because the sound goes there *and back*.

The main program just takes the newest finished result. No echo within about 4 m counts as "nothing there".

Both sensors have a small blind slice straight behind, where they see their own mount instead of the room.
Readings from that slice are always reported as "nothing there".

> Code: `sensors.py` (`read_stream`), `lidar_ld19.py` (`poll`, `sample`).

### Step 2. Where am I now?

The robot keeps track of its position the way you would with your eyes shut: *"I was here, I turned this much,
I went this far forward, so now I'm about here."* Two sensors measure the movement:

- **the gyro** (on the MPU-6050 chip) measures how fast the robot is turning;
- **the wheel encoders**, a magnet and sensor on each motor, tick about 1440 times per wheel turn, so counting
  ticks tells how far each wheel rolled.

Each step, the program adds *turn speed × time* to its heading, then moves its position forward along that
heading by *speed × time*. It uses the real time that passed since the last step, not an assumed 1/50 s, so a
late step doesn't throw the sums out.

Small errors add up, so this estimate slowly drifts. To stop that, every 14 steps (about 3 times a second) the
robot plays the start-up guessing game again on its last 1.6 s of readings. This time it only searches **near
where it already thinks it is** (within 20 cm and 3°), and moves its estimate half-way toward the answer. A
small search can fix small drift, but it can never jump to the wrong end of the room.

![The whole run: where the robot really went, what its wheels and gyro alone believed, and its corrected belief](figures/step/10_drift.png)

The green line is where the robot really went. The red dashed line is what the wheels and gyro alone would
have believed: it drifts tens of centimetres off. The purple line is what the robot actually believed, with
the corrections. It hugs the real path. The little jumps in it are the corrections arriving.

How sure the robot is of its position also sets a gentle speed limit: when the matches are poor it drives a
little slower, but never below 85% of normal speed.

> Code: `odometry.py`, the sums in `policy_runner.run_policy`, and `localize.track_step` / `TrackingLocalizer`.

### Step 3. Cone or wall?

The new reading is added to a short memory of the last 25 readings (half a second). Each is turned into a dot on
the floor, and the dots are sorted:

1. **Split into groups** wherever there's a gap in direction or a sudden jump in distance, because a jump means
   the beam moved from one object to another.
2. **Test each group against two shapes.** How well does a straight line fit it? How well does a circle fit it?
3. **Label it.** Flat, or very wide, means a **wall**. A small arc, about as wide as a real cone, that fits a
   circle better than a line, means a **cone**, and the circle gives its centre and size. Anything unclear is
   left out rather than guessed at.

![Readings sorted into walls and cones. Left: one real window. Right: the same test on a full sweep](figures/step/04_walls_and_cones.png)

The **left** picture is honest about what one half-second window really holds: about one dot per object. That's
rarely enough to fit a shape, which is why the planner is *given* the known cone map at the start rather than
having to discover it. The live search is there for anything extra: a cone placed slightly off, or an object
that isn't on the map. Notice the three dots on the top wall labelled "cone". That's a typical false alarm, and
the next part throws it out.

The **right** picture runs the same test on a full sweep, one reading per degree from the same spot, so you can
see it working. The walls are long rows that fit lines. Each cone shows only its near side, a short curved
clump. The dashed circle by the bottom-right corner is another false alarm, from the corner of the wall.

**Turning dots back into a map.** The robot keeps the measured wall-and-cone map from the start. Each valid
reading is redrawn in the room frame; a repeat from the same nearby sensor position and within 2.5° refreshes
the same dot. Raw dots never become A* obstacles. Once enough dots cover the walls, the existing map gets up
to five tiny fitting passes: one uniform scale, one rotation, and one X/Y shift per pass. A pass is accepted
only if it makes the whole dot cloud fit better. Then matching cone dots can refine the one shared physical
cone radius. Every cone stays exactly the same radius.

> Code: `perception.py` (`WorldMap`, `FittedCourseMap`, `classify_scan`).

### Step 4. Mark the blocked squares

The room is cut into 7 cm squares, 88 along and 53 across. A square is **blocked** if it's too close to a fitted cone
circle or fitted wall line. "Too close" for a cone means: the cone's radius, plus the robot's full turning radius (a spinning robot
sweeps its corners round), plus a 15 cm safety gap. That gap was widened twice, each time after a measured
collision caused by small position errors adding up.

![The room as 7 cm squares; grey is blocked](figures/step/05_blocked_squares.png)

The east wall (right) gets a thinner band than the others, because the goal is only 25 cm from it, and a full
band would wall the goal off. This map is only rebuilt when the cone list actually changes.

> Code: `navigator._Grid`.

### Step 5. Find the shortest path (A*)

From any square the robot may step to its 8 neighbours. A straight step costs 1 and a diagonal step costs 1.41,
because a diagonal is that much longer. A diagonal step isn't allowed if it would clip the corner of a blocked
square. To find the shortest route, the planner keeps a to-do list of squares and gives each one a score: the
distance already walked to reach it, plus the straight-line distance still left to the goal. Each round it takes
the lowest-scoring square and checks its neighbours. If it finds a cheaper way to reach a neighbour, it records
that cost and leaves a breadcrumb saying "I came from here". The straight-line part pulls the search toward the
goal instead of spreading out in every direction. That guess can never be longer than the real route, so the
first path that reaches the goal is guaranteed to be the shortest.

When the goal comes off the list, the planner follows the breadcrumbs backward from the goal to the robot, then
flips that list to get the path. Two cases are handled separately. If position drift puts the robot (or the
goal) on a blocked square, the planner first moves it to a nearby open one. If cones block every route, the
robot aims straight at the goal and relies on its close-range reflex not to hit anything.

![The squares the real search looked at, in order, and the path it found](figures/step/06_astar_search.png)

The coloured squares are every square the real search looked at, dark first. It looked at only 156 of the 4,664
squares, because the straight-line part of the score kept it leaning toward the goal. That's why it's cheap
enough to **throw the path away and plan again from scratch on every step**, so a newly seen cone or a
corrected position is in the very next plan.

> Code: `navigator._astar`. The comments above it walk through a worked example square by square.

### Step 6. Aim at the carrot

The path is a staircase of squares, and following it square by square would make the robot wobble. Instead, the
robot picks a point on the path at least 30 cm ahead, like a carrot held in front of a donkey, and turns toward
it.

![Picking the carrot and measuring how far off the robot is facing](figures/step/07_carrot.png)

- **Turn:** the angle between where the robot faces and where the carrot is, × 1.9. Here the carrot was 5.1° to
  the left (0.089 in the units the code uses), so the turn command was 1.9 × 0.089 = **+0.17** (positive means
  left, on a scale of −1 to +1).
- **Speed:** full speed when facing the carrot, dropping to 22% when facing well away from it, so the robot turns
  first instead of swinging out in a wide circle. It also slows inside 55 cm of the goal so it doesn't overshoot,
  and by up to 15% when it's unsure of its position. Here it was facing almost straight at the carrot and sure
  of its position (0.89), so it got 0.80 × 0.30 m/s ≈ **0.24 m/s**, the program's top cruising speed.

> Code: `Navigator.action`, the part marked "Steering along the path".

### Step 7. The reflex check

Last, a safety reflex gets a chance to overrule the plan. It ignores the map and the position estimate, and only
looks at what the sensor has *actually measured* in the last moment. The circle around the robot is cut into 36
slices of 10°, and each slice remembers the closest thing seen there recently (a slice not refreshed for 60
steps is forgotten).

![The reflex's memory: the closest thing seen recently in each direction](figures/step/08_reflex.png)

- Something **within 40 cm ahead** (within 30° of straight on): slow down, reaching a full stop at 20 cm.
- Something **within 20 cm at a side**: slow down, while the mapped A* route keeps steering the robot toward the goal.
- Something **within 20 cm ahead**: stop and turn on the spot toward the more open side.

At this moment nothing was that close, so the reflex left the plan alone. The nearest reading, the cone being
passed at the front right, was just outside the 40 cm zone. The reflex exists for when the map is wrong: a cone the robot
hasn't recognised yet, or a position estimate that has drifted. Its distances were widened after a real
ultrasonic collision, where the slow-sweeping sensor didn't re-check the gap in time.

> Code: `Navigator._feed_beam`, `_arc_min`, and the end of `Navigator.action`.

### Step 8. Wheel powers

The navigator's answer is two numbers between −1 and +1: forward speed (where **−1 means stopped**, not
reverse; the robot never reverses) and turn (+ is left). These become a power for each wheel:

![From "go this fast, turn this much" to a power for each wheel](figures/step/09_wheels.png)

1. **Into real units.** Speed: (−1 to +1) → 0 to 0.30 m/s. Turn: −1 to +1 → −2.2 to +2.2 radians per second
   (2.2 is about a third of a full turn per second). Here: **0.24 m/s** and **+0.37 radians per second**.
2. **Mix into two wheels.** To go straight, both wheels get the same power. To turn left, the right wheel gets
   a bit more and the left a bit less. The difference depends on how far apart the wheels are (13.2 cm):
   - forward part = 0.24 ÷ 0.25 (the robot's speed at full power) = **0.96**
   - turn part = 0.37 × (0.132 ÷ 2) ÷ 0.25 = **0.10**
   - left wheel = 0.96 − 0.10 = **0.86**; right wheel = 0.96 + 0.10 = 1.05, **capped at 1.00**.
3. **Send to the motor driver.** The two powers go to the L298N motor driver board, which switches the battery
   on and off to each motor many times a second (gpiozero's default is 100). The share of time it's on sets
   the power.

Notice the cap: the right wheel asked for more than full power and got full power, so this step's turn came out
a little gentler than asked. The simulation caps the wheels in exactly the same way, so it doesn't flatter the
robot.

> Code: `policy_runner.run_policy` (the conversion), `motors.Drive.velocity` (the mixing).

### Step 9. Done yet?

After moving, the program checks how the run is going:

- If the **whole robot** is inside the goal circle, a counter goes up; outside, it goes down (it doesn't
  snap back to zero, so a little wobble at the edge doesn't reset a robot that's parked). When it has been
  inside for 10 s' worth of steps, the run is a **success**.
- If any part of the robot touches the edge of the arena, the run **fails**.
- If time runs out, it's a **timeout**.

Otherwise the program waits out the rest of its 1/50 s and goes back to Step 1. This run reached the goal in
23.9 s.

---

## The worked example in one table

All from the same moment (step 120 of the seed-10000 LiDAR run):

| Step | What came out |
|---|---|
| Start-up guess | 12 cm off, heading right to within 0.4°, confidence 0.75 |
| 2. Position estimate | (3.75, 2.61) m, facing −2°. Truly at (3.69, 2.58), facing −4°: 7 cm off. Confidence 0.89 |
| 5. Path search | looked at 156 of 4,664 squares |
| 6. Carrot | 5.1° to the left → turn +0.17, speed 0.24 m/s |
| 7. Reflex | nothing within range: no change |
| 8. Wheels | left 0.86, right 1.00 (capped) |
| 9. Result | reached the goal in 23.9 s |

## Where each step lives in the code

| Step | File | Where to look |
|---|---|---|
| Start-up | `src/robot/localize.py` | `SpinLocalizer.solve` |
| 1. One reading | `src/robot/sensors.py`, `src/robot/lidar_ld19.py` | `read_stream`, `poll`, `sample` |
| 2. Where am I now? | `src/robot/odometry.py`, `src/robot/localize.py` | `Odometry.update`, `track_step` |
| 3. Cone or wall? | `src/robot/perception.py` | `classify_scan`, `WorldMap`, `FittedCourseMap` |
| 4–7. Plan, steer, reflex | `src/robot/navigator.py` | `_Grid`, `_astar`, `Navigator.action` |
| 8. Wheel powers | `src/robot/policy_runner.py`, `src/robot/motors.py` | `run_policy`, `Drive.velocity` |
| The whole loop | `src/robot/policy_runner.py` (robot), `sim/rl/eval.py` (simulation) | `run_policy`, `main` |

Each of these files now starts with an "IN SHORT" section in plain words, and has plain-words comments at
each step.
