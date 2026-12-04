# Next steps

Open work for contributors, found during the real mini-course data collection (2026-12-03/04).
Each item says what to do and why. Session and run numbers (for example 21/2 = session 21,
run 2) refer to rows in `data/runs.csv`.

## Ultrasonic

- [ ] **Stop the beam from hitting the floor.** The transducer sits about 10 cm above the floor
  and its beam is a cone about ±15° wide, so the beam's lower edge meets the floor 0.4-0.8 m
  away. The floor is the same distance away in every direction, so the scan shows a ring of
  echoes around the robot. That ring caused every ultrasonic control run to fail (21/1-4): the
  start-up search matched it to the cluster of cones by the goal and ended at about (2.25, 0.62),
  with confidence 0.00. The start moved on 2026-12-03 from spot B (0.45, 0.90) to (0.432, 1.575),
  25 cm from the top wall, a spot chosen by searching in the simulation, which has no floor echo.
  The earlier ultrasonic practice runs from spot B mostly localized near the right place. The fix
  is designed but not yet tested on the robot: `hardware/stl/us_extender.stl`, an upside-down V that
  clips into the head and holds the board tilted 15° up (`python hardware/verify_us_extender.py`
  checks it). It needs the reprinted `us_gantry.stl`, whose neck is set back 3 mm so the cans clear
  it, and the branch `us-extender-v`, whose robot code and sim use the new sensor position (arm
  45 mm, swept circle 50.2 mm). Print both, fit them, then check in open
  space that `python -m src.robot.sensors --selftest ultrasonic` reports no echo in any direction.
- [ ] **Add the floor echo to the simulation.** The simulation has no floor, which is why it
  predicted 99.5% for the ultrasonic. This is a sim-to-real gap. Model the beam's lower edge
  against the floor in `sim/rl/world2d.py` and `src/robot/sonar_model.py`.
- [ ] **Refuse to drive with no confidence.** After its 8 turns, the start-up drives on its best
  guess even when the confidence is 0.00 (21/2-4 then drove into objects). Keep searching below a
  minimum confidence, or end the run as `localization_failed`. Change the simulation's start-up
  (`sim/rl/eval._resolve_startup_pose`) the same way.
- [ ] **Rely less on cones.** Walls echo only when the head points almost straight at them, but
  hollow cones are heard across about ±36° and also bounce off the walls (mirror images). Try
  finding the position from wall distances first, or take a longer still scan before the first
  solve: each 1.6 s start-up sweep collects only about 36 readings.
- [ ] **Smooth the head's spin.** The head pauses twice per turn, so the readings bunch up at some
  angles. Try a smoother servo or a steadier spin speed.

## LiDAR

- [ ] **Break the spin loop at obstacles.** All 8 LiDAR failures with the obstacle on the route
  started the same way: the robot alternated full-speed turns on the spot (±0.145 m/s) with
  creeping, the odometry drifted, and it either hit something or lost track of where it was
  (20/1 stopped 70 cm short of the goal, believing it had arrived). Make it commit to one side of
  the obstacle for a while, and re-check its position with a scan after any long spin.
- [ ] **Don't trust the first start-up solve alone.** The first solve often comes out at about
  (0.51, 1.68) instead of the true start (0.432, 1.575). When its confidence passes the cutoff
  (17/3: 0.78, 18/3: 0.72), the robot skips the search and starts 14-32 cm off. Always do at
  least one turn and rescan before trusting it.

## Recording and scoring runs

- [ ] **Ask for the outcome when the run ends.** `run_trial` records every run as `interrupted`,
  because each one is ended with Ctrl+C. Have it ask for the outcome label and write that instead
  of a free-text note.
- [ ] **Add an `--obstacle` option to `run_trial`,** so the obstacle and its position are saved
  with the run. Several pilot runs have no record of which obstacle was used.
- [ ] **Add a time limit.** Runs use `timeout=unlimited`, and a run stuck in its start-up search can
  go on for minutes. Add a default cutoff, for example no movement after 3 min =
  `localization_failed`.
- [ ] **Widen the outcome labels.** `docs/procedure.md` defines `localization_failed` as "never
  started to drive" and `collision` as "touched a cone". Some runs fit neither: 20/1 and 20/3
  drove, got lost and touched nothing, and 21/2-4 were ended by the motor stall check with no
  record of what was touched. Add labels such as `lost_while_driving` and `stalled`, and update
  `analysis/analyze.py` to match.
- [ ] **Make CSV writes safe from power cuts.** One row in `data/runs.csv` was filled with null
  bytes, probably from a power loss mid-write. Write a temporary file and rename it.

## Procedure (`docs/procedure.md`)

- [ ] **Film every run** from above, and score the videos without knowing the sensor, so that
  `min_clearance_cm`, `reaction_dist_cm` and the 10 s hold are measured. The 2026-12 runs were
  not filmed.
- [ ] **Alternate the sensors** within each session, as the order table says. In 2026-12 all the
  LiDAR runs came before all the ultrasonic runs, so time of day and battery level could differ
  between the two sensors.
- [ ] **More runs and more obstacle spots.** The 2026-12 data has 10 controls and 3 runs per
  obstacle per sensor, with every obstacle at one spot, (1.528, 1.085) m.
- [ ] **Mark where the operator stands** outside the course and outside the sensor's view. In
  sessions 17-18 the pre-check read 66-67 cm to the right: the operator.
- [ ] **Check the sensor after every module swap:** the ultrasonic self-test (a book straight
  ahead reads about 0°, on the left about +90°) and the open-floor check for floor echoes.
- [ ] **Check the Pi's power before each session.** The USB power bank ran flat during a long
  session. After a fresh boot, `vcgencmd get_throttled` must read `0x0`, and the bank should be
  above about 30%.

## Robot and Pi set-up

- [ ] **Measure the drive calibration.** Every run warns "never measured: DRIVE_SPEED, LEFT_TRIM,
  RIGHT_TRIM". Measure them with `python -m src.robot.calibrate`, or remove the warning if the
  defaults are intended.
- [ ] **Check the wheel speed readings.** The measured wheel speed is often about twice the target
  (target 0.12 m/s, measured 0.25 m/s, at very low power). Check the encoder counts and the speed
  controller against a timed 1 m drive.
- [ ] **Set the Pi's time zone.** The Pi runs on US Pacific time, so its logs read 3 h behind the
  laptop's Eastern time. Set it with `sudo timedatectl set-timezone America/New_York`.

## RANGE 3D viewer

- [ ] **Show the raw scan** in the robot's own frame during start-up, so floor echoes and other
  sensor faults are obvious at a glance.
- [ ] **Fade the robot model when it is unsure** (confidence below about 0.1), so viewers don't
  read a guessed position as real.
