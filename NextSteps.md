# Next steps and improvements

What the real data collection on the mini course (2026-12-03 to 12-04) showed could be done
better. Every run listed here was **counted as collected**. Nothing was re-run or thrown out, and
no robot code was changed during collection. This is a list for the next version of the
experiment and for the "limitations" part of the write-up.

## 1. How the runs were scored

- **No video.** None of the scored runs were filmed, so `min_clearance_cm` and
  `reaction_dist_cm` are blank (0 for collisions), and no one scored the runs without knowing the
  sensor. `docs/procedure.md` planned for both. Next time, film every run from above.
- **Successes were scored on arrival.** The run was stopped when the robot reached the target.
  Nobody watched the 10 s hold that `procedure.md` uses to define `cleared`.
- **The outcome labels were stretched to fit.** `procedure.md` says `localization_failed` means
  "never started to drive", `collision` means "touched a cone", and `out_of_bounds` means "touched
  a wall". In practice:
  - LiDAR session 20, runs 1 and 3 drove, got lost after the spin loop and touched nothing. They
    are labelled `localization_failed`.
  - Ultrasonic session 21, run 2 was ended by the robot's motor stall check (`robot_outcome` =
    `motor_fault`) while pushing against something. It is labelled `collision`, but it is not
    recorded whether that something was a cone or a wall.

  Next time, add the labels that actually happened, such as "lost while driving" and "stalled",
  and record what was touched.
- **The robot can't record the outcome itself.** `run_trial` marks every run `interrupted`,
  because each one was ended with Ctrl+C. The real outcome was typed as a free-text note and
  filled in afterwards. Next time, `run_trial` should ask for the outcome label when the run ends.
- **The obstacle isn't recorded by the robot either.** The obstacle used was added to the notes
  afterwards. For the pilot runs (12/1, 14/1-3, 16/1) nobody remembered which obstacle it was. Add
  an `--obstacle` option to `run_trial`.
- **No time limit.** Runs use `timeout=unlimited`, and a run stuck in its start-up search could
  go on for minutes. Choose a fixed cutoff before collection, for example "no movement after
  3 min = `localization_failed`".

## 2. How the experiment was set up

- **The sensors were not alternated.** All the LiDAR runs came first (sessions 13 and 17-20), then
  the ultrasonic runs (21 on). `procedure.md` alternated L and U within each session, so that the
  time of day, the battery level and wear affect both sensors equally. Next time, follow the
  alternating order.
- **Small samples.** There were 10 controls and 3 runs per obstacle for each sensor, all with the
  obstacle at one taped spot, (1.528, 1.085) m. More runs and more spots would make the
  differences stronger.
- **Operator position.** During the start-ups in sessions 17-18 the operator stood within the
  sensor's view (the pre-check read 66-67 cm on the right). Mark a fixed spot outside the course
  to stand on.
- **One unexplained pre-check.** In session 20, run 2, the pre-check read 33 cm in front, while
  the other runs read 76-78 cm. Something was in front of the robot during the check.
- **The head angle wasn't checked after module swaps.** After the swap to the ultrasonic, the
  head-angle check (`python -m src.robot.sensors --selftest ultrasonic`: a book straight ahead
  should read about 0°, on the left about +90°) was not repeated. Add it to the swap routine.

## 3. LiDAR behaviour to improve

- **The spin loop at obstacles.** Every LiDAR failure at the taped spot (8 of 12 obstacle runs)
  started the same way: the robot alternated full-speed turns on the spot (±0.145 m/s) with
  creeping. That made the odometry drift, and the robot either hit something or lost track of
  where it was ("got dizzy"). Possible fixes: commit to one side of the obstacle for a while, and
  re-check the position with a scan after any long spin.
- **A confident wrong first fix skips the search.** The first start-up solve often comes out at
  about (0.51, 1.68) instead of the true start (0.432, 1.575). When its confidence passed the
  cutoff (17/3: 0.78, 18/3: 0.72), the robot skipped the 8-turn search and started 14-32 cm off.
  Fix: always do at least one turn and rescan before trusting the first solve.
- **It thought it had arrived 70 cm short.** In 20/1 the robot stopped about 70 cm before the
  goal, believing it had arrived, because the drift from the spin loop was never corrected.

## 4. Ultrasonic behaviour to improve

1. **The beam hears the floor.** The transducer sits about 10 cm above the floor and its beam
   is a cone about ±15° wide, so its lower edge reaches the floor about 0.4-0.8 m away. The floor
   is the same distance away in every direction, so the readings form full circles around the
   robot (seen in RANGE 3D on 2026-12-02 and in every session 21 start-up). The LiDAR's thin
   horizontal beam never touches the floor. The simulation has no floor echo, which is why it
   predicted 99.5% for the ultrasonic. This is a sim-to-real gap.
2. **The start-up settles on the wrong place.** In session 21 runs 1-4 the robot sat on the true
   start, but every start-up search ended near the goal cones at about (2.25, 0.62), with
   confidence 0.00. A ring of floor echoes at one distance in every direction fits "objects all
   around me", and the cluster of cones by the goal fits that best. Fixes: tilt the sensor up a
   few degrees or mount it higher, check in open space that the ring is gone, and add a floor
   echo to the simulation so that it predicts this.
3. **It drives with no confidence.** After the 8 turns the robot drives on its best guess even
   when the confidence is 0.00 (21/2 then stalled against an object). Next time, refuse to drive
   below a minimum confidence and keep searching, or end the run as `localization_failed`.
4. **The wide beam sees few walls.** From the real scan: walls echo only when the head points
   almost straight at them, while hollow cones are heard across about ±36° and also bounce off the
   walls (mirror images). From the start, the robot mostly hears cones, so a "cones around me"
   pattern can match the wrong cluster of cones. Next time, find the position from wall distances
   first, or use longer still scans before the first solve. Each 1.6 s start-up sweep collects only
   about 36 readings.
5. **The head pauses twice per turn**, so readings bunch up at some angles. The solver already
   spreads them out evenly by angle; a smoother servo or a steadier spin speed would help.

## 5. Robot and Pi

- **Power.** The Pi's USB power bank ran flat after a long day and the Pi dropped off the network.
  After recharging, the Pi reported a low-voltage dip at boot (`vcgencmd get_throttled` =
  `0x50000`). Next time: use a bigger bank or a spare one, keep it above about 30%, and check
  `get_throttled` = `0x0` after a fresh boot before each session.
- **Wi-Fi drops.** SSH timed out several times while ping still worked. Keep the Pi nearer the
  router, or use a wired link for copying data between sessions.
- **The Pi's clock is wrong.** Log times are about 3 h behind the real time, so the log and the
  CSV disagree. Set the time zone and turn on network time.
- **Calibration warnings.** Every run prints "never measured: DRIVE_SPEED, LEFT_TRIM, RIGHT_TRIM".
  Measure them with `python -m src.robot.calibrate`, or remove the warning if the defaults are
  intended.
- **Wheel speed readings.** In the logs the measured wheel speed is often about twice the target
  (for example, target 0.12 m/s, measured 0.25 m/s, at very low power). Check the encoder counts
  and the speed controller against a timed 1 m drive.
- **The CSV was corrupted once.** The 2026-12-01 row contained 75 null bytes, probably from power
  being lost during a write. `run_trial` should write a temporary file and rename it, so a power
  cut can't damage the file.
- **A stray file.** An empty file named `--controller` sits in `~/robot` on the Pi. It is
  harmless; delete it.

## 6. The RANGE 3D viewer

- **Show the raw scan.** The rings in the viewer are real readings (floor echoes, see 4.1), not a
  drawing fault. A view of the raw scan in the robot's own frame during start-up would have shown
  this straight away.
- **Mark "unsure" more clearly.** At confidence below about 0.1, the robot model could be drawn
  faded, so viewers don't read its position as real.
