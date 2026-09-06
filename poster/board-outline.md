# Tri-fold board outline

Left = setup, centre = the experiment, right = results & meaning. Short text; let
the robot photo, the course photo, and the two key charts carry it.

## Title (top centre)
**Same Brain, Different Eyes: LiDAR vs. Ultrasonic for Robot Obstacle Avoidance**
Your name · category · year

---

## LEFT PANEL

### 1. Question & Hypothesis
- One sentence: *How does sensor type (360° LiDAR vs. 360° spinning ultrasonic sonar) affect
  an autonomous robot's obstacle avoidance?*
- **One independent variable: sensor type.** Two levels: LiDAR, ultrasonic.
- Hypothesis **with its reason** — narrow (~1°) light beam, reflects off a cone
  at almost any angle, vs. wide (~20–30°) sound beam that glances off a cone's
  slanted face (specular) and can straddle two cones at once.
- H0: sensor type has no effect on collision rate or clearance.

### 2. How the two sensors work
- Small labelled diagram: a narrow LiDAR beam vs. a wide sonar cone hitting a
  slanted traffic cone → where the sonar echo goes (glances away / straddles two
  cones) and where each sensor is *predicted* to fail.
- Key specs: LD19 — 360°, ~1° resolution, ±45 mm, Class 1 laser, 30 klux.
  HC-SR04 — 40 kHz, ~15° half-beam, specular echo.

### 3. Building the robot
- Photo of the finished robot, parts labelled: LD19 on the printed mast, HC-SR04
  on the spinning turret, Raspberry Pi, 4WD chassis.
- "Identical chassis, motors, speed cap, RL controller, and course. The sensor
  swaps on a shared 4-bolt printed mount — nothing else is touched."
- **Total cost: $____ (under the $300 budget).** Parts + ~$3 of filament.

---

## CENTRE PANEL

### 4. The controlled design
- The "same brain, different eyes" flow:
  `sensor.read_stream() → RL policy (scan encoder + landmark cross-attention +
  GRU) → (v, ω) → drive`, at 50 Hz, with `read_stream()` boxed as the ONLY
  swapped part — both sensors hand the policy the **same** `(bearing, range)`
  stream.
- Controlled-variables table (short version of experiment-design §4): mass (coin
  ballast), speed cap, **the controller** (one GRU-384 RL policy, weights
  frozen at the pilot), sensor height (95 mm), the one fixed course, lighting,
  battery 7.2–8.0 V, operator. Deploy is **blind** — no start jig; that's a
  controlled variable too (neither sensor gets an easier starting pose).

### 4b. The neural network  (small inset)
- One diagram: `obs(235) → scan encoder + landmark cross-attention → MLP →
  GRU(384) → (v, ω)`. "A recurrent policy trained by reinforcement learning
  (PPO) — ~2.8M weights, entirely on a laptop CPU, no GPU. It has to localise
  itself from the scan alone — no known start pose — by matching what it sees
  against the known cone layout."
- "Trained in a fast 2-D sim across dozens of randomised physics factors, on
  the sealed hero-course arena, then frozen and exported to ONNX for the
  Raspberry Pi. See `sim/rl/ladder_log.md` for the full training story — the
  blind self-localisation problem took real iteration to crack."
- Training-curve thumbnail: success rate vs. steps, both sensors on one axis.

### 5. The fixed course
- `docs/course_map.png` + an overhead photo of the real 20 × 12 ft course: 14
  identical traffic cones on their taped marks, the 3 ft goal disc at the far
  end, the reference ruler.
- "The exact cone course, reward and success rules from a published Isaac Sim
  training task. Built once, never moved — cone type is a fixed property of the
  course, not a variable. Success = whole robot inside the goal disc, held 0.5 s."

### 6. Procedure
- 30 runs LiDAR + 30 runs ultrasonic, sensor alternated every run, filmed from
  above, scored **blind** to the sensor label, **code and policy weights frozen**
  after piloting (`git tag pilot-frozen`).
- One annotated video frame showing how *minimum clearance* was measured against
  the ruler.

### 7. Simulation companion
- One line + a Gazebo screenshot: "The same robot and course in Gazebo, run
  hundreds of times per sensor with randomised noise / obstacle jitter / friction,
  to predict the result and measure the real-to-sim gap."
- Second line: "The RL policy is *trained* in a faster 2-D version of the same
  course rolling the identical 30 factors — so it never learns a clean world."

---

## RIGHT PANEL

### 8. Results
- **Chart 1** — collision rate, LiDAR vs. ultrasonic (`analysis/figures/collision_rate.png`).
- **Chart 2** — minimum clearance to the nearest cone, box + points (`clearance.png`).
- Stats box: χ² (Yates) *p* and rate difference with 95% CI; Welch *t* /
  Mann–Whitney on clearance with Cohen's *d*; scan-latency table.
- Real result vs. the Gazebo distribution (with and without randomisation).

### 9. Conclusion
- Accept / reject H0 in one sentence, with the numbers.
- Which hypotheses held (H1 collisions, H2 clearance & reaction distance).
- The honest other side: the ultrasonic turret is ~4x cheaper (~$25 vs $99), simpler, and
  light-independent for this task. The Gazebo companion over-predicts the LiDAR — by how much, and why.

### 10. Limitations & next steps
- 30 per group → only a large effect is detectable; result is tied to this one
  course; one robot, one unit of each sensor; spinning turret makes the ultrasonic
  scan slower (report the ms); the RL policy is trained in simulation, so some of
  the gap is the policy's own real-to-sim transfer (report the pinned-vs-random
  sim spread next to the real number).
- Next: sensor fusion, more courses, a matte-black obstacle (a fair LiDAR
  weakness), an outdoor / sunlight run.

### 11. Sources & acknowledgements
- LD19 datasheet, HC-SR04 references, code repo, who helped and how.

---

## Bring to the table
- The robot + a charged battery; both sensor modules to show the swap.
- Laptop: one clean LiDAR run and one ultrasonic failure, side by side.
- `data/runs.csv` printed; `analysis/summary.md`; `sim/rl/ladder_log.md` excerpt if asked "how hard was training, really?"
- Rehearsed 30-second and 2-minute versions. Prep: "why not a camera?" (compute
  cost, lighting dependence — you chose to isolate two range sensors) and
  "why is one variable enough?" (it's the only thing you manipulated; the course
  is a fixed control).
