# Tri-fold board outline

Left panel = setup, center = the experiment, right = results & meaning.
Keep text short; let photos and the two or three key charts carry it.

## Title (top center)
**Same Brain, Different Eyes: Does a Spinning LiDAR Beat Ultrasonic Sonar at
Obstacle Avoidance?**
Your name · category · year

---

## LEFT PANEL

### 1. Question & Hypothesis
- The one-sentence question.
- Hypothesis with its *reason* (beam width + how light vs. sound reflect).
- H0.

### 2. Background
- 3–4 sentences: how LiDAR (time-of-flight light, ~0.8° beam) and ultrasonic
  (40 kHz sound, ~20–30° cone, specular echo) actually work.
- A labeled diagram of each beam next to a flat wall, a tilted wall, and a foam
  block — showing *predicted* failure modes.

### 3. Building the Robot
- Photo of the finished robot with parts labeled (Pi, LD19, HC-SR04 on servo,
  L298N, battery pack).
- One line: "identical chassis, motors, speed (0.25 m/s), and avoidance code —
  the only change is the sensor and the ~40 lines that read it."
- Total cost line: **$____ (under the $300 budget).**

---

## CENTER PANEL

### 4. The Controlled Design
- The "same brain, different eyes" flowchart: `scan() → decide() → drive()`, with
  `scan()` boxed as the only swapped part.
- Table of controlled variables (short version of experiment-design §4).
- Photo of the 2×2 m arena from above with the 5 obstacle positions and the
  reference ruler visible.

### 5. Procedure
- The 5 obstacles in a row, each photographed with a ruler, captioned with what it
  tests (flat / curved / soft / angled / thin).
- "10 runs × 2 sensors × 5 obstacles = 100 runs, filmed from above, scored blind
  to which sensor was used, battery held at 7.2–8.0 V, code frozen after piloting."

### 6. Measurements
- Define collision, minimum clearance, reaction distance — with a single
  annotated video frame showing how clearance was measured against the ruler.

---

## RIGHT PANEL

### 7. Results
- **Chart 1:** collision rate by obstacle type, LiDAR vs. ultrasonic (from
  `analysis/figures/collision_rate.png`).
- **Chart 2:** mean minimum clearance ± SD by obstacle type
  (`clearance.png`).
- **Chart 3 (if interaction is significant):** the interaction plot.
- A small stats table: χ² overall; per-obstacle Fisher p / Cohen's d; ANOVA
  interaction p. Mark which pass α = 0.05 and α = 0.01.

### 8. Conclusion
- Accept / reject H0 in one sentence, with the numbers.
- Which hypotheses held (H1 collisions? H2 soft/angled gap? H3 reaction distance?).
- The honest other side: ultrasonic cost ~$____ vs LiDAR ~$____, lower power, no
  moving parts, and (if tested) equally light-independent for this task.

### 9. Limitations & Next Steps
- 10 runs/cell → only large effects detectable; 5 obstacles, one robot, one unit
  of each sensor; servo sweep makes the ultrasonic scan slower (report the ms).
- Next: sensor fusion (use both), more obstacle types, outdoor / sunlight test,
  add a low-reflectivity black panel for a fair LiDAR weakness.

### 10. Sources & Acknowledgements
- Datasheets (LD19, HC-SR04), any code references, who helped and how.

---

## Also bring to the table
- The robot itself + a charged battery.
- Laptop with the video of one clean LiDAR run and one ultrasonic failure.
- The lab notebook (`LOG.md` printed).
- `data/runs.csv` printed, and `analysis/summary.md`.
- 30-second and 2-minute spoken versions rehearsed. Prep an answer for
  "why not just use a camera?" (cost of compute, lighting dependence, you chose to
  isolate two range sensors).
