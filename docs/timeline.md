# Timeline — 6 weeks

Assumes ~6 weeks from start to board due. If you have closer to 4, compress
Weeks 2–3 and skip the Gazebo companion (`docs/simulation.md`) — but keep the
controller training (the localisation net is ~40 min/sensor of laptop time via
`sim/rl/bc_pretrain.py`; the navigator is code, nothing to train).

> **2026-09-06:** controller done — hybrid (loc net + classical navigator),
> sim results lidar hero 100% / random 86%, ultrasonic hero 100% / random 93%.
> `docs/how-it-works.md`, `docs/ITERATION_HISTORY.md`, `sim/rl/NIGHT_REPORT.md` SESSION 3.

## Week 1 — design locked, everything ordered, prints started
- [ ] Read `experiment-design.md`; write the final question + hypotheses into your lab notebook
- [ ] **Order the LiDAR** (longest shipping)
- [ ] Order Raspberry Pi + microSD
- [ ] Order chassis kit, L298N, HC-SR04, FS90R continuous servo, AS5600 encoder, 6-wire slip ring, power bank, 18650 + charger, wiring kit, standoffs
- [ ] Start the spend log in `bill-of-materials.md`
- [ ] `pip install trimesh manifold3d numpy-stl`; run `python hardware/generate.py`
      then `python hardware/verify_fit.py` — must print **PASS**
- [ ] **Print** `deck`, `lidar_mast`, `sonar_turret_base`, `sonar_turret_rotor`, `sonar_encoder_gantry`, `battery_clip`
      (PLA/PETG, 0.2 mm, 3+ walls, 25%+ infill). ~8–10 h total print time
- [ ] Flash Raspberry Pi OS Lite; SSH in; install packages (`build-guide.md` §1)
- [ ] Line up ~240 sq ft of floor; get 14 identical cones; lots of painter's tape; pick a light-meter app

## Week 2 — mechanical build
- [ ] Assemble chassis, mount motors and wheels
- [ ] Fit the printed `deck`; re-run `verify_fit.py` mental checklist against the real parts
- [ ] Wire L298N ↔ Pi ↔ 18650 pack; **common ground**; add kill switch
- [ ] Motor drive test; straight-line trim; speed calibration to ~0.25 m/s
- [ ] Build the arena + the ONE fixed cone course from `docs/course.md` (tape 20×12 ft, place + outline all 14 cones, tape the goal disc — no spawn points to mark, deploy is blind)
- [ ] Set up the overhead camera position; mark tripod feet

## Week 3 — sensors integrated + sim built
- [ ] LiDAR: bolt to `lidar_mast`; live `scan()` in Python; set the forward-angle offset; ASCII-radar selftest
- [ ] HC-SR04 turret: slip-ring + AS5600 (I2C) wired, spin calibrated to ~1.25 rev/s, `scan()` selftest
- [ ] Measure LiDAR scan plane and HC-SR04 axis with a ruler — both **95 ± 3 mm**
- [ ] Confirm the shared `read_stream()` interface (both sensors → `(bearing, range)` at 50 Hz); sanity-check the reflex baseline
- [ ] Measure and record scan latency for both sensors
- [ ] **Train the RL policy** on the laptop: `pip install -r sim/rl/requirements-rl.txt`, then run both
      sensors with identical flags (see `docs/commands.md` — current recipe is a two-phase, multi-hour
      CPU run; run both in parallel, watch the log rather than budgeting a fixed time)
- [ ] `python sim/rl/eval.py` both policies, `--course hero` **and** `--course heldout`, + a `--pinned`
      baseline → `sim/results/rl_eval.csv`; target 85%+ on both courses before copying the two `.onnx` to the Pi
- [ ] (Companion) install Gazebo; `python sim/gen_urdf.py`; `colcon build`, `ros2 launch lekiwi_sim arena.launch.py`;
      run 100 sim episodes/sensor with `sim/domain_randomization.py`

## Week 4 — pilot + freeze
- [ ] 5 pilot runs per sensor on the real course, no code changes needed
- [ ] Re-verify speed and mass parity after a sensor swap
- [ ] Two people score 3 pilot videos; check clearance agreement (±2 cm)
- [ ] Pass the **pilot gate** checklist in `procedure.md`
- [ ] `git commit` + `git tag pilot-frozen`; do not touch `avoidance.py`, the training code, or the two `policy_<sensor>.onnx` again
- [ ] Print the run-log sheet / the 6-session order table

## Week 5 — data collection
- [ ] 6 sessions × 10 runs (5 LiDAR + 5 ultrasonic, alternating) = **60 runs**, all filmed
- [ ] Battery voltage + robot mass logged every run; recharge/rotate packs
- [ ] Copy `runs.csv` + videos off the Pi after every session (back up twice)

## Week 6 — analysis + board
- [ ] Score every video (blind); build the sensor↔run-ID key last
- [ ] Join labels; run `analysis/analyze.py`; check the figures
- [ ] Compare the real 60 runs to the Gazebo distribution → the real-to-sim gap
- [ ] Write results + discussion; state limitations honestly
- [ ] Build the tri-fold from `poster/board-outline.md`
- [ ] Dry-run the 2-minute explanation; prep the "why not a camera?" answer
- [ ] Buffer: re-run any session with a discovered protocol slip

## If you fall behind — cut in this order
1. The Gazebo companion study (keep it as "future work" on the board)
2. Drop to 20 runs per sensor (40 total); note the reduced power in the write-up
3. Drop to 15 runs per sensor (30 total) — the floor for a believable result

Do **not** cut: the single fixed cone course, the pilot gate, blind scoring,
battery-voltage + mass control, or the code freeze. Those are what make it legit.
