# Simulation — which sim, and why

> All headline results (LiDAR `hero` 100% / `random` 85.6%, ultrasonic `hero`
> 100% / `random` 93.3%) come from the **2-D trainer sim** running the full deploy
> pipeline. The Gazebo package is an **optional cross-check (future work)**, not
> yet wired to the hybrid controller (`avoider_node.py` builds a stale
> observation). Nothing in the experiment depends on it. See
> `docs/how-it-works.md` and `docs/iteration-history.md`.

**There are two sims, with different jobs:**

| Sim | File | Job |
|---|---|---|
| **2-D kinematic trainer** | `sim/rl/world2d.py` (+ `env.py`) | Fast, scalar hot path. Where the **`loc` net is behaviour-cloned** (`bc_pretrain.py`), where the **full hybrid controller is evaluated** (`eval.py --pose-source loc`), and — via `view2d.py` / `view_web.py` — where you can *watch* the robot run with no hardware. Frozen hero cone course; full domain randomisation. See `docs/rl.md` / `docs/how-it-works.md`. |
| **Gazebo Harmonic + ROS 2** | `sim/ros2_ws/src/lekiwi_sim` | Slow, 3-D, real rigid-body physics + rendered `gpu_lidar`. An **independent transfer check**. `avoider_node.py` currently builds a stale obs and needs rework before it can run the current hybrid. |

Both roll the domain-randomisation factors from `sim/domain_randomization.py`
(`python sim/domain_randomization.py --schema` prints the live table). The rest of
this file is mostly about Gazebo; the trainer sim is documented in `docs/rl.md`.

## The choice: **Gazebo Harmonic + ROS 2**, on the native Ubuntu dual-boot

This is the setup a robotics lab or company uses, and the
`sim/ros2_ws/src/lekiwi_sim` package targets it — but wiring it to the current
hybrid controller is still future work (see the top note).

| Option | Verdict |
|---|---|
| **Gazebo Harmonic + ROS 2** — native dual-boot Ubuntu | ✅ **chosen.** Industry/academic default; `gpu_lidar` sensors; the whole thing driven from one `ros2 launch`. |
| Gazebo — in **WSL2** instead of the dual-boot | Works **headless** (batch runs are headless anyway). The GUI is sluggish through WSLg on integrated graphics. Use the dual-boot for anything visual; WSL2 is the on-the-go fallback. |
| Which Gazebo version | **Harmonic** (LTS to 2028, best docs). Not Ionic (non-LTS, EOLs ~2026), not Jetty (newer, needs a `ros_gz` source build on Jazzy), not Fortress (older). |
| Webots | Kept as a **secondary cross-check** (`sim/worlds/arena.wbt`) — "validated in two independent simulators" is a nice line to have, not required. |
| NVIDIA Isaac Sim | Only worth it on an RTX machine. `sim/lekiwi_bot.usda` is ready. Not worth paying for a cloud GPU here. |
| MuJoCo / CARLA / PyBullet | MuJoCo — great for control/RL, weak on sensor sim. CARLA — full-size cars, overkill. PyBullet — a trivial pip fallback if Gazebo will not cooperate. For RL, this project uses a **custom 2-D NumPy sim** (`sim/rl/world2d.py`) instead: no engine to fight, ~1–3k steps/s on the CPU, every physical number explicit, so the real-to-sim gap is a question of values, not hidden engine behaviour. |

**Use the native dual-boot Ubuntu, not WSL2, for the real runs** — it talks to the
host GPU directly, so `ogre2` rendering and the `gpu_lidar` sensors are much
happier. WSL2's WSLg path is virtualised and slow.

Everything consumes the **same** `hardware/params.py` (via `sim/gen_urdf.py`). The
Gazebo node runs whichever controller the real robot runs — the frozen reflex
(`src/robot/avoidance.py`) or the trained RL policy — on the identical 2-number
`(bearing, range)` stream.

---

## What the simulation is *for*

The physical experiment (60 runs, the one fixed hero cone course) has **one
independent variable: sensor type**. The simulation does **not** add variables to
that — it is a companion study with two jobs (eval on `--course hero` for the
prediction, `--course heldout` to show how course-specific the result is):

1. **Prediction.** Run the sim many times per sensor *before* collecting real
   data, and pre-register the predicted collision rate and clearance. This is a
   stronger, falsifiable hypothesis than a hand-wave.
2. **Sim-to-real gap.** After the real runs, compare: where does the real result
   land relative to the simulated distribution? Which simulated imperfection has
   to be turned on before the sim behaves like reality?

## Domain randomisation ("the fuzziness")

**Principle:** model everything a *correctly built* cheap robot really does, model
*nothing* a broken one does, and nothing that only exists as a sim artifact —
the real-to-sim gap target is **zero**. Defined in `sim/domain_randomization.py`
(`--schema` prints the live table). By group:

| Group | Factors |
|---|---|
| **LiDAR physics** | range noise σ (5–30 mm), missed returns (0.5–4 %), **multipath misread** — a valid return reads falsely *close* (0.5–3 %, ghost = 0.1–0.6× true range), faint grazing loss off a cone's curved face (0–6 %), angular jitter (0.2–2°), rotor-speed → scan latency (7–12 Hz), mast-not-level pitch (±1.5°), **self-occlusion** — the LD19's own ribbon sector, a no-return arc dead astern (0–3° half). Beam is a **±4° fan** (nearest hit), matching `lidar_ld19.sample()`. |
| **Ultrasonic physics** | beam half-angle randomised **per episode** (11–18°, cast as a fan), **multipath** — no-echo → fake near reading *or* a valid return reads *long* (2–12 %), **transducer ringing / dead-zone** (3–6 cm — closer reads dropped), **self-occlusion** — the AS5600 encoder post, a no-echo arc dead astern (**3.2–4.3° half**, CAD nominal 3.75; `hardware/verify_fit.py` measures it off the mesh), **CR-servo spin rate** 0.9–1.6 rev/s **+ rev-to-rev wobble** (0–15 %), **AS5600 angle-read error** (0.3–3°/step), **speed-of-sound vs room temperature** (±1.8 %). *Removed as over-pessimistic:* specular-dropout on cones (a curved cone always echoes off some facet) and the "freeze glitch" (the encoder is read fresh every loop). |
| **Vibration** (scales with speed; a fast in-place spin counts) | speed-scaled angular jitter (~0.1° still → 0.8–2.5° moving), extra range jitter (0–10 mm), sensor-aim wobble (0–1.5°) |
| **Drivetrain / body** | motor gain (0.93–1.08 — calibrated robot), motor lag, **residual heading veer** (±0.6°/s, after the `motors.py` trims), friction/slip, motor deadband, skid-steer turn stiction + turn scrub, the differential **wheel-duty clip** from `motors.Drive.velocity` |
| **Timing** | control-loop latency (20–90 ms) with a 2–10 % chance of a 2–4× scheduler spike; **control rate 40–50 Hz** — and the sim integrates odometry + the virtual sweep at the *same real `dt`* as physics, exactly as `policy_runner` measures its loop time |
| **Setup tolerances** (fixed per build) | sensor mount height 95 ± 5 mm + forward-offset band, start-heading error (±2°), residual build-to-build mass gap (±10 g) |
| **Course / venue** | always the hero layout; per-episode variation is one uniform cone size (curriculum-widened) + ±3 cm cone jitter, plus the curriculum-widened spawn band. Sealed **12×20 ft coroplast arena** — a *solid* wall on all four sides at the tape (chassis-rectangle contact = fail + −10), no openings, **no clutter**. |
| **Within-session drift** | battery sag fades motor gain up to 10 %; floor dust drifts friction up to 8 % |

`run`-kind factors resample every episode; `build`-kind stay fixed for a block of
10 (mimicking one physical assembly / session); `drift`-kind ramp 0 → full across
those 10. The sensor + actuator maths lives in **one shared layer**
(`lidar_postprocess`, `sonar_postprocess`, `drive_postprocess`, `latency_ms`) that
**both** the Gazebo node and the Webots controller call — same idea as sharing
`avoidance.decide`.

### Deliberately NOT modelled (that would mean a broken build — fix the robot)

Pi brown-out / reset from motor current (we split the supplies), EMI spikes on the
echo line from a bad ground (twisted leads + common ground + divider), intermittent
loose connectors, a dead sensor, a wheel falling off, running a battery below
7.2 V (the protocol forbids it).

**Report on the board:** the `--pinned` sim distribution (over-optimistic for
LiDAR), the fully randomised sim distribution, and the single real result — and
name the one factor that closed most of the gap.

---

## Running it — Gazebo Harmonic + ROS 2

### Step 0 — which Ubuntu is the dual-boot?

Boot into the native Ubuntu and run `cat /etc/os-release`. Then:

| Ubuntu | ROS 2 distro | apt for the ROS↔Gz bridge (built against Harmonic) |
|---|---|---|
| **24.04** | **Jazzy** | `ros-jazzy-ros-gz` |
| **22.04** | **Humble** | `ros-humble-ros-gzharmonic` |

(Check yours — it may differ.)

### Step 1 — install (once)

```bash
# --- Gazebo Harmonic (OSRF apt repo) ---
sudo apt update && sudo apt install -y curl lsb-release gnupg
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list
sudo apt update && sudo apt install -y gz-harmonic

# --- ROS 2 (follow docs.ros.org to add the ROS 2 apt repo first) ---
# 24.04:  sudo apt install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz
# 22.04:  sudo apt install -y ros-humble-desktop ros-dev-tools ros-humble-ros-gzharmonic
```

> **conda:** if your shell shows `(base)`, Anaconda is shadowing the system Python
> that `rclpy` needs. Run `conda config --set auto_activate_base false`, open a new
> shell, and don't `conda activate` in the ROS terminal.

### Step 2 — build the package

```bash
cd /path/to/lidar-vs-ultrasonic
python3 sim/gen_urdf.py                 # -> sim/ros2_ws/src/lekiwi_sim/description/lekiwi_bot.urdf
source /opt/ros/$ROS_DISTRO/setup.bash
cd sim/ros2_ws
colcon build --packages-select lekiwi_sim
source install/setup.bash
export LEKIWI_REPO=/path/to/lidar-vs-ultrasonic   # so the node finds src/robot/avoidance.py
```

### Step 3 — run

```bash
# LiDAR condition, 200 domain-randomised episodes, headless:
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar episodes:=200 \
    gz_extra:='-s --headless-rendering '

# ultrasonic condition:
ros2 launch lekiwi_sim arena.launch.py sensor:=ultrasonic episodes:=200 \
    gz_extra:='-s --headless-rendering '

# "perfect sim" baseline (no randomisation):
ros2 launch lekiwi_sim arena.launch.py sensor:=lidar     episodes:=50 pinned:=true
ros2 launch lekiwi_sim arena.launch.py sensor:=ultrasonic episodes:=50 pinned:=true
```

Drop `gz_extra:=...` to watch it in the Gazebo GUI (fine on the dual-boot; slow in
WSL2). Each run appends to `sim/results/sim_runs.csv` — **same columns as
`data/runs.csv`** — so:

```bash
python3 analysis/analyze.py sim/results/sim_runs.csv
```

### Topics (all bridged, see `config/bridge.yaml`)

| topic | type | dir |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gz → ROS (360° LiDAR) |
| `/sonar` | `sensor_msgs/LaserScan` | Gz → ROS (±13° cone on the spinning rotor; node takes the min) |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Gz |
| `/spin_cmd` | `std_msgs/Float64` | ROS → Gz (sonar rotor speed, rad/s) |
| `/joint_states` | `sensor_msgs/JointState` | Gz → ROS (rotor angle) |
| `/odom` | `nav_msgs/Odometry` | Gz → ROS (pose + body velocity for the obs; collision / clearance scoring) |

`avoider_node.py` is *meant* to run the same trained ONNX policy the real
robot runs, on the 14-cone hero course, with the same cone-contact / off-course
/ held-goal / timeout outcomes as `sim/rl/env.py`. It needs `onnxruntime` in
the ROS 2 Python env; point it at a policy with
`policy:=/abs/path/policy_lidar.onnx` (defaults to `sim/rl/checkpoints/`).

### Not yet run on hardware, and not obs-compatible with the current policy

The package is structurally complete but has **not** been run in a live
ROS 2 + Gazebo session, and its `_tick()` currently builds a small, older
observation array that does **not** match what the current
`policy_<sensor>.onnx` expects (`OBS_DIM` in `src/robot/obs_spec.py`) — it
would need rework (build the obs via the shared `obs_spec.build_obs`, same as
`policy_runner.py` does) before it can run the current policy at all.
Version-sensitive spots (the `gz service` reset call, the `/odom` frame
convention, plugin availability) are tagged `# VERIFY ON UBUNTU` in
`lekiwi_sim/avoider_node.py`. Expect real shake-out work, not just an evening.

---

### Webots — LEGACY (not maintained)

`sim/worlds/arena.wbt` + `sim/controllers/avoider/avoider.py` are frozen at the
pre-cone-course design (3-obstacle course, reflex `decide()`). Not ported, not on
the critical path — the Gazebo companion already gives the independent-simulator
check. Left in the tree for reference only.

### Isaac Sim (only on an RTX machine)

Open `sim/lekiwi_bot.usda`, add an RTX Lidar prim under `/lekiwi_bot/lidar_link`
and a proximity sensor under `/lekiwi_bot/ultrasonic_link`, run the ONNX policy.

---

`avoider_node.py` and the real robot are meant to run the same
`policy_<sensor>.onnx` on the same obs, so the controller is shared between
the Gazebo companion and the robot — exactly like `sensors.py` is the only
thing that differs between the two real conditions. As of now that's the
*intent*, not yet the reality — see "Not yet run on hardware" above.
