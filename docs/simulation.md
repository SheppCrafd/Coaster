# Simulation — which sim, and why

**There are two sims, with different jobs:**

| Sim | File | Job |
|---|---|---|
| **2-D kinematic trainer** | `sim/rl/world2d.py` (+ `env.py`) | Fast (~2k steps/s/env, pure numpy). Where the **RL policy is trained** — the hero cone course (a fresh generated seed every episode), the original's reward + success/fail, millions of randomised steps on the laptop CPU. See `docs/rl.md` / `docs/course.md`. |
| **Gazebo Harmonic + ROS 2** | `sim/ros2_ws/src/lekiwi_sim` | Slow, 3-D, real rigid-body physics + rendered `gpu_lidar`. An **independent transfer check** and the pre-registered *prediction* of the real result. |

Both roll the **same 30 domain-randomisation factors** from
`sim/domain_randomization.py`. The rest of this file is mostly about Gazebo; the
trainer sim is documented in `docs/rl.md`.

## The choice: **Gazebo Harmonic + ROS 2**, on the native Ubuntu dual-boot

This is the setup a robotics lab or company actually uses. Decided; the
`sim/ros2_ws/src/lekiwi_sim` package is built for it.

| Option | Verdict |
|---|---|
| **Gazebo Harmonic + ROS 2** — native dual-boot Ubuntu | ✅ **chosen.** Industry/academic default; `gpu_lidar` sensors; the whole thing driven from one `ros2 launch`. |
| Gazebo — in **WSL2** instead of the dual-boot | Works **headless** (batch runs are headless anyway). GUI is sluggish through WSLg on Iris Xe. Use the dual-boot for anything visual; WSL2 is the on-the-go fallback. |
| Which Gazebo version | **Harmonic** (LTS to 2028, best docs). Not Ionic (non-LTS, EOLs ~2026), not Jetty (newer, needs a `ros_gz` source build on Jazzy), not Fortress (older). |
| Webots | Kept as a **secondary cross-check** (`sim/worlds/arena.wbt`) — "validated in two independent simulators" is a nice board line, not required. |
| NVIDIA Isaac Sim | Only if an **RTX machine** turns up (school lab). `sim/lekiwi_bot.usda` is ready. Not worth cloud-GPU money for a fair. |
| MuJoCo / CARLA / PyBullet | MuJoCo = great for control/RL, weak on sensor sim. CARLA = full-size cars, overkill. PyBullet = trivial pip fallback if Gazebo won't cooperate. For RL we use a **custom 2-D numpy sim** (`sim/rl/world2d.py`) instead — no engine to fight, ~1–3k steps/s on the CPU, every physical number explicit so the real-to-sim gap is a question of values not hidden engine behaviour. |

**Use the native dual-boot Ubuntu, not WSL2, for the real runs** — it talks to the
Iris Xe GPU directly (real Mesa/i915 driver), so `ogre2` rendering and the
`gpu_lidar` sensors are much happier. WSL2's WSLg path is virtualised and slow.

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

**Principle:** model everything a *correctly built* $200 robot really does, and
model *nothing* that only a broken robot does. Defined in
`sim/domain_randomization.py` (`python sim/domain_randomization.py --schema` prints
the live table). The **30 factors**, by group:

| Group | Factors |
|---|---|
| **LiDAR physics** | range noise σ (5–30 mm), missed returns (0.5–4 %), **faint extra dropout off a cone** (`lidar_dark_dropout`, small — cones are bright), angular jitter (0.2–2°), rotor-speed → scan latency (7–12 Hz), mast-not-level pitch (±1.5°) |
| **Ultrasonic physics** | beam half-angle (11–18°), **specular no-echo off a cone's slanted face** (15–80 %, fires on every cone hit), **multipath / ghost echo** (2–12 %), **transducer ringing / dead-zone** (3–6 cm), rotor speed 0.9–1.6 rev/s + period wobble, **encoder angle error** (0.3–3°), **speed-of-sound vs room temperature** (±1.8 %).  (`sonar_absorb_dropout` is still defined for the legacy 3-obstacle sim front-ends; the RL env doesn't use it — no soft targets on the cone course.) |
| **Vibration** (only while moving) | extra range jitter (0–10 mm), sensor-aim wobble (0–1.5°) — smears both sensors |
| **Drivetrain / body** | motor gain (0.85–1.12), **gear-cogging speed/heading micro-noise** (0–6 %), **constant veer** from wheel-diameter mismatch (±2°/s), floor friction (0.55–1.0) |
| **Timing** | control-loop latency (20–90 ms) **with a 2–10 % chance of a 2–4× scheduler spike** |
| **Setup tolerances** (fixed per build) | sensor mount height 95 ± 5 mm, start-heading error (±2°), residual build-to-build mass gap (±10 g) |
| **Course** | fresh generated cone layout + spawn every episode (`--course random`); per-episode cone-position jitter ±3 cm; 4–14 clutter boxes around the footprint |
| **Within-session drift** | battery sag fades motor gain up to 10 % across a session; floor dust drifts friction up to 8 % |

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

(The WSL2 you have is 22.04 → Humble. Your dual-boot may differ — check it.)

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

> **conda:** your shell shows `(base)` — Anaconda shadows the system Python that
> `rclpy` needs. Run `conda config --set auto_activate_base false`, open a new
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
| `/odom` | `nav_msgs/Odometry` | Gz → ROS (collision / clearance scoring) |

### Not yet run on hardware

The package is structurally complete but has **not** been run in a live
ROS 2 + Gazebo session. Version-sensitive spots (the `gz service` reset call, exact
plugin availability) are tagged `# VERIFY ON UBUNTU` in
`lekiwi_sim/avoider_node.py`. Expect ~an evening of shake-out.

---

### Webots (secondary cross-check)

`sim/worlds/arena.wbt` + `sim/controllers/avoider/avoider.py` (same
`avoidance.py`). Install Webots R2023b+, open the world, set the robot's
`controllerArgs` to `--sensor lidar|ultrasonic`. Optional — do it only if you want
the "two independent simulators agreed" line on the board.

### Isaac Sim (only on an RTX machine)

Open `sim/lekiwi_bot.usda`, add an RTX Lidar prim under `/lekiwi_bot/lidar_link`
and a proximity sensor under `/lekiwi_bot/ultrasonic_link`, reuse `decide()`.

---

`avoider_node.py` (and the Webots controller) import the real
`src/robot/avoidance.py`, so the decision logic is shared between every sim and
the robot — exactly like `sensors.py` is the only thing that differs between the
two real conditions.
