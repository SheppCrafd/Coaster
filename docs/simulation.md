# Simulation — which sim, and why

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
| MuJoCo / CARLA / PyBullet | MuJoCo = great for control/RL, weak on sensor sim. CARLA = full-size cars, overkill. PyBullet = trivial pip fallback if Gazebo won't cooperate. |

**Use the native dual-boot Ubuntu, not WSL2, for the real runs** — it talks to the
Iris Xe GPU directly (real Mesa/i915 driver), so `ogre2` rendering and the
`gpu_lidar` sensors are much happier. WSL2's WSLg path is virtualised and slow.

Everything consumes the **same** `hardware/params.py` (via `sim/gen_urdf.py`) and
the **same** decision code (`src/robot/avoidance.py`).

---

## What the simulation is *for*

The physical experiment (60 runs, one fixed course) has **one independent
variable: sensor type**. The simulation does **not** add variables to that — it is
a companion study with two jobs:

1. **Prediction.** Run the sim many times per sensor *before* collecting real
   data, and pre-register the predicted collision rate and clearance. This is a
   stronger, falsifiable hypothesis than a hand-wave.
2. **Sim-to-real gap.** After the real runs, compare: where does the real result
   land relative to the simulated distribution? Which simulated imperfection has
   to be turned on before the sim behaves like reality?

## Domain randomisation ("the fuzziness")

Defined in `sim/domain_randomization.py`. Each simulated episode samples these;
the *physical* experiment pins every one of them.

| Factor | Range sampled in sim | Why it matters |
|---|---|---|
| LiDAR range noise σ | 0–30 mm | Datasheet is ±45 mm; clean sim is 0 |
| LiDAR dropout (missed returns) | 0–5 % of points | Dust on the window, dark/shiny spots |
| LiDAR angular jitter | 0–2° | Datasheet angular error |
| Sonar beam half-angle | 10–20° | Real HC-SR04 ≈ 15°; sim default is a thin ray |
| Sonar specular dropout on surfaces >20° tilt | 0–80 % "no echo" | The angled-board failure mode |
| Sonar absorption dropout on the foam block | 0–70 % "no echo" | The soft-obstacle failure mode |
| Obstacle pose | ±3 cm, ±5° per obstacle | You never tape them down perfectly |
| Floor friction coefficient | 0.6–1.0 | Wheel slip on the turn |
| Motor gain / speed | ±12 % | Battery sag inside the 7.2–8.0 V band |
| Sensor mount height | 95 ± 4 mm | Print tolerance + assembly |
| Control loop latency | 20–120 ms | Pi scheduling, servo settle |

**Report on the board:** the sim distribution with *no* randomisation (over-
optimistic for LiDAR), the sim with *full* randomisation, and the single real
data point — and name the one factor that closed most of the gap.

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
| `/sonar` | `sensor_msgs/LaserScan` | Gz → ROS (±13° cone; node takes the min) |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Gz |
| `/pan_cmd` | `std_msgs/Float64` | ROS → Gz (servo sweep) |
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
