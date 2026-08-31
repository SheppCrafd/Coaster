# Simulation — which sim, and why

## "Is there something more professional than Webots?"

Short version: **Webots is already a professional tool** — it's a mature
commercial product (Cyberbotics), open-sourced in 2018, and the official
simulator for several international robotics competitions. The thing people mean
by "looks unprofessional" is its default grey rendering, not the engine. For a
science fair it is completely credible and it *runs on your laptop*.

If you want the setup a robotics **lab or company** would actually use, that's
one of these — ranked by how much pain each costs you on this hardware:

| Tier | Simulator | On your laptop? | Why it's the "professional" answer | Cost |
|---|---|---|---|---|
| **A** | **Webots** | ✅ native Windows, fine on Iris Xe | Real `Lidar` + sonar `DistanceSensor` nodes; imports the URDF; competition-grade | $0 |
| **B** | **Gazebo (`gz sim` Harmonic) + ROS 2** | ⚠ yes, via **WSL2 Ubuntu**, headless for batch runs | The academic/industry default; `gpu_lidar` + ray sensors; same URDF, `<gazebo>` sensor blocks already in `sim/lekiwi_bot.urdf`; world in `sim/worlds/arena.sdf` | $0 |
| **C** | **NVIDIA Isaac Sim / Isaac Lab** | ❌ needs an RTX GPU — use a **school/library RTX PC** or a **rented cloud GPU** (~$0.5–1.5/hr, so ~$15–25 total) | The frontier: RTX ray-traced LiDAR, photoreal. Model is `sim/lekiwi_bot.usda` | $0–25 |
| — | MuJoCo | ✅ CPU, fast | Gold standard for *control/RL*, but you'd hand-roll the sensor ray-casts (not its strength here) | $0 |
| — | CARLA | ❌ heavy GPU | Built for full-size autonomous cars, overkill | — |

### Recommendation

1. **Do the study in Webots (Tier A).** It's the only one that "just works" on
   Miryam, and it's legitimately professional. Use it for the live board demo too.
2. **If you want the extra credit / the industry story:** also run it in
   **Gazebo + ROS 2 (Tier B)** inside WSL2. Same `sim/lekiwi_bot.urdf`, world in
   `sim/worlds/arena.sdf`. Mention on the board that you validated across two
   independent simulators.
3. **Isaac Sim (Tier C)** only if an RTX machine falls in your lap — the
   `sim/lekiwi_bot.usda` is ready for it. Not worth $25 of cloud time for a fair.

All three consume the **same** `hardware/params.py` dimensions via
`sim/gen_urdf.py` / `sim/gen_usd.py`, and the **same** decision code
(`src/robot/avoidance.py`).

### PyBullet fallback (if even Webots fights you)

`pip install pybullet`, load `sim/lekiwi_bot.urdf`, simulate the LiDAR with
`p.rayTestBatch` (360 rays from `lidar_link`) and the sonar with ~15 rays over
±13°. Runs anywhere, pip-only, less pretty for the board.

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

## Running it

```bash
# 0. model files (re-run whenever hardware/params.py changes)
python sim/gen_urdf.py         # -> sim/lekiwi_bot.urdf   (Webots, Gazebo, PyBullet, MuJoCo)
python sim/gen_usd.py          # -> sim/lekiwi_bot.usda   (Isaac Sim; needs: pip install usd-core)
python sim/domain_randomization.py --schema   # see the randomisation ranges
```

### Tier A — Webots (do this one)

1. Install Webots R2023b+ from cyberbotics.com.
2. `File > Open World >` `sim/worlds/arena.wbt`.
3. The robot's `controllerArgs` pick the sensor: `--sensor lidar` or
   `--sensor ultrasonic`, plus `--episodes N` and `--pinned`.
4. Batch, headless:
   ```
   webots --stdout --batch --mode=fast --minimize sim/worlds/arena.wbt
   ```
   `sim/controllers/avoider/avoider.py` runs 50 domain-randomised episodes and
   appends to `sim/results/sim_runs.csv` — SAME schema as `data/runs.csv`, so
   `python analysis/analyze.py sim/results/sim_runs.csv` just works.
5. Run once more with `--sensor ultrasonic`, and a `--pinned` batch of each for
   the "perfect sim" baseline.

### Tier B — Gazebo + ROS 2 (optional, the "industry" story)

In **WSL2 Ubuntu 24.04** (Windows Gazebo is not worth the trouble):
```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz gz-harmonic
gz sim -r -s --headless-rendering sim/worlds/arena.sdf          # world + sensors
ros2 run ros_gz_sim create -world lidar_vs_ultrasonic -file sim/lekiwi_bot.urdf
# LiDAR on /scan, sonar on /sonar, drive on /cmd_vel (blocks already in the URDF)
```
Port `avoider.py`'s loop to a tiny ROS 2 node (subscribe `/scan` or `/sonar`,
call `decide()`, publish `/cmd_vel`). Log to the same CSV schema.

### Tier C — Isaac Sim

On an RTX machine: open `sim/lekiwi_bot.usda`, add an **RTX Lidar** prim under
`/lekiwi_bot/lidar_link` and a sonar/proximity sensor under
`/lekiwi_bot/ultrasonic_link`, reuse `decide()`.

---

`sim/controllers/avoider/avoider.py` imports the real `src/robot/avoidance.py`,
so the decision logic is shared between every sim and the robot — exactly like
`sensors.py` is the only thing that differs between the two real conditions.
