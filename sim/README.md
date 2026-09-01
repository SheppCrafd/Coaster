# sim/ — simulation companion

Same robot, same fixed course, run hundreds of times per sensor with
**domain randomisation** to (1) predict the physical result and (2) measure the
**real-to-sim gap**. Full rationale + install/run steps:
[`../docs/simulation.md`](../docs/simulation.md).

**Simulator: Gazebo Harmonic + ROS 2**, on the native Ubuntu dual-boot
(24.04 → Jazzy, 22.04 → Humble). WSL2 works headless as a fallback. Webots is
kept as an optional second simulator.

```
gen_urdf.py            -> lekiwi_bot.urdf  +  ros2_ws/src/lekiwi_sim/description/lekiwi_bot.urdf
gen_usd.py             -> lekiwi_bot.usda  (Isaac Sim; pip install usd-core)
domain_randomization.py  30 factors + the SHARED sensor/actuator physics layer
                         (lidar_postprocess / sonar_postprocess / drive_postprocess);
                         python sim/domain_randomization.py --schema

ros2_ws/src/lekiwi_sim/           the ROS 2 package  (colcon build --packages-select lekiwi_sim)
  launch/arena.launch.py          gz sim + ros_gz bridge + spawn robot + avoider node
  worlds/arena.sdf                the fixed 3-obstacle course
  config/bridge.yaml              /scan /sonar /cmd_vel /spin_cmd /odom /joint_states topic map
  lekiwi_sim/avoider_node.py      sense -> src.robot.avoidance.decide() -> /cmd_vel, log, reset
  description/lekiwi_bot.urdf     written by gen_urdf.py (git-ignored; regenerate)

worlds/arena.wbt + controllers/avoider/   Webots (secondary)
results/sim_runs.csv                       written by the node; SAME schema as data/runs.csv
```

## Quick start

```bash
# on the dual-boot Ubuntu, with ROS 2 + gz-harmonic installed (see docs/simulation.md)
python3 sim/gen_urdf.py
cd sim/ros2_ws && colcon build --packages-select lekiwi_sim && source install/setup.bash
export LEKIWI_REPO=$(git -C ../.. rev-parse --show-toplevel)

ros2 launch lekiwi_sim arena.launch.py sensor:=lidar      episodes:=200 gz_extra:='-s --headless-rendering '
ros2 launch lekiwi_sim arena.launch.py sensor:=ultrasonic episodes:=200 gz_extra:='-s --headless-rendering '
python3 ../../analysis/analyze.py results/sim_runs.csv
```

## The shared-code invariant

`avoider_node.py` imports `src.robot.avoidance.decide`. The sim and the real
robot run the **identical** decision function. Only the sensing in front of it
differs — real world: `src/robot/sensors.py` (LiDAR class vs. Ultrasonic class);
sim: the `/scan` vs. `/sonar` branch of `avoider_node.py`.

## Status

The package is structurally complete and every file is syntax/XML-checked, but it
has **not** been run in a live ROS 2 + Gazebo session. Version-sensitive spots are
tagged `# VERIFY ON UBUNTU`.
