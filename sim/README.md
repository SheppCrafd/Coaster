# Simulation

`sim/rl/` holds the simulator the experiment's predictions come from: a 2-D
physics and sensor model of this robot and course (`world2d.py`) that runs the
robot's own perception, localisation, and navigation code (`eval.py`). What it
models, how, and its results: [`../docs/simulation.md`](../docs/simulation.md).

```
rl/world2d.py              robot motion, both sensors, tapered cones, contact
rl/env.py                  builds a randomised world each episode
rl/eval.py                 runs the robot's pipeline for N episodes -> results CSV
rl/view_web.py             renders episodes as an HTML playback page
domain_randomization.py    the randomised physical factors and their ranges
                           (python sim/domain_randomization.py --schema)
course_generator.py        the cone-course generator the hero course comes from
render_course_map.py       draws docs/course_map.png and prints the build spec
gen_urdf.py                robot URDF from hardware/params.py (Gazebo)
gen_usd.py                 robot OpenUSD model from hardware/params.py (Isaac Sim)
gen_arena_sdf.py           the course as a Gazebo world
ros2_ws/src/lekiwi_sim/    Gazebo Harmonic + ROS 2 package (see below)
worlds/, controllers/      an earlier Webots model of a superseded course, kept for reference
```

## Gazebo package

`ros2_ws/src/lekiwi_sim` is a Gazebo Harmonic + ROS 2 package: a launch file,
the course world, the ROS–Gazebo topic bridge, and a controller node
(`lekiwi_sim/avoider_node.py`). It is meant as an independent 3-D cross-check,
but the node still targets a retired neural-network controller and has not been
run in a live session. Before use, it must be changed to call
`src/robot/perception.py`, `localize.py`, and `navigator.py` the way
`rl/eval.py` does. Version-sensitive spots are marked `# VERIFY ON UBUNTU`. Build
and launch steps: [`../docs/simulation.md`](../docs/simulation.md#gazebo-cross-check-not-yet-current).
