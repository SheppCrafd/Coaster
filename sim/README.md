# The simulation

`sim/rl/` holds the simulation that the experiment's predictions come from. It is a 2-D model of this robot and course (`world2d.py`) that runs the robot's own code
for seeing, finding its position, and planning (`eval.py`). What it models, how, and its results are in [`../docs/simulation.md`](../docs/simulation.md).

(`rl` stands for "reinforcement learning", an older way of training that is no longer used. The folder keeps its name.)

```
rl/world2d.py              how the robot moves, both sensors, the narrowing cones, and touching things
rl/env.py                  builds a randomly varied world for each run
rl/eval.py                 runs the robot's program for N simulated runs, and writes a results file
rl/view_web.py             turns simulated runs into a web page that you can play back
domain_randomization.py    the random physical factors and their ranges
                           (python sim/domain_randomization.py --schema)
course_generator.py        makes cone courses by computer (the standard course comes from it)
render_course_map.py       draws docs/course_map.png and prints the measurements for building the course
gen_urdf.py                makes the robot's description file from hardware/params.py (for Gazebo)
gen_usd.py                 makes an OpenUSD model of the robot from hardware/params.py (for Isaac Sim)
gen_arena_sdf.py           makes the course as a Gazebo world
ros2_ws/src/lekiwi_sim/    a Gazebo Harmonic and ROS 2 package (see below)
worlds/, controllers/      an earlier Webots model of an older course, kept for reference
```

("lekiwi" is an old name for this robot kit. The file and folder names still use it.)

## The Gazebo package

`ros2_ws/src/lekiwi_sim` is a Gazebo Harmonic and ROS 2 package. It has a launch file, the course world, the link between ROS and Gazebo topics, and a controller node (`lekiwi_sim/avoider_node.py`).
It is meant as an independent 3-D cross-check. But the node was written for an older controller that used a neural network, and it has not been run in a live session. Before you use it, it must be changed to
call `src/robot/perception.py`, `localize.py` and `navigator.py` the way `rl/eval.py` does. The places that depend on versions are marked `# VERIFY ON UBUNTU`. The steps for building and launching it are in
[`../docs/simulation.md`](../docs/simulation.md#gazebo-cross-check-not-up-to-date).
