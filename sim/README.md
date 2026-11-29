# The simulation

`sim/rl/` holds the active 2-D simulation. It runs the robot's perception, localization, and
navigation code against a model of the robot and course. Its model and evaluation workflow are in
[`../docs/simulation.md`](../docs/simulation.md).

(`rl` is a legacy directory name retained for path compatibility.)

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
worlds/, controllers/      archived Webots assets; not part of the active simulation path
```

(`lekiwi` is a package identifier retained for ROS compatibility.)

## The Gazebo package

`ros2_ws/src/lekiwi_sim` is a Gazebo Harmonic and ROS 2 package. It has a launch file, the course world, the link between ROS and Gazebo topics, and a controller node (`lekiwi_sim/avoider_node.py`).
It is an experimental 3-D integration. Its ONNX-policy controller is not the active rule-based
navigation stack, so do not use it for performance claims. The build and launch steps are in
[`../docs/simulation.md`](../docs/simulation.md#experimental-gazebo-integration).
