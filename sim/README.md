# sim/ — simulation companion

Same robot, same fixed course, run hundreds of times per sensor with
**domain randomisation** to (1) predict the physical result and (2) measure the
**sim-to-real gap**. Full rationale + which simulator to use:
[`../docs/simulation.md`](../docs/simulation.md).

**Which simulator?** Webots (runs on the laptop, professional, do this one).
Gazebo + ROS 2 in WSL2 is the optional "industry" cross-check. Isaac Sim only if
you get an RTX machine.

```
gen_urdf.py            -> lekiwi_bot.urdf   (Webots / Gazebo / PyBullet / MuJoCo)
gen_usd.py             -> lekiwi_bot.usda   (Isaac Sim / Omniverse; pip install usd-core)
domain_randomization.py  the "fuzziness" ranges + samplers  (python sim/domain_randomization.py --schema)
worlds/arena.wbt       Webots world: the fixed course
worlds/arena.sdf       Gazebo world: the fixed course
controllers/avoider/   Webots controller -> imports the REAL src/robot/avoidance.py
results/sim_runs.csv   written by the controller; SAME schema as data/runs.csv
```

## Quick start (Webots)

```bash
python sim/gen_urdf.py
python sim/gen_usd.py
# install Webots R2023b+  ->  open sim/worlds/arena.wbt
webots --stdout --batch --mode=fast --minimize sim/worlds/arena.wbt      # --sensor lidar
# edit the robot's controllerArgs to "--sensor" "ultrasonic", run again
python analysis/analyze.py sim/results/sim_runs.csv
```

## The shared-code invariant

`controllers/avoider/avoider.py` imports `src.robot.avoidance.decide`. The sim
and the real robot run the **identical** decision function. Only the sensing in
front of it differs — in the real world that's `src/robot/sensors.py`
(LiDAR class vs. Ultrasonic class); in sim it's the Webots `Lidar` vs.
`DistanceSensor` branch of `avoider.py`.

## Regenerating after a hardware change

`gen_urdf.py` and `gen_usd.py` both read `hardware/params.py`. Change a dimension
there, re-run `hardware/verify_fit.py`, then re-run both `gen_*` scripts so the
sim and the robot stay in sync.
