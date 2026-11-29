# Mini course: build and trial guide

The mini course is a 10 by 6 ft (3.048 by 1.8288 m) alternative arena. It uses the same robot,
walls, cone type, target, control code, scoring, and sensor swap as the full course. It is valid
validated comparison data **only if every scored LiDAR and ultrasonic run uses this same mini layout**.
Never combine it with 20 by 12 ft course data in one result table.

![Mini course map](mini_course_map.png)

## Build it

Use seven ordinary printed cones and one 3 ft target circle. Exact coordinates and the marked
start are in [the procedure](procedure.md#mini-practice-course). Tape around every cone base and
the target. Start at X = 0.40 m, Y = 0.914 m, facing +X for every mini-course run. Cone #3 blocks
a physical straight drive to the target, so the robot must plan a route.

```powershell
python sim/render_course_map.py --mini --out docs/mini_course_map.png
```

## Run it fairly

Keep the battery range, lighting, robot mass, overhead camera, alternating sensor order, and blind
video scoring from the main procedure. The smaller arena means the conclusion applies to this mini
course, not automatically to bigger or different obstacle layouts.

## Simulate and drive

```bash
python sim/rl/eval.py --sensor lidar --mini-course --episodes 30 --pinned
python sim/rl/eval.py --sensor ultrasonic --mini-course --episodes 30 --pinned
python -m src.robot.run_trial --sensor lidar --controller policy --session 1 --run 01 --mini-course --view
```

`--view` serves RANGE 3D on port 8080 with the mini walls, seven cones, target, scan beams, and
the robot's real-part model.
