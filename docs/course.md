# The course

One fixed course is built and used for every run. Its layout comes from
`sim/course_generator.py` (seed 0 of the "hero" configuration), rounded to whole
inches for building. The same numbers are in `src/robot/course.py`, which the
robot and the simulator both read.

![course map](course_map.png)

Regenerate the diagram:

```bash
python sim/render_course_map.py --hero --out docs/course_map.png
```

## Footprint

**20 ft × 12 ft** (6.096 m × 3.6576 m). The origin `(0, 0)` is the corner at the
start end, on the low-Y side. **X** runs down the length toward the goal; **Y**
runs across the width. The outline is taped once and never moves; the arena
walls stand on the tape line on all four sides.

## Goal

A disc **3 ft (0.914 m) in diameter**, centred at **X = 5.84 m (19′2″),
Y = 1.83 m (6′0″)**: the far end, centred across the width. Tape or paint it
once.

## Cones

14 identical printed cones (`hardware/stl/cone.stl`, rendered from
`hardware/cad/sensorbot.scad` by `hardware/build_stl.py`):

- **101.6 mm (4 in) across at the base, 30 mm across at the open top,
  228.6 mm (9 in) tall.**
- The taper is part of the specification: at the 95 mm sensor height a cone is
  about 72 mm across, and the simulator models the sensors seeing exactly that.
- All one colour. The colours on the map are labels only.

Place each cone's base centre on its mark and draw around the base on the tape,
so a displaced cone goes back exactly.

| # | X | Y | | # | X | Y |
|--:|--:|--:|---|--:|--:|--:|
| 1 | 15′6″ (4.72) | 10′0″ (3.05) | | 8 | 3′7″ (1.09) | 8′2″ (2.49) |
| 2 | 10′9″ (3.28) | 10′2″ (3.10) | | 9 | 17′8″ (5.39) | 4′7″ (1.40) |
| 3 | 16′4″ (4.98) | 1′6″ (0.46) | | 10 | 8′1″ (2.46) | 9′9″ (2.97) |
| 4 | 16′5″ (5.00) | 6′5″ (1.96) | | 11 | 15′1″ (4.60) | 3′6″ (1.07) |
| 5 | 1′8″ (0.51) | 2′4″ (0.71) | | 12 | 7′1″ (2.16) | 2′7″ (0.79) |
| 6 | 12′0″ (3.66) | 4′11″ (1.50) | | 13 | 5′3″ (1.60) | 1′8″ (0.51) |
| 7 | 13′3″ (4.04) | 7′5″ (2.26) | | 14 | 6′5″ (1.96) | 7′8″ (2.34) |

Metres in parentheses.

## Start placement

There is no marked start point and no heading jig. For each run the operator
places the robot so that the **midpoint of its rear axle is at least 20 cm from
every cone's base edge, from every wall, and from the edge of the goal disc**,
at any heading. The robot starts with no knowledge of where it is: its odometry
begins at `(0, 0, 0)` and it localises itself against the known room and cone
map before driving. The simulator samples start poses by the same rule.


## Outcome of a run

- **Success:** the robot's whole outline stays inside the goal disc for 10 s.
- **Fail, cone:** any part of the robot touches a cone.
- **Fail, wall:** any part of the robot touches an arena wall.
- **Timeout:** no success within 80 s of the robot starting to drive (after its
  startup self-location).

The robot's outline is the deck, both drive wheels, the caster, and, with the
ultrasonic sensor fitted, the circle its spinning head sweeps
(`src/robot/footprint.py`). On the real robot, contact is scored from the
overhead video ([`procedure.md`](procedure.md)).

## In the simulator

`sim/rl/eval.py --course random` runs this course with start poses drawn by the
placement rule above: the prediction for the real runs. `--course hero` uses one
fixed start pose as a reference. `--course heldout` generates different cone
layouts from unseen seeds; since the robot is given this course's map, it is
expected to fail there, and it serves only as a stress test. The Gazebo world
`sim/ros2_ws/src/lekiwi_sim/worlds/arena.sdf` is generated from the same layout
by `python sim/gen_arena_sdf.py`.
