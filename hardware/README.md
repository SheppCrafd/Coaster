# Printed parts

Eleven 3D-printed parts hold the sensors and electronics on a 2-wheel chassis kit with a front
caster wheel. Four make up the base, five make up the ultrasonic module, and two make up the
LiDAR module. Three more things are printed as well: one test piece for your printer, and the
course props (`cone` and `wall_corner`). Everything is printed in PLA plastic.

The only fasteners are M2, M2.5 and M3 screws and nuts, and 10 cm cable ties. Nothing needs
drilling: the base is held on only through holes the kit's clear plate already has. Nothing
reaches past the edge of the clear plate.

```
cad/sensorbot.scad   The design file for every part. A number marked MEASURE depends on the parts
                     you have. Measure it and type it in before you print.
cad/kit_plate.scad   The kit's clear plate, every hole in it, and the motors, wheels and caster fixed to it.
build_stl.py         Run it as python hardware/build_stl.py. It makes stl/*.stl and robot_assembled.glb.
verify_fit.py        Run it as python hardware/verify_fit.py. It writes FIT_REPORT.md.
verify_assembly.py   Run it as python hardware/verify_assembly.py. It writes ASSEMBLY_REPORT.md.
params.py            The sizes the simulation and the exports use. verify_fit.py checks them against the design.
stl/                 The finished printable parts, already turned the way they print. Do not edit by hand.
robot_assembled.glb  Every printed part in its place (in metres, with +Z up). Opens in any 3D viewer.
```

## How to make the parts

Run these on your laptop, in the top folder, with `(.venv-rl)` showing. If you have not
installed the packages and OpenSCAD yet, do step 0.2 in `BUILD.md` first.
```powershell
# OpenSCAD 2025 or later must be on the PATH, or give its full path:
# $env:OPENSCAD = "C:\path\to\openscad.exe"
pip install trimesh manifold3d shapely
python hardware/build_stl.py
python hardware/verify_fit.py        # every check must say PASS
python hardware/verify_assembly.py   # every check must say PASS
```

**Measure before you print.** Printing a part that does not fit wastes hours and plastic.

1. **The clear plate.** `kit_plate.scad` was measured from a ruler and three photos of the real
   plate, to about ±0.5 mm. Check two numbers that the photos could not settle: the plate's
   thickness (`plate_t`, taken as 3.0 mm), and the distance from the wheel axle to the front edge
   (`x_front`, 130 mm; the photos suggest 128).
2. **Every `MEASURE` number** in `sensorbot.scad`. `BUILD.md` step 3.4 lists them. Change each one
   in the `.scad` file and in `params.py`. Then run `build_stl.py`, `verify_fit.py` and
   `verify_assembly.py` again. Print only when every check says PASS.

## The parts

| Part | What it does |
|---|---|
| **The base** | |
| `body` | Sits on the clear plate, 1.5 mm inside its edge all round. The power bank lies on its floor, between two low walls, and slides in through a slot in the rear panel. A wiring channel 9 mm wide runs along each side, outside those walls. The body also carries the jumper-wire dock (2 rows of 6 pins, on the right), the two pins that line up a sensor module, and the two clips that hold it down. The roof covers the rear part. The sensor module sits on the front part. |
| `roof` | The flat lid over the rear of the body. The Pi hangs under it, upside down, on four posts. It has vents over the Pi's processor and a notch to reach the Pi's microSD card. |
| `undertray` | Hangs under the clear plate. It has a cage behind the motors for the 18650 battery holder, a clip for the battery's on/off switch, a spine between the motors that carries the GY-521 turn sensor, and two arms in front that reach the screws beside the caster. Eight screws clamp the body and the undertray together through the plate. |
| `driver_tray` | Carries the L298N motor driver. A ring rests on top of the power bank, round the board, with four posts that hold it by its screw holes. The board's parts face down, its parts hang through the ring onto the bank, and its heat sink hangs behind the bank. Behind the bank the ring's −Y side rests on the wall beside it. It sits under the Pi's microSD end, toward the −Y side. |
| **Ultrasonic module** | |
| `us_base` | The module's plate. It drops onto the body. It carries the collar and stub the head turns on, the slip ring (hanging inside the stub), the servo, the post for the gantry, and the socket for the jumper wires. |
| `us_rotor` | The turning part. A disc rests on the collar, with a 33-tooth gear above it. The head clips onto its neck, and the angle sensor's magnet sits in the top of its hub. A small tube in it turns the slip ring's turning end. |
| `us_head` | Clips onto the rotor. It holds the HC-SR04, whose two sound transducers (the round "eyes") face outward, 40 mm from the spin axis. A counterweight on the far side balances it, using nuts on four bolts. |
| `us_pinion` | A 27-tooth gear that drops over the servo's arm. It drives the rotor's 33 teeth. |
| `us_gantry` | Holds the AS5600 angle sensor over the magnet. Its narrow neck is the only part in the ultrasonic sensor's view (see "Parts that block the view"). |
| **LiDAR module** | |
| `lidar_base` | The module's plate. The LD19 sits on it, with its window 101 mm above the floor. Behind the LD19 are wells for nuts that set the module's weight. |
| `lidar_lid` | A press-fit lid over the weight wells. |
| **Other** | |
| `fit_test` | **Print this first.** One piece, 84 × 64 mm, smaller than two bank cards. It tests every fit on the robot before you print the rest (see "The test piece"). |
| `cone` × 14 | The course cones (see "Course cones" below). |
| `wall_corner` × 4 | Holds the paper wall at each corner. It is taped to the floor. |

Every part prints in the position it is saved in, without supports.

![The robot with each sensor module, and the printed parts](../docs/figures/robot_assembly.png)

`FIT_REPORT.md` lists each part's size, volume and weight.

For live checks of the electronics and a map of their automated tests, see
[smoke-tests/README.md](smoke-tests/README.md).

## The test piece

Snap the square coupon off `fit_test` (two thin sprues hold it). Then test each fit with the real
parts. If a fit is wrong, change the number in brackets in `sensorbot.scad`, run `build_stl.py`
again, and print a new test piece.

1. Press the coupon down onto the clip on the tall block until it clicks. Push the clip's top to let it go. This is the same clip that holds a sensor module on (`T_SNUG`).
2. Turn the coupon's big round hole on the round stub. It must turn freely, with little play (`T_BEAR`).
3. Press an M2, an M2.5 and an M3 nut into the three six-sided pockets, and pass each screw through its hole (`T_SNUG`).
4. Drive an M2, an M2.5 and an M3 screw into the three small holes. Each must cut its own thread and hold (`P_M2`, `P_M25`, `P_M3`).
5. Slide a male jumper housing into one cell and a female one into the other. They must be snug, not loose (`T_SNUG`).
6. Press the AS5600's magnet into its pocket (`T_PRESS`).
7. Pass a cable tie through its slot.
8. Slide an edge of the HC-SR04's board into the narrow slot. It must slide without wobbling (`T_SNUG`).

## Screws

Every screw is a Phillips pan-head screw from the M2, M2.5 and M3 screw kit in the parts list
(row 17). A Phillips #1 screwdriver fits all of them. In the design file, `sensorbot.scad`
lists each screw (the `FASTENERS` entries) with its position, its direction, and the parts it
goes through. It also checks that every screw is in the kit and long enough.

| Screw | How many | Where |
|---|--:|---|
| M2 × 4 | 1 | the servo's arm (the screw that comes with the servo) |
| M2 × 8 | 2 | the servo's flange, into nuts |
| M2 × 12 | 1 | the base, through the plate behind the axle, into a nut |
| M2.5 × 6 | 7 | the Pi (4) and the LD19 (3), into nuts |
| M2.5 × 8 | 4 | the roof, into the body |
| M2.5 × 12 | 5 | the base, through the plate, into nuts |
| M3 × 8 | 11 | the motor driver (4), the turn sensor (2), the slip ring (3), the AS5600 (2) |
| M3 × 12 | 2 | the base, through the plate beside the caster, into nuts |
| M3 × 16 | 2 | the gantry, onto its post |
| M3 × 20 | 4 | the head's counterweight bolts |

A screw that does not go into a nut cuts its own thread in a small hole in the plastic.

**Nuts.** 3 M2 nuts, 12 M2.5 nuts and 2 M3 nuts hold the screws above. The head's counterweight
also takes 4 to 20 M3 nuts, and the LiDAR module's weight wells take about 50 M3 and 40 M2.5 nuts.
The screw kit has 100 nuts of each size, which is enough.

**Holes in the clear plate.** None need drilling. The eight base screws use holes the plate
already has. The positions are in millimetres, measured from the middle of the wheel axle, with
+X pointing forward and +Y pointing left:

- M2.5 × 12: (−20.5, ±24.1), (−34.8, ±42.5) and (16.3, 0)
- M2 × 12: (−14.8, 0)
- M3 × 12: (85.6, ±39.5), the middle slot of each set of three beside the caster

**Cable ties.** Printed bars cross the wiring channels high up, so the wires lie under them. Each
module has loops on its top for cable ties: four on the ultrasonic module and two on the LiDAR module.

## Building order

The order matters. Some screws and parts are hidden by parts that go on later.
`verify_assembly.py` checks that every step in this order can really be done.

The base:

1. On the bench, screw the GY-521 turn sensor under the undertray's spine, chip facing down
   (2 screws, M3 × 8).
2. On the bench, screw the L298N motor driver onto the four posts of the `driver_tray`, from above, with its parts facing down and its heat sink at the end nearer the tray's rear edge (4 screws, M3 × 8).
3. Slide the 12 male jumper housings (2 rows of 6, pins up) into the body's dock from its rear
   end, until they click past the small bumps.
4. Press a nut into each six-sided pocket under the undertray: M2.5 at the five M2.5 holes, M2 at
   (−14.8, 0), and M3 at the two holes beside the caster. Hold the undertray under the clear
   plate and stand the body on top. Then drive the eight base screws down through the body and
   the plate into the nuts. The grooves in the body's outer walls let the screwdriver reach.
5. Push the 18650 holder up into its cage until it clicks past the small bumps. Push the
   on/off switch up into its clip behind the cage until it clicks.
6. Slide the power bank in through the slot in the body's rear panel, with its USB end towards
   you. Lift it a little as it passes over the low ridge just inside the slot. Once it is all the
   way in, it drops down behind the ridge, which keeps it in. Then lower the driver tray, with the
   motor driver on it, straight down onto the power bank. The heat sink goes down behind the bank.
7. On the bench, screw the Pi upside down onto the four posts under the roof, with its microSD
   end at the rear (4 screws, M2.5 × 6, with nuts).
8. Plug in the wires (see `docs/build-guide.md`). Lower the roof straight down onto the body, and
   screw it on (4 screws, M2.5 × 8).

The ultrasonic module (build it on the bench):

9. Push the servo down into its opening in `us_base`, with its shaft pointing up and its flange on
   the shelf (2 screws, M2 × 8, with nuts underneath).
10. Trim the arms of the servo's cross-shaped arm to 19 mm from tip to tip. Press it onto the
    shaft, and fix it with the servo's own screw.
11. Drop the slip ring's body into the stub, with its flange on top (3 screws, M3 × 8). Lead its
    fixed-side wires down through the stub and out of the slot at the back of the collar.
12. Press the magnet into the pocket on top of `us_rotor`. Then lower the rotor onto the stub,
    threading the slip ring's turning wires up through its middle.
13. Drop `us_pinion` over the servo's arm, and turn it a little until its teeth mesh with the rotor's.
14. Put 1 to 5 M3 nuts in each of the four wells in the head's counterweight, and drive the four
    M3 × 20 bolts up through them from below. Then lower `us_head` over the rotor until its two
    fingers click into the groove. The slot in the head fits over the key on the rotor.
15. Drop the HC-SR04 into the head from the top, transducers facing outward, until the two snaps
    click over its top corners. Connect it to the slip ring's turning wires.
16. Screw the AS5600 under the gantry's arm, chip facing down (2 screws, M3 × 8).
17. Screw the gantry onto its post (2 screws, M3 × 16).
18. Slide the 12 female jumper housings into the module's socket from its rear end. Tie the wires
    to the loops on top with cable ties.

The LiDAR module (build it on the bench):

19. Press three M2.5 nuts into the pockets in the top of `lidar_base`. Stand the LD19 on them, with
    its forward mark pointing ahead (3 screws, M2.5 × 6).
20. Fill the weight wells (see below) and press on `lidar_lid`.
21. Slide the 12 female jumper housings into the socket from its rear end, and tie the wires to
    the loops.

Turn the ultrasonic head by hand. It should spin freely, and the gears should not bind. If it
spins unevenly once the wires are fitted, move nuts between the counterweight's wells.

## Swapping sensors

Both modules use the same mount, and need no tools.

- **To fit a module,** hold it over the body and lower it straight down, so the two pins go into
  their holes. Press down until both clips click: one at the front, and one beside the wiring
  dock. The wiring plugs itself in as the module goes down.
- **To take it off,** push the tops of both clips forward, and lift the module straight up.

The two pins and clips put a module in exactly the same place every time.

The two modules must weigh the same. The LiDAR module is lighter, so fill its weight wells with
spare nuts from the screw kit. Start with 50 M3 nuts and 40 M2.5 nuts (about 26 g; the wells hold
up to 52 g). Then add or remove nuts until the whole robot weighs the same within 10 g with either
module on.

## Parts that block the view

Each spinning sensor sees a little of its own mount once per turn:

- **Ultrasonic:** the neck of the angle-sensor gantry. `verify_fit.py` fires a pretend beam from the HC-SR04's
  path through the finished parts and measures the shadow: **2.92° to each side**, straight behind the robot.
  It checks that `params.SONAR_BLIND_HALF_DEG`, `sim/domain_randomization.py` and `src/robot/sensors.py` all use
  that number.
- **LiDAR:** the place where the LD19's cable leaves it. In the simulation this is a small blind slice, set to a
  random value between 0° and 3° each run.

The simulation and the robot ignore readings inside the same slice, by the same rule.

## What verify_fit checks

- Every part is one solid piece with no holes in its surface, sits flat on the print bed, and fits a 250 mm printer.
  The test piece is no bigger than two bank cards.
- The design's reference points and the kit's sizes match `params.py`, and the plate's outline in `params.py`
  matches the plate model.
- No two parts overlap in either build, and nothing reaches past the edge of the clear plate. The head and the
  small gear clear everything through a full turn.
- The LD19's window sits at 101 mm, and nothing else reaches the sensors' level except the angle-sensor gantry.
- The ultrasonic blind slice, measured on the real parts, matches the number the simulation uses.
- The simulation's collision outline (`src/robot/footprint.py`) covers every printed part at its own height. Each
  part's box matches its measured size, and the outline matches `params.OUTLINE`.
- The two builds can be brought to the same weight, and the caster stays on the floor at the simulation's hardest
  start. (The weights of the bought parts are estimates. Weigh the real ones.)

## Material

Use PLA, with 0.2 mm layers, at least 3 outer walls, and at least 25% infill. The printer needs to fit
250 × 250 × 250 mm. The largest robot part is the body, at 202 × 96 mm.

## Course cones

The 14 course cones are printed from `hardware/stl/cone.stl`. `hardware/build_stl.py` makes that file from the
`cone()` part in `hardware/cad/sensorbot.scad`. The cones are props for the course, not robot parts, so
`verify_fit.py` does not check them for collisions. They do get the same checks as every printed part (one solid
piece, fits the print bed), and the check also compares their size with `hardware/params.py`.

### Size

The course layout is in [`docs/procedure.md`](../docs/procedure.md#the-course).

- **101.6 mm (4 in) across at the base, 30 mm across at the open top, 228.6 mm (9 in) tall.**
- All 14 are identical and one colour.
- A plain slope, with no flange wider than the base.

The slope matters. The simulation models each cone as exactly this shape, so the sensors see the cone's width at their
own height (about 70 mm at 101 mm). `hardware/verify_fit.py` checks that the simulation's slope matches `params.py`. If you
change any cone size, change it in `sensorbot.scad` and in `params.py`, redraw the course map
(`python sim/render_course_map.py --hero --out docs/figures/course_map.png`), and run the simulation again.

### Printing

- Each cone is a hollow shell with 0.6 mm walls and six ribs inside. The outside stays a clean slope. Print with **0% infill**.
- It has a solid 0.6 mm floor, and is open at the top.
- Each cone uses about 45 g of PLA (`hardware/FIT_REPORT.md` lists the calculated weight).
- After printing, add weight to each cone (washers or sand in the hollow inside) so it does not tip over. Use the same
  amount in every cone.

```powershell
python hardware/build_stl.py    # writes hardware/stl/cone.stl together with the other parts
```
