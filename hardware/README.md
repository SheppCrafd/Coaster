# Printed parts

Fifteen 3D-printed parts hold the sensors and electronics on a 2-wheel chassis kit with a
front caster wheel. Seven go on the chassis, six make up the ultrasonic module, and two make
up the LiDAR module. Three more things are printed as well: a test piece for your printer
and the course props (`cone` and `wall_corner`). Everything is printed in PLA plastic.

```
cad/sensorbot.scad   The design file for every part. A number marked MEASURE depends on the kit
                     and parts you have. Measure it and type it in before you print.
build_stl.py         Run it as python hardware/build_stl.py. It makes stl/*.stl and robot_assembled.glb.
verify_fit.py        Run it as python hardware/verify_fit.py. It writes FIT_REPORT.md.
params.py            The sizes the simulation and the exports use. verify_fit.py checks them against the design.
stl/                 The finished printable parts, already turned the way they print. Do not edit by hand.
robot_assembled.glb  Every printed part in its place (in metres, with +Z up). Opens in any 3D viewer.
FIT_REPORT.md        The result of the latest check.
```

## How to make the parts

Run these on your laptop, in the top folder, with `(.venv-rl)` showing. If you have not
installed the packages and OpenSCAD yet, do step 0.2 in `BUILD.md` first.
```powershell
# OpenSCAD 2025 or later must be on the PATH, or give its full path:
# $env:OPENSCAD = "C:\path\to\openscad.exe"
pip install trimesh manifold3d shapely
python hardware/build_stl.py --plate-top 49.0
python hardware/verify_fit.py        # every check must say PASS
```

**Measure before you print.** Printing a part that does not fit wastes hours and plastic.
Measure these first, then type them in as described.

1. **The height of the chassis kit's clear plate.** Measure from the floor to the top of the
   plate, in millimetres. This is the number after `--plate-top` (use your number in place of
   `49.0`). The design accepts 40 to 52 mm. Only the spacer `turret_shim` (and whatever sits on
   the deck) changes with it. The sensors stay at 98 mm. If your plate is higher than 52 mm,
   cut a notch in the plate under the servo instead of changing the parts.
2. **Every other `MEASURE` number** in `sensorbot.scad`. `BUILD.md` step 3.4 lists them. Change
   each one in `sensorbot.scad` and in `params.py`, run `build_stl.py` again, and run
   `verify_fit.py` again. Print only when every check says PASS.

## The parts

| Part | What it does |
|---|---|
| **Chassis** | |
| `deck` | The main plate that sits on the kit's clear plate. It carries the Pi, the motor driver (L298N), the turn sensor (flat, under the Pi, on the robot's centre line), the socket for the sensor wiring, and the clip for the battery holder's on/off switch. The deck is only as wide as the clear plate between the tyres. Behind the tyres it widens into a shelf that carries the power bank, on ribs, inside a low wall. Cable ties go over the bank and through slots in the shelf. M3 screws clamp the deck, the plate and the battery cage together, into nuts held in slots. |
| `turret_shim` | A spacer between the deck and the rail. It is the only part whose height follows `--plate-top`. It is pinned to both. |
| `turret_rail` | The fixed half of the sensor mount. It is a sliding joint (a "dovetail") with a spring strip, a stop, and a snap latch that holds the module in place. |
| `harness_plug` | A plug on the end of the module's wires. It fits the socket on the deck one way round only. |
| `ballast_tray` and `ballast_lid` | A closed box under the front of the clear plate, between the motors and the caster. You fill it with loose nuts and bolts to balance the robot. The lid is on the underside, held by two screws, so you can add or remove weight without taking anything else apart. |
| `battery_cage` | Under the back of the clear plate, behind the motors. It holds the holder for two 18650 cells. The holder slides in from the rear. A strap across the open rear keeps it in. |
| **Ultrasonic module** | |
| `us_base` | The module's base plate. It has the matching half of the sliding joint, the towers for the servo, and the collar that the rotor turns on. |
| `us_rotor` | The turning part. It spins on the collar, driven by the small gear, and carries the spinning end of the slip ring and the magnet. |
| `us_head_carrier` | Holds the HC-SR04, with its two sound transducers (the round "eyes") 95 mm and 42 mm from the spin axis. |
| `us_counterweight` | Balances the head. You adjust it with M3 nuts. |
| `us_pinion` | A 28-tooth gear on the servo's arm. It drives the rotor's 34 teeth. |
| `us_gantry` | Holds the AS5600 angle sensor over the magnet. Its narrow neck is the only part in the ultrasonic sensor's view (see "Parts that block the view"). |
| **LiDAR module** | |
| `lidar_base` | The module's base plate. It has the matching half of the sliding joint and a pedestal that puts the LD19's window at 98 mm. Behind it is a box for weights. |
| `lidar_ballast_lid` | A press-fit lid for the weight box. |
| **Other** | |
| `tol_coupon` | **Print two of these first.** It is a small test piece with a sliding joint, a nut pocket, small screw holes, and a press-fit peg. It shows you whether your printer's accuracy matches the design (the `T_*` numbers in `sensorbot.scad`) before you print the rest. |
| `cone` × 14 | The course cones (see "Course cones" below). |
| `wall_corner` × 4 | Holds the paper wall at each corner. It is taped to the floor. |

Every part prints in the position it is saved in, without supports.

![The printed parts in place, ultrasonic and LiDAR builds](../docs/robot_assembly.png)

`FIT_REPORT.md` lists each part's size, volume and weight.

## Screws

Every screw is a Phillips pan-head screw from the M2, M2.5 and M3 screw kit in the parts list
(row 17). A Phillips #1 screwdriver fits all of them. In the design file, `sensorbot.scad`
lists each screw (the `FASTENERS` entries) with its position, its direction, and the parts it
goes through. It also checks that every screw is in the kit and long enough.

| Screw | How many | Where |
|---|--:|---|
| M3 × 8 | 12 | turn sensor (2), motor driver (4), AS5600 (2), HC-SR04 carrier to rotor (2), ballast lid (2) |
| M3 × 12 | 9 | battery cage (4), through the deck and the clear plate; shim and rail (3); gantry (2) |
| M3 × 16 | 6 | ballast tray, through the deck and the clear plate (2); carrier top (2); counterweight (2) |
| M3 × 20 | 4 | the counterweight's adjusting bolts |
| M2.5 × 8 | 4 | Pi (4) |
| M2.5 × 12 | 3 | LD19 (3) |
| M2 × 8 | 2 | servo flange |
| M2 × 6 | 2 | slip-ring flange |
| M2 × 4 | 1 | servo arm (the screw that comes with the servo) |

You also need 11 M3 nuts: 9 sit in slots, and 2 go on the motor-driver screws under the deck. You need more nuts as weights in the LiDAR module.

**Holes in the clear plate.** Eleven M3 screws pass through the kit's clear plate. Each goes
through a 3.4 mm hole. The table gives the positions in millimetres, measured from the middle of
the rear axle, with +X pointing forward and +Y pointing left. Mark each position by pushing a pen
through the printed part, and drill any hole the kit plate does not already have:

- battery cage: (−66, ±43.8) and (−38, ±43.8)
- ballast tray: (72.5, ±40)
- turret: (56.5, 15), (109, −18) and (109, 16)
- motor driver: (78.75, 31.75) and (116.25, 31.75). The other two screw holes of the motor driver are past the edge of the plate, so they need no hole in it.

## Building order

The order matters. Some screws are hidden by parts that go on later.

1. Press M3 nuts into the slots under the deck (for the turret screws and the two inner motor-driver
   screws), and into the battery cage.
2. Put the deck on the clear plate, with the battery cage underneath. Screw them together with
   the four battery-cage screws. Fit the two screws nearest the Pi before the Pi. Then fit the ballast tray
   with its two M3 × 16 screws (it hangs under the front of the plate). Fill it with nuts and bolts later, during the balance check.
3. Screw the GY-521 turn sensor flat onto its pads, chip up (2 screws, M3 × 8, which cut their own thread).
4. Mount the Pi (4 screws, M2.5 × 8).
5. Leave the motor driver for step 15. The harness plug (step 14) has to be pushed on first, because it moves through the space where the driver sits.
6. Fit the shim and the rail (3 screws, M3 × 16). Do this before you fit either sensor module.

The ultrasonic module (build it on the bench):

7. Put the servo in its pocket (2 screws, M2 × 8).
8. Fit the arm on the servo's splined shaft with the servo's own screw. Leave the small gear off for now: it goes on in step 10, after the rotor.
9. Screw the slip ring onto the collar's rounded stub (2 screws, M2 × 6).
10. The rotor: screw the head carrier to the rotor (2 screws, M3 × 8) before you drop in the HC-SR04.
    Then fit the carrier top (2 screws, M3 × 16). Fit the counterweight through its slot (2 screws,
    M3 × 16). Drop 1 to 5 M3 nuts into each small well, and drive the four M3 × 20 bolts up from below
    through them. Then press the rotor onto the stub, with its boss in the slip ring's socket. Last, turn the head so that
    it points to the side (about 90 degrees, to the robot's left or right), drop the small gear over the arm, and turn the gear
    a little until its teeth mesh with the rotor's. The head's flange blocks the gear if it goes on earlier.
11. Fit the AS5600 onto the gantry from below (2 screws, M3 × 8).
12. Fit the gantry onto the base from below (2 screws, M3 × 12).

The LiDAR module (build it on the bench): fill the weight box (see below), press on its lid, and screw the
LD19 to its pedestal (3 screws, M2.5 × 12).

13. Slide the module onto the rail (see "Swapping sensors").
14. Push the harness plug onto its socket.
15. Mount the motor driver (4 screws, M3 × 8).

## Swapping sensors

Both modules use the same tool-free mount: a sliding joint along Y on `turret_rail`, and a matching
socket in each module's base. **To fit a module,** slide it onto the rail from the robot's right-hand
side (the −Y side) until it reaches the stop and the latch clicks. Then plug its wires into the socket.
**To take it off,** unplug the wires, press the tip of the latch (the ribbed end sticking out past the
right-hand edge of the rail), and slide the module off. A spring strip on the rail takes up any slack, so a
module sits in exactly the same place every time.

The two modules must weigh the same. The LiDAR module is lighter. So fill its weight box with spare nuts
from the screw kit. Start with 60 M3 nuts and 40 M2.5 nuts (about 30 g; the box holds up to 55 g). Then add
or remove nuts until the whole robot weighs the same within 10 g with either module on.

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
- The design's reference points and kit sizes match `params.py`.
- No two parts overlap in either build (except the spring strip on the joint and the press-fit ribs on the weight-box
  lid, which are meant to overlap). The rotor and the small gear clear everything through a full turn.
- The LD19's window sits at 98 mm, and nothing else reaches the sensors' level except the angle-sensor gantry.
- The ultrasonic blind slice, measured on the real parts, matches the number the simulation uses.
- The simulation's collision outline (`src/robot/footprint.py`) covers every printed part at its own height. Each part's
  box matches its measured size, and the outline matches `params.OUTLINE`.

## Material

Use PLA, with 0.2 mm layers, at least 3 outer walls, and at least 25% infill. The printer needs to fit
250 × 250 × 250 mm. The largest robot part is the deck, at 233 × 184 mm (a Bambu Lab P1S has 256 × 256 mm).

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
own height (about 71 mm at 98 mm). `hardware/verify_fit.py` checks that the simulation's slope matches `params.py`. If you
change any cone size, change it in `sensorbot.scad` and in `params.py`, redraw the course map
(`python sim/render_course_map.py --hero --out docs/course_map.png`), and run the simulation again.

### Printing

- Each cone is a hollow shell with 0.6 mm walls and six ribs inside. The outside stays a clean slope. Print with **0% infill**.
- It has a solid 0.6 mm floor, and is open at the top.
- Each cone uses about 45 g of PLA (`hardware/FIT_REPORT.md` lists the calculated weight).
- After printing, add weight to each cone (washers or sand in the hollow inside) so it does not tip over. Use the same
  amount in every cone.

```powershell
python hardware/build_stl.py    # writes hardware/stl/cone.stl together with the other parts
```
