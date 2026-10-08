# Printed parts

Fifteen printed parts mount the sensors and electronics on a 2WD chassis kit with a
front caster: seven on the chassis, six in the ultrasonic module and two in the LiDAR
module. Three more are a printer test coupon and the course props (`cone`,
`wall_corner`). Everything is PLA.

```
cad/sensorbot.scad   OpenSCAD source of every part. Values marked MEASURE depend on
                     the kit and parts you have; confirm them before the final print.
build_stl.py         python hardware/build_stl.py   -> stl/*.stl, robot_assembled.glb
verify_fit.py        python hardware/verify_fit.py  -> FIT_REPORT.md
params.py            the dimensions the simulator and exports use, checked against the CAD
stl/                 the rendered parts, in print orientation (never edited by hand)
robot_assembled.glb  every printed part in its assembled position (metres, +Z up)
FIT_REPORT.md        the latest verification result
```

## Workflow

```bash
# OpenSCAD 2025 or later on the PATH, or set OPENSCAD to its full path
# (PowerShell: $env:OPENSCAD = "C:\Program Files\OpenSCAD\openscad.exe")
pip install trimesh manifold3d shapely
python hardware/build_stl.py --plate-top 45.0
python hardware/verify_fit.py        # every check must pass
```

**Measure the plate height first.** `--plate-top` is the height from the floor to the
top face of the chassis kit's acrylic plate. The CAD accepts 40 to 52 mm; only the
turret shim (and what sits on the deck) changes with it, and the sensors stay at
95 mm. If your plate is above 52 mm, notch the acrylic under the servo rather than
changing the parts. Measure the other MEASURE values in `sensorbot.scad` too
(`BUILD.md` §3.4 lists them), change them there and in `params.py`, rebuild, and
re-verify before printing.

## Parts

| Part | Purpose |
|---|---|
| **Chassis** | |
| `deck` | Main plate on the kit's acrylic. Carries the Pi 4, the L298N, the IMU (flat, under the Pi, on the robot's centreline), the harness dock and the clip for the battery holder's inline switch. Countersunk M3 screws clamp deck, acrylic, belly frame and cradle together into captive nuts. |
| `turret_shim` | Spacer between the deck and the rail; the only part whose height follows `--plate-top`. Pinned to both. |
| `turret_rail` | The fixed half of the sensor mount: a male dovetail with a preload strip, a hard stop, and a snap latch that holds the module. |
| `harness_plug` | Keyed plug on the module's wiring pigtail; mates with the dock on the deck one way only. |
| `belly_frame` | Under the acrylic: holds the battery tray in grooves and the front of the electronics. |
| `battery_tray` | Holds the 2 × 18650 holder; slides out of the belly frame for charging and clicks home. |
| `bank_cradle` | Under the front of the acrylic: holds the USB-C power bank for the Pi. The bank slides out sideways over two lips. |
| **Ultrasonic module** | |
| `us_base` | Module plate with the female dovetail, the servo towers and the bearing collar. |
| `us_rotor` | Spins on the collar's journal, driven by the pinion; carries the slip ring's rotating end and the encoder magnet. |
| `us_head_carrier` | Holds the HC-SR04, transducers at 95 mm and 40 mm from the spin axis. |
| `us_counterweight` | Balances the head; trimmed with M3 nuts. |
| `us_pinion` | 28-tooth gear on the FS90R servo horn, driving the rotor's 34 teeth. |
| `us_gantry` | Holds the AS5600 encoder over the magnet. Its neck is the only thing in the ultrasonic's view (see below). |
| **LiDAR module** | |
| `lidar_base` | Module plate with the female dovetail and the pedestal that puts the LD19's window at 95 mm; a ballast box behind it. |
| `lidar_ballast_lid` | Press-fit lid over the ballast box. |
| **Other** | |
| `tol_coupon` | **Print two first.** A dovetail slice, a nut pocket, pilot holes and a press-fit peg: check your printer against the tolerance parameters (`T_*` in `sensorbot.scad`) before printing the rest. |
| `cone` × 14 | Course cone (see "Course cones" below). |
| `wall_corner` × 4 | Holds the paper arena wall at each corner; taped to the floor. |

Every part prints in the orientation it is exported in, without supports.

![The printed parts in place, ultrasonic and LiDAR builds](../docs/robot_assembly.png)
`FIT_REPORT.md` lists each part's size, volume and solid mass.

## Screws

Every screw is a Phillips pan head from the M2 / M2.5 / M3 kit on the bill of
materials (row 17); a Phillips #1 driver reaches every one. The ids are the
`FASTENERS` entries in `sensorbot.scad`, where each one's position, direction and the
parts it passes through are listed; `sensorbot.scad` asserts that every screw is in
the kit and has enough thread.

| Screw | Count | Where |
|---|--:|---|
| M3 × 8 | 10 | IMU (2), L298N (4), AS5600 (2), HC-SR04 carrier to rotor (2) |
| M3 × 12 | 10 | belly frame (4) and cradle (4) through deck and acrylic; gantry (2) |
| M3 × 16 | 7 | shim and rail (3), carrier top (2), counterweight (2) |
| M3 × 20 | 4 | counterweight trim bolts |
| M2.5 × 8 | 7 | Pi 4 (4), LD19 (3) |
| M2 × 8 | 2 | FS90R servo flange |
| M2 × 6 | 2 | slip-ring flange |
| M2 × 4 | 1 | servo horn (the screw supplied with the servo) |

Nuts: 19 M3 nuts in captive traps, plus the LiDAR ballast.

**Acrylic plate holes.** Fifteen M3 screws pass through the kit's acrylic plate,
each in a 3.4 mm hole at these positions (mm, from the midpoint of the rear axle,
+X forward, +Y left). Mark them through the printed parts and drill any the kit
plate doesn't already have:
belly frame (10, ±28) and (−50, ±28); cradle (36, ±53.8) and (107.6, ±53.8);
turret (56.5, 15), (109, −18) and (109, 16); L298N (50.8, 27.8), (50.8, 65.2),
(88.2, 27.8) and (88.2, 65.2).

## Assembly order

The order matters: several screws are covered by parts that go on later.

1. Press M3 nuts into the traps under the deck (turret and L298N screws), in the
   belly frame and in the cradle.
2. Put the deck on the acrylic with the belly frame and cradle underneath, and
   screw them together: the four belly-frame screws, then the four cradle screws.
   Do the rear-left cradle screw before the harness plug, and the front two
   belly-frame screws before the Pi.
3. Screw the GY-521 (IMU) flat onto its pads, chip up (2 × M3 × 8, self-tapping).
4. Mount the Pi 4 (4 × M2.5 × 8). 5. Mount the L298N (4 × M3 × 8).
6. Fit the shim and rail (3 × M3 × 16), before either sensor module.

Ultrasonic module, on the bench:

7. Servo into its pocket (2 × M2 × 8).
8. Horn onto the spline with the servo's own screw; drop the pinion over the horn.
9. Slip ring onto the collar's journal (2 × M2 × 6).
10. Rotor: screw the head carrier to the rotor (2 × M3 × 8) before the HC-SR04
    drops in, then the carrier top (2 × M3 × 16). Fit the counterweight through its
    slot (2 × M3 × 16). Drop 1 to 5 M3 nuts into each trim well and drive the four
    M3 × 20 trim bolts up from below through them. Then press the rotor onto the
    journal, its boss into the slip ring's socket.
11. AS5600 onto the gantry from below (2 × M3 × 8).
12. Gantry onto the base from below (2 × M3 × 12).

LiDAR module, on the bench: fill the ballast box (see below), press on its lid, and
screw the LD19 to its pedestal (3 × M2.5 × 8).

13. Slide the module onto the rail (below). 14. Push the harness plug onto the dock.

## Swapping sensors

Both modules share one tool-free mount: a dovetail along Y on `turret_rail` and a
matching socket in each module's plate. To fit a module, slide it onto the rail from
the robot's right-hand side (−Y) until it reaches the stop and the latch clicks;
then plug its harness into the dock. To remove it, unplug the harness, press the
latch tip (the ribbed end sticking out past the rail's right edge) and slide the
module off. A preload strip on the rail's flexure takes up the clearance, so the
module seats in the same place every time.

The two modules must weigh the same. The LiDAR module is lighter, so fill its
ballast box with spare nuts from the screw kit: start with 60 M3 nuts and
40 M2.5 nuts (about 30 g; the box holds up to 55 g), then add or remove nuts until
the whole robot matches within 10 g with either module fitted.

## Sensor self-occlusion

Each spinning sensor sees a little of its own mount once per revolution:

- **Ultrasonic:** the encoder gantry's neck. `verify_fit.py` ray-casts the HC-SR04's
  beam from its orbit through the rendered parts and measures the shadow:
  **2.92° half-angle**, directly behind the robot. It checks that
  `params.SONAR_BLIND_HALF_DEG`, `sim/domain_randomization.py` and
  `src/robot/sensors.py` all use that value.
- **LiDAR:** the LD19's cable exit, a small slice randomised between 0 and 3° in the
  simulator.

The simulator and the robot discard returns inside the same slice by the same rule.

## What verify_fit checks

- Every part is one watertight solid, on the bed, and fits a 250 mm printer.
- The CAD's datums and kit dimensions equal `params.py`.
- No two parts interpenetrate in either assembly (except the dovetail preload and the
  ballast lid's crush ribs, which are designed overlaps), and the rotor and pinion
  clear everything through a full turn.
- The LD19 window sits at 95 mm, and nothing else reaches the scan band except the
  encoder gantry.
- The ultrasonic blind slice, ray-cast, equals the value the simulator uses.
- The simulator's collision outline (`src/robot/footprint.py`) covers every printed
  part at its own height, each part's box equals its measured size, and the outline
  equals `params.OUTLINE`.

## Material

PLA, 0.2 mm layers, at least 3 perimeters, at least 25% infill. Build volume
250 × 250 × 250 mm; the largest robot part, the deck, is 213 × 138 mm.

## Course cones

The 14 course cones are printed from `hardware/stl/cone.stl`, which
`hardware/build_stl.py` renders from `cone()` in `hardware/cad/sensorbot.scad`.
They are course props, not robot parts, so `verify_fit.py` doesn't
collision-check them, but they pass the same watertight, single-body and
bed-fit checks as every printed part, and it checks their size against
`hardware/params.py`.

### Specification

The course specification is [`docs/procedure.md`](../docs/procedure.md#the-course).

- **101.6 mm (4 in) across at the base, 30 mm across at the open top,
  228.6 mm (9 in) tall.**
- All 14 identical and one colour.
- A plain taper with no flange wider than the base.

The taper matters: the simulator models each cone as this exact frustum, so the
sensors see the cone's width at their own height (about 72 mm at 95 mm).
`hardware/verify_fit.py` checks that the simulator's taper matches `params.py`.
Changing any cone dimension means changing it in `sensorbot.scad` and
`params.py`, regenerating the course map
(`python sim/render_course_map.py --hero --out docs/course_map.png`), and
re-running the simulator.

### Printing

- A hollow shell with 0.6 mm walls and six internal ribs; the outside stays a
  clean frustum. Print with **0% infill**.
- A solid 0.6 mm floor; open at the top.
- About 45 g of PLA per cone (`hardware/FIT_REPORT.md` lists the modelled mass).
- Ballast each cone after printing (washers or sand in the hollow interior) so it
  doesn't tip, using the same amount in every cone.

```bash
python hardware/build_stl.py    # writes hardware/stl/cone.stl with the other parts
```
