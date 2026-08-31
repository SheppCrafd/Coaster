# hardware/ — printed parts

Five printable parts mount the sensors and electronics on a generic 4WD chassis.
Everything is generated from one parameter file, and a script checks the fit.

```
params.py        every dimension, one place. Values marked (MEASURE) depend on
                 YOUR chassis kit -- confirm them before the final print.
generate.py      python hardware/generate.py   ->  hardware/stl/*.stl
verify_fit.py    python hardware/verify_fit.py ->  hardware/FIT_REPORT.md  (25 checks)
stl/             the parts (regenerated, not hand-edited)
FIT_REPORT.md    latest verification result
```

## Workflow

```bash
pip install trimesh manifold3d numpy-stl
python hardware/generate.py
python hardware/verify_fit.py        # must print "25/25 passed"
```

Then, once you have the physical chassis:

1. Measure `CHASSIS_TOP_Z` (floor to the top of the chassis plate),
   `WHEEL_DIAMETER`, `TRACK_WIDTH`, `WHEELBASE`. Put them in `params.py`.
2. When the LiDAR arrives, measure the height of its optical window centre above
   the module base and set `LIDAR_BASE_TO_SCANPLANE` (datasheet says ~24 mm).
3. Re-run both scripts. If `verify_fit.py` still passes, print.

## The parts

| Part | What it does | Print notes |
|---|---|---|
| `deck` | Main plate. Bolts to the chassis via 4 obround slots (fits any hole pattern) + VHB tape. Carries the Pi (printed standoffs), the shared front sensor mount (4× M3, 30 mm square), and a rear tray you fill with coins/washers to match the two build masses. | Flat, no supports. ~60 g, ~5 h. |
| `lidar_mast` | Raises the LD19 so its scan plane sits at **95 mm**. 3× M2.5 to the LD19 base (46.8 × 31.92 mm pattern, from the datasheet), rear cable slot. Bolts to the front mount. | Base down, no supports. ~28 g. |
| `servo_cradle` | Holds the SG90 (shaft up) on the front mount so the pan axis is on the centreline. Flange screws onto the end ledges; cable notch at the rear. | Base down, no supports. ~14 g. |
| `ultrasonic_head` | Clips to a single-arm SG90 horn, holds the HC-SR04 with its transducer axis at **95 mm**, facing forward. PCB slot + header relief. | Horn pad down; the 16 mm bores bridge fine. ~8 g. |
| `battery_clip` | Under-chassis cradle: the 18650×2 holder drops in and two zip ties lash it to the chassis lower plate (heavy items low, short motor wires). | Channel opening up, no supports. ~18 g. |

The **L298N** motor driver also mounts under the chassis next to the battery — no
printed part needed (its own 37.5 mm hole pattern + M3 into the chassis, or hot
glue).

## Swapping sensors (the experiment's one variable)

`lidar_mast` and `servo_cradle` share the **same 4-bolt front mount**. To change
the experimental condition you undo 4 bolts, swap the module, re-check the robot
mass (coins in the deck tray), and re-measure the sensor height. Nothing else on
the robot changes — that is the whole point.

## Material

PLA or PETG, 0.2 mm layers, ≥3 perimeters, ≥25 % infill. Total ~130 g of
filament (~$3). PETG if the robot will sit in a warm room or sunlight.
Assumed build volume ≥ 180 × 180 mm (the `deck` is 165 × 100 mm).
