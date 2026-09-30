# Printed parts

Eight printed parts mount the sensors and electronics on a 2WD chassis kit with a
front caster; two more (`cone`, `wall_corner_bracket`) are for the course. Every
dimension comes from one parameter file, and a verification script checks fit,
clearances, sensor heights, filament use, and that the simulator's geometry
matches.

```
params.py        every dimension, in one place. Values marked (MEASURE) depend on
                 the parts you have; confirm them before the final print.
generate.py      python hardware/generate.py   -> hardware/stl/*.stl
verify_fit.py    python hardware/verify_fit.py -> hardware/FIT_REPORT.md
stl/             the generated parts (never edited by hand)
FIT_REPORT.md    the latest verification result
```

## Workflow

```bash
pip install trimesh manifold3d numpy-stl
python hardware/generate.py
python hardware/verify_fit.py        # every check must pass
```

Once the chassis and LiDAR arrive, measure the (MEASURE) values in `params.py`
(`BUILD.md` §3.4 lists them), regenerate, and re-verify before printing.

## Parts

| Part | Purpose | Printing |
|---|---|---|
| `deck` | Main plate. Attaches to the chassis with M3 screws through four slots, so it fits any hole pattern. Carries the Pi on printed bosses, the shared dovetail sensor mount, and a rear ballast tray for matching the two builds' mass. | Flat, no supports |
| `lidar_mast` | Raises the LD19 so its scan plane is at 95 mm. Three M2.5 holes on the LD19's pattern (46.8 × 31.92 mm) and a rear cable slot. Slides onto the dovetail mount. | Base down, no supports |
| `sonar_turret_base` | Holds the continuous-rotation servo shaft-up on the dovetail mount. Its lid seats the slip ring's stator and supports the rotor; two rear bosses take the encoder post. | Base down, no supports |
| `sonar_turret_rotor` | Spins on the servo. An arm carries the HC-SR04 with its acoustic axis at 95 mm; a pocket in the crown holds the encoder magnet. A solid counterweight balances the arm, and a ring on its underside rides on the base's lid so the servo spline does not carry the rotor's weight. The sensor head is open on top; see the cap. | Hub down, no supports |
| `sonar_rotor_cap` | The top half of the sensor head, split at the transducer bores' centreline so the HC-SR04 and its wires can be laid in. Located by two pegs; glued or screwed. | As modelled, no supports |
| `sonar_encoder_post` | A thin pillar behind the rotor's swept circle with an arm that holds the AS5600 face-down about 1.5 mm above the magnet. The pillar is 13 mm deep radially for stiffness but 4 mm wide tangentially, so its acoustic shadow is small (see below). | **The one part that needs supports:** tree supports under the arm only. A support rib would widen the shadow. PETG recommended. |
| `battery_clip` | Cradle for the 2 × 18650 holder under the chassis, lashed on with two zip ties, keeping weight low. | Channel up, no supports |
| `imu_bracket` | Holds the MPU-6050 flat and rigid within 40 mm of the turn centre: a rim sized to the board, open on one side for the header, two M2.5 screws through a solid base, two M3 tabs to the deck. | Flat, no supports |
| `cone` × 14 | Course cone: a hollow frustum, 101.6 mm at the base, 30 mm at the top, 228.6 mm tall (`cones/README.md`). | Base down, no supports |
| `wall_corner_bracket` × 4 | Holds the paper arena wall through each 90° corner between two nested L-shaped walls with a paper-width gap; taped to the floor. | Corner down, no supports |

The L298N mounts under the chassis on its own four M3 holes; it needs no printed
part.

## Sensor self-occlusion

Each spinning sensor sees a little of its own mount once per revolution:

- **Ultrasonic:** the encoder post. `verify_fit.py` casts the HC-SR04's beam from
  its orbit at the post's mesh and measures the shadow: **3.75° half-angle**,
  directly behind the robot. It checks that `params.SONAR_BLIND_HALF_DEG`,
  `sim/domain_randomization.py`, and `src/robot/sensors.py` all use that value.
- **LiDAR:** the LD19's cable exit, a small slice randomised between 0 and 3° in
  the simulator.

The simulator and the robot discard returns inside the same slice by the same
rule.

## Swapping sensors

`lidar_mast` and `sonar_turret_base` share one mount: a trapezoidal dovetail rail
on the deck (10 mm wide at the base narrowing to 6 mm, 3 mm tall) and a matching
socket in each module's base (0.4 mm oversize per side). The module slides on
from the side and is held by **one M3 self-tapping screw** into the rail.

To change sensors: remove the screw, slide the module off, slide the other one
on, refit the screw, re-check the robot's mass, and re-measure the sensor
height. Nothing else on the robot changes. The rail and both sockets share the
`DOVETAIL_*` values in `params.py`, so change them together.

## Design conventions

Outer vertical edges are filleted (`CORNER_R`), top edges chamfered (`CHAMFER`),
and seated components sit in a shallow bezel (`BEZEL_DEPTH`); inside corners are
not filleted, since they misprint on the second layer. Bodies are shelled or
coffered to a per-part volume budget (`VOLUME_BUDGET_CM3`) that `verify_fit.py`
enforces. `_overhang_check.py` flags any downward face steeper than 45° from
vertical, and `_render_check.py` renders the assembly in both configurations to
`hardware/_renders/` for a visual check.

## Material

PLA or PETG, 0.2 mm layers, at least 3 perimeters, at least 25% infill: about
125 g of filament for the robot parts, plus about 660 g for the 14 cones
(`FIT_REPORT.md` has the per-part figures). Use PETG for `sonar_encoder_post` and
if the robot will sit somewhere warm. Build volume 250 × 250 × 250 mm; the
largest robot part, the deck, is 185 × 100 mm.
