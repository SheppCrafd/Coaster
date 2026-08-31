# Fit verification report

**25/25 checks passed** (ALL PASS)

| ok | check | detail |
|:--:|---|---|
| PASS | [deck] watertight solid | watertight=True volume=71.1 cm^3 |
| PASS | [lidar_mast] watertight solid | watertight=True volume=33.3 cm^3 |
| PASS | [servo_cradle] watertight solid | watertight=True volume=14.5 cm^3 |
| PASS | [ultrasonic_head] watertight solid | watertight=True volume=7.0 cm^3 |
| PASS | [battery_clip] watertight solid | watertight=True volume=19.0 cm^3 |
| PASS | [deck] fits 180x180x180 bed | bbox sorted 18.0 x 100.0 x 165.0 mm |
| PASS | [lidar_mast] fits 180x180x180 bed | bbox sorted 22.0 x 47.9 x 58.8 mm |
| PASS | [servo_cradle] fits 180x180x180 bed | bbox sorted 20.0 x 40.0 x 50.0 mm |
| PASS | [ultrasonic_head] fits 180x180x180 bed | bbox sorted 18.0 x 27.0 x 54.0 mm |
| PASS | [battery_clip] fits 180x180x180 bed | bbox sorted 15.6 x 46.0 x 84.0 mm |
| PASS | LiDAR scan plane at 95 mm (+-3) | 95.0 mm  (deck 49.0 + mast 22.0 + 24.0 base->window) |
| PASS | HC-SR04 acoustic axis at 95 mm (+-3) | 95.0 mm  (horn top 81.0 + head rise 14.0) |
| PASS | both sensors within 3 mm of each other | LiDAR 95.0 vs ultrasonic 95.0 mm |
| PASS | ultrasonic_head encloses the transducers | head z-max 27.0 mm local |
| PASS | 'Pi 4' stays clear of the scan plane | top at 78.5 mm -> 16.5 mm below the 95 mm beam |
| PASS | 'L298N (under chassis)' stays clear of the scan plane | top at 43.0 mm -> 52.0 mm below the 95 mm beam |
| PASS | 'ballast tray' stays clear of the scan plane | top at 63.0 mm -> 32.0 mm below the 95 mm beam |
| PASS | 'servo_cradle' stays clear of the scan plane | top at 69.0 mm -> 26.0 mm below the 95 mm beam |
| PASS | [LiDAR config] independent parts have >=0.4 mm air | clear |
| PASS | [ultrasonic config] independent parts have >=0.4 mm air | clear |
| PASS | servo_cradle pocket + flange-screw geometry fits the SG90 | pocket 23.4x12.8 mm for a 22.8x12.2 mm body; cradle height 20.0 mm |
| PASS | 'lidar_mast' footprint is within the deck outline | X [31, 79]  Y [-29, 29]  vs deck +-82 x +-50 |
| PASS | 'Pi 4' footprint is within the deck outline | X [-58, -2]  Y [-42, 42]  vs deck +-82 x +-50 |
| PASS | 'ballast tray' footprint is within the deck outline | X [-82, -58]  Y [-39, 39]  vs deck +-82 x +-50 |
| PASS | ultrasonic head clears everything through +-90 deg sweep | min gap to Pi top: 2.5 mm |

## Key assembled heights (mm above the floor)

- deck top surface: 49.0
- LiDAR module base: 71.0
- **LiDAR scan plane: 95.0**
- **HC-SR04 acoustic axis: 95.0**
- tallest electronics (L298N): 43.0  (52.0 mm below the beam)

## Print orientations

| part | orient | supports | ~mass PLA @ 20% |
|---|---|---|---|
| deck | as modelled (flat) | none | ~60 g |
| lidar_mast | as modelled (base down) | none | ~28 g |
| servo_cradle | as modelled (base down) | none | ~14 g |
| ultrasonic_head | horn pad down | none (bores bridge < 16 mm) | ~8 g |
| battery_clip | as modelled (channel opening up) | none | ~18 g |

_All dimensions trace to `hardware/params.py`. Values marked (MEASURE) there must be confirmed on your chassis before the final print._