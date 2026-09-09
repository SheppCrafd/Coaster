# Fit verification report

**37/37 checks passed** (ALL PASS)

| ok | check | detail |
|:--:|---|---|
| PASS | [deck] watertight solid | watertight=True volume=71.1 cm^3 |
| PASS | [lidar_mast] watertight solid | watertight=True volume=33.3 cm^3 |
| PASS | [sonar_turret_base] watertight solid | watertight=True volume=28.1 cm^3 |
| PASS | [sonar_turret_rotor] watertight solid | watertight=True volume=20.7 cm^3 |
| PASS | [sonar_encoder_gantry] watertight solid | watertight=True volume=48.0 cm^3 |
| PASS | [battery_clip] watertight solid | watertight=True volume=19.0 cm^3 |
| PASS | [imu_bracket] watertight solid | watertight=True volume=2.3 cm^3 |
| PASS | [deck] fits 180x180x180 bed | bbox sorted 18.0 x 100.0 x 165.0 mm |
| PASS | [lidar_mast] fits 180x180x180 bed | bbox sorted 22.0 x 47.9 x 58.8 mm |
| PASS | [sonar_turret_base] fits 180x180x180 bed | bbox sorted 23.0 x 40.0 x 89.7 mm |
| PASS | [sonar_turret_rotor] fits 180x180x180 bed | bbox sorted 27.0 x 54.0 x 61.0 mm |
| PASS | [sonar_encoder_gantry] fits 180x180x180 bed | bbox sorted 26.0 x 69.5 x 84.0 mm |
| PASS | [battery_clip] fits 180x180x180 bed | bbox sorted 15.6 x 46.0 x 84.0 mm |
| PASS | [imu_bracket] fits 180x180x180 bed | bbox sorted 6.0 x 21.6 x 27.2 mm |
| PASS | LiDAR scan plane at 95 mm (+-3) | 95.0 mm  (deck 49.0 + mast 22.0 + 24.0 base->window) |
| PASS | HC-SR04 acoustic axis at 95 mm (+-3) | 95.0 mm  (rotor hub 81.0 + arm rise 14.0) |
| PASS | both sensors within 3 mm of each other | LiDAR 95.0 vs ultrasonic 95.0 mm |
| PASS | sonar_turret_rotor arm reaches the sensor plane | rotor z-max 27.0 mm local |
| PASS | AS5600 magnet gap in the 0.5-4 mm window (TUNE GANTRY_Z to your board) | nominal gap 2.5 mm |
| PASS | 'Pi 3A+' stays clear of the scan plane | top at 74.5 mm -> 20.5 mm below the 95 mm beam |
| PASS | 'L298N (under chassis)' stays clear of the scan plane | top at 43.0 mm -> 52.0 mm below the 95 mm beam |
| PASS | 'ballast tray' stays clear of the scan plane | top at 63.0 mm -> 32.0 mm below the 95 mm beam |
| PASS | 'sonar_turret_base' stays clear of the scan plane | top at 72.0 mm -> 23.0 mm below the 95 mm beam |
| PASS | 'imu_bracket' stays clear of the scan plane | top at 55.0 mm -> 40.0 mm below the 95 mm beam |
| PASS | MPU-6050 within 40 mm of the rotation centre | IMU at r=32 mm from the z-axis |
| PASS | imu_bracket has >=0.4 mm air to the Pi | IMU X[-4,24] Y[-41,-19] vs Pi X[-58,-2] Y[-32,32] |
| PASS | encoder-gantry leg is outside the rotor's swept circle | leg at r=60 mm, swept circle r=55 mm |
| PASS | encoder-gantry arm clears the spinning HC-SR04 vertically | arm underside 110.5 mm vs head top 106.0 mm -> 4.5 mm |
| PASS | [LiDAR config] independent parts have >=0.4 mm air | clear |
| PASS | [ultrasonic config] independent parts have >=0.4 mm air | clear |
| PASS | sonar_turret_base pocket + flange geometry fits the CR servo | pocket 23.4x12.8 mm; base height 23.0 mm |
| PASS | 'lidar_mast' footprint is within the deck outline | X [31, 79]  Y [-29, 29]  vs deck +-82 x +-50 |
| PASS | 'Pi 3A+' footprint is within the deck outline | X [-58, -2]  Y [-32, 32]  vs deck +-82 x +-50 |
| PASS | 'ballast tray' footprint is within the deck outline | X [-82, -58]  Y [-39, 39]  vs deck +-82 x +-50 |
| PASS | 'sonar_turret_base' footprint is within the deck outline | X [-11, 79]  Y [-20, 20]  vs deck +-82 x +-50 |
| PASS | 'sonar_encoder_gantry' footprint is within the deck outline | X [-13, 71]  Y [-13, 13]  vs deck +-82 x +-50 |
| PASS | 'imu_bracket' footprint is within the deck outline | X [-4, 24]  Y [-41, -19]  vs deck +-82 x +-50 |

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
| sonar_turret_base | as modelled (base down) | none | ~22 g |
| sonar_turret_rotor | hub down | none (bores bridge < 16 mm) | ~20 g |
| sonar_encoder_gantry | lying on its back (arch opening up) | none | ~30 g |
| battery_clip | as modelled (channel opening up) | none | ~18 g |

_All dimensions trace to `hardware/params.py`. Values marked (MEASURE) there must be confirmed on your chassis before the final print._