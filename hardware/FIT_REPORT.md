# Fit verification report

**74/74 checks passed** (ALL PASS)

| ok | check | detail |
|:--:|---|---|
| PASS | [deck] watertight solid | watertight=True volume=73.4 cm^3 |
| PASS | [lidar_mast] watertight solid | watertight=True volume=35.8 cm^3 |
| PASS | [sonar_turret_base] watertight solid | watertight=True volume=35.9 cm^3 |
| PASS | [sonar_turret_rotor] watertight solid | watertight=True volume=49.7 cm^3 |
| PASS | [sonar_rotor_cap] watertight solid | watertight=True volume=4.0 cm^3 |
| PASS | [sonar_encoder_post] watertight solid | watertight=True volume=23.2 cm^3 |
| PASS | [battery_clip] watertight solid | watertight=True volume=17.6 cm^3 |
| PASS | [imu_bracket] watertight solid | watertight=True volume=2.6 cm^3 |
| PASS | [deck] fits 250x250x250 bed | bbox sorted 18.0 x 100.0 x 185.0 mm |
| PASS | [lidar_mast] fits 250x250x250 bed | bbox sorted 22.0 x 47.9 x 58.8 mm |
| PASS | [sonar_turret_base] fits 250x250x250 bed | bbox sorted 23.0 x 40.0 x 111.9 mm |
| PASS | [sonar_turret_rotor] fits 250x250x250 bed | bbox sorted 35.7 x 54.0 x 100.0 mm |
| PASS | [sonar_rotor_cap] fits 250x250x250 bed | bbox sorted 10.0 x 11.0 x 54.0 mm |
| PASS | [sonar_encoder_post] fits 250x250x250 bed | bbox sorted 24.0 x 84.5 x 96.0 mm |
| PASS | [battery_clip] fits 250x250x250 bed | bbox sorted 15.6 x 46.0 x 84.0 mm |
| PASS | [imu_bracket] fits 250x250x250 bed | bbox sorted 5.4 x 22.4 x 42.0 mm |
| PASS | [deck] volume within the 75 cm^3 budget | 73.4 cm^3 |
| PASS | [lidar_mast] volume within the 36 cm^3 budget | 35.8 cm^3 |
| PASS | [sonar_turret_base] volume within the 37 cm^3 budget | 35.9 cm^3 |
| PASS | [sonar_turret_rotor] volume within the 56 cm^3 budget | 49.7 cm^3 |
| PASS | [sonar_rotor_cap] volume within the 6 cm^3 budget | 4.0 cm^3 |
| PASS | [sonar_encoder_post] volume within the 24 cm^3 budget | 23.2 cm^3 |
| PASS | [battery_clip] volume within the 20 cm^3 budget | 17.6 cm^3 |
| PASS | [imu_bracket] volume within the 3 cm^3 budget | 2.6 cm^3 |
| PASS | [deck] visible edges chamfered | 92 bevel faces |
| PASS | [lidar_mast] visible edges chamfered | 94 bevel faces |
| PASS | [sonar_turret_base] visible edges chamfered | 204 bevel faces |
| PASS | [sonar_turret_rotor] visible edges chamfered | 548 bevel faces |
| PASS | [sonar_rotor_cap] visible edges chamfered | 136 bevel faces |
| PASS | [sonar_encoder_post] visible edges chamfered | 514 bevel faces |
| PASS | [battery_clip] visible edges chamfered | 108 bevel faces |
| PASS | [imu_bracket] visible edges chamfered | 268 bevel faces |
| PASS | LiDAR scan plane at 95 mm (+-3) | 95.0 mm  (deck 49.0 + mast 22.0 + 24.0 base->window) |
| PASS | HC-SR04 acoustic axis at 95 mm (+-3) | 95.0 mm  (rotor hub 81.0 + arm rise 14.0) |
| PASS | both sensors within 3 mm of each other | LiDAR 95.0 vs ultrasonic 95.0 mm |
| PASS | sonar_turret_rotor arm reaches the sensor plane | rotor z-max 35.7 mm local |
| PASS | AS5600 magnet gap in the 0.5-4 mm window (TUNE POST_Z to your board) | nominal gap 2.5 mm |
| PASS | 'Raspberry Pi 4' stays clear of the scan plane | top at 74.5 mm -> 20.5 mm below the 95 mm beam |
| PASS | 'L298N (under chassis)' stays clear of the scan plane | top at 43.0 mm -> 52.0 mm below the 95 mm beam |
| PASS | 'ballast tray' stays clear of the scan plane | top at 63.0 mm -> 32.0 mm below the 95 mm beam |
| PASS | 'sonar_turret_base' stays clear of the scan plane | top at 72.0 mm -> 23.0 mm below the 95 mm beam |
| PASS | 'imu_bracket' stays clear of the scan plane | top at 54.4 mm -> 40.6 mm below the 95 mm beam |
| PASS | MPU-6050 within 40 mm of the rotation centre | IMU at r=28 mm from the z-axis |
| PASS | imu_bracket has >=0.4 mm air to the Pi | IMU X[-21,21] Y[-39,-17] vs Pi X[-32,24] Y[-42,42] |
| PASS | encoder-post pillar is outside the rotor's swept circle | pillar inner face r=74 mm, swept circle r=55 mm |
| PASS | encoder-post arm clears the spinning HC-SR04 vertically | arm underside 110.5 mm vs head top 106.0 mm -> 4.5 mm |
| PASS | [LiDAR config] independent parts have >=0.4 mm air | clear |
| PASS | [ultrasonic config] independent parts have >=0.4 mm air | clear |
| PASS | sonar_turret_base pocket + flange geometry fits the CR servo | pocket 23.4x12.8 mm; base height 23.0 mm |
| PASS | 'lidar_mast' footprint is within the deck outline | X [64, 112]  Y [-29, 29]  vs deck X [-68, 118] x +-50 |
| PASS | 'Raspberry Pi 4' footprint is within the deck outline | X [-32, 24]  Y [-42, 42]  vs deck X [-68, 118] x +-50 |
| PASS | 'ballast tray' footprint is within the deck outline | X [-64, -40]  Y [-39, 39]  vs deck X [-68, 118] x +-50 |
| PASS | 'sonar_turret_base' footprint is within the deck outline | X [-0, 112]  Y [-20, 20]  vs deck X [-68, 118] x +-50 |
| PASS | 'sonar_encoder_post' footprint is within the deck outline | X [-2, 94]  Y [-12, 12]  vs deck X [-68, 118] x +-50 |
| PASS | 'imu_bracket' footprint is within the deck outline | X [-21, 21]  Y [-39, -17]  vs deck X [-68, 118] x +-50 |
| PASS | spinning rotor clears the turret base + encoder post at every angle | max interpenetration 0.0 mm^3 at -1 deg (0-360 by 15) |
| PASS | sonar shadow from the encoder post stays small | CAD shadow half-angle 3.75 deg (transducer at r=40 mm) |
| PASS | SONAR_BLIND_HALF_DEG equals the measured CAD shadow (RTSG) | CAD 3.75 deg vs params 3.75 deg -- sim/rl/world2d.beam_reading nulls +-this |
| PASS | sim/domain_randomization.py SONAR_BLIND_HALF_DEG == params (3.75) | found [3.75] |
| PASS | src/robot/sensors.py SONAR_BLIND_HALF_DEG == params (3.75) | found [3.75] |
| PASS | footprint.DECK == params | footprint (0.025, 0.0, 0.0925, 0.05) vs params (0.025, 0.0, 0.0925, 0.05) |
| PASS | footprint.WHEEL_LEFT == params | footprint (0.0, 0.075, 0.033, 0.013) vs params (0.0, 0.075, 0.033, 0.013) |
| PASS | footprint.WHEEL_RIGHT == params | footprint (0.0, -0.075, 0.033, 0.013) vs params (0.0, -0.075, 0.033, 0.013) |
| PASS | footprint.CASTER == params | footprint (0.13, 0.0, 0.006, 0.006) vs params (0.13, 0.0, 0.006, 0.006) |
| PASS | footprint sonar spin axis == FRONT_MOUNT_CENTER_X | 0.088 m vs 88.0 mm |
| PASS | footprint sonar swept radius covers SONAR_SWEPT_R | 0.0551 m vs 55.1 mm |
| PASS | footprint.DECK_Z0 == params | 0.041 m vs 0.0410 m |
| PASS | footprint.WHEEL_RADIUS == params | 0.033 m vs 0.0330 m |
| PASS | footprint.SONAR_HEAD_Z0 == params | 0.084 m vs 0.0840 m |
| PASS | sim cone taper == params CONE_TOP_D / CONE_BASE_D | sim CONE_TOP_RATIO = 30.0 / 101.6 vs params 30.0/101.6 |
| PASS | src/robot/odometry.py ENC_CPR == params ENC_COUNTS_PER_WHEEL_REV | odometry [1440.0] vs params 1440.0 |
| PASS | sim/domain_randomization.py pinned lidar_fwd_offset_m == params (0.088 m) | found [0.088] |
| PASS | sim/domain_randomization.py pinned sonar_fwd_offset_m == params (0.088 m) | found [0.088] |
| PASS | sim/domain_randomization.py pinned sonar_arm_m == params (0.040 m) | found [0.04] |

## Key assembled heights (mm above the floor)

- deck top surface: 49.0
- LiDAR module base: 71.0
- **LiDAR scan plane: 95.0**
- **HC-SR04 acoustic axis: 95.0**
- tallest electronics (L298N): 43.0  (52.0 mm below the beam)

## Print orientations & filament

Edge treatment: outer vertical corners filleted 3 mm, top edges chamfered 1 mm, component pockets get a bezel lip. No concave/inside-corner fillets (they misprint on layer 2). Every part below is support-free in its listed orientation EXCEPT sonar_encoder_post. Visual reference: LeRobot LeKiwi / SO-101.

| part | orient | supports | solid vol | ~mass PLA @ 20% |
|---|---|---|--:|--:|
| deck | as modelled (flat), coffered underside | none | 73.4 cm^3 | ~38 g |
| lidar_mast | as modelled (base down), hollow shell + side windows | none | 35.8 cm^3 | ~19 g |
| sonar_turret_base | as modelled (base down), pocketed plate | none | 35.9 cm^3 | ~19 g |
| sonar_turret_rotor | hub down (bores bridge < 16 mm), I-sectioned arm + mirrored counterweight | none | 49.7 cm^3 | ~26 g |
| sonar_rotor_cap | as modelled | none | 4.0 cm^3 | ~2 g |
| sonar_encoder_post | L lying flat, ribs up; thin lens-section pillar outside the swept circle | tree/organic, touching the arm underside | 23.2 cm^3 | ~12 g |
| battery_clip | channel opening up | none | 17.6 cm^3 | ~9 g |
| imu_bracket | as modelled (flat) | none | 2.6 cm^3 | ~1 g |

_All dimensions trace to `hardware/params.py`. Values marked (MEASURE) there must be confirmed on your chassis before the final print._