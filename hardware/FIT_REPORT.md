# Fit verification report

Plate top at 49.0 mm (`python hardware/build_stl.py --plate-top`).

**131/131 checks passed** (ALL PASS)

| ok | check | detail |
|:--:|---|---|
| PASS | [deck] one watertight solid | watertight=True, 1 bodies |
| PASS | [deck] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [deck] fits the 250 mm bed | 26 x 184 x 233 mm |
| PASS | [turret_shim] one watertight solid | watertight=True, 1 bodies |
| PASS | [turret_shim] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [turret_shim] fits the 250 mm bed | 6 x 46 x 87 mm |
| PASS | [turret_rail] one watertight solid | watertight=True, 1 bodies |
| PASS | [turret_rail] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [turret_rail] fits the 250 mm bed | 7 x 54 x 87 mm |
| PASS | [harness_plug] one watertight solid | watertight=True, 1 bodies |
| PASS | [harness_plug] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [harness_plug] fits the 250 mm bed | 14 x 21 x 23 mm |
| PASS | [battery_cage] one watertight solid | watertight=True, 1 bodies |
| PASS | [battery_cage] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [battery_cage] fits the 250 mm bed | 23 x 45 x 96 mm |
| PASS | [ballast_tray] one watertight solid | watertight=True, 1 bodies |
| PASS | [ballast_tray] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [ballast_tray] fits the 250 mm bed | 16 x 34 x 89 mm |
| PASS | [ballast_lid] one watertight solid | watertight=True, 1 bodies |
| PASS | [ballast_lid] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [ballast_lid] fits the 250 mm bed | 4 x 13 x 86 mm |
| PASS | [us_base] one watertight solid | watertight=True, 1 bodies |
| PASS | [us_base] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [us_base] fits the 250 mm bed | 40 x 46 x 82 mm |
| PASS | [us_gantry] one watertight solid | watertight=True, 1 bodies |
| PASS | [us_gantry] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [us_gantry] fits the 250 mm bed | 15 x 73 x 75 mm |
| PASS | [us_rotor] one watertight solid | watertight=True, 1 bodies |
| PASS | [us_rotor] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [us_rotor] fits the 250 mm bed | 40 x 43 x 44 mm |
| PASS | [us_head_carrier] one watertight solid | watertight=True, 1 bodies |
| PASS | [us_head_carrier] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [us_head_carrier] fits the 250 mm bed | 11 x 36 x 49 mm |
| PASS | [us_counterweight] one watertight solid | watertight=True, 1 bodies |
| PASS | [us_counterweight] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [us_counterweight] fits the 250 mm bed | 18 x 22 x 30 mm |
| PASS | [us_pinion] one watertight solid | watertight=True, 1 bodies |
| PASS | [us_pinion] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [us_pinion] fits the 250 mm bed | 4 x 30 x 30 mm |
| PASS | [lidar_base] one watertight solid | watertight=True, 1 bodies |
| PASS | [lidar_base] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [lidar_base] fits the 250 mm bed | 28 x 54 x 79 mm |
| PASS | [lidar_ballast_lid] one watertight solid | watertight=True, 1 bodies |
| PASS | [lidar_ballast_lid] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [lidar_ballast_lid] fits the 250 mm bed | 2 x 21 x 39 mm |
| PASS | [tol_coupon] one watertight solid | watertight=True, 1 bodies |
| PASS | [tol_coupon] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [tol_coupon] fits the 250 mm bed | 10 x 31 x 48 mm |
| PASS | [cone] one watertight solid | watertight=True, 1 bodies |
| PASS | [cone] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [cone] fits the 250 mm bed | 102 x 102 x 229 mm |
| PASS | [wall_corner] one watertight solid | watertight=True, 1 bodies |
| PASS | [wall_corner] sits on the bed (z min = 0) | z min 0.00 |
| PASS | [wall_corner] fits the 250 mm bed | 50 x 103 x 103 mm |
| PASS | course cone size == params (base, top, height) | base 101.6, top 30.0, height 228.6 mm vs 101.6, 30.0, 228.6 |
| PASS | CAD plate_top == params | CAD 49.0 vs params 49.0 |
| PASS | CAD plate_t == params | CAD 3.0 vs params 3.0 |
| PASS | CAD plate_x0 == params | CAD -78.0 vs params -78.0 |
| PASS | CAD plate_x1 == params | CAD 130.0 vs params 130.0 |
| PASS | CAD plate_hw_mid == params | CAD 49.0 vs params 49.0 |
| PASS | CAD plate_hw_front == params | CAD 49.0 vs params 49.0 |
| PASS | CAD track == params | CAD 132.0 vs params 132.0 |
| PASS | CAD wheel_d == params | CAD 70.0 vs params 70.0 |
| PASS | CAD wheel_w == params | CAD 25.0 vs params 25.0 |
| PASS | CAD caster_x == params | CAD 113.0 vs params 113.0 |
| PASS | CAD caster_r == params | CAD 28.0 vs params 28.0 |
| PASS | CAD motor_x0 == params | CAD -18.0 vs params -18.0 |
| PASS | CAD motor_x1 == params | CAD 65.0 vs params 65.0 |
| PASS | CAD motor_in_y == params | CAD 20.5 vs params 20.5 |
| PASS | CAD deck_top == params | CAD 52.0 vs params 52.0 |
| PASS | CAD Z_PLANE == params | CAD 98.0 vs params 98.0 |
| PASS | CAD AXIS_X == params | CAD 88.0 vs params 88.0 |
| PASS | CAD ORBIT_R == params | CAD 42.1 vs params 42.1 |
| PASS | CAD Z_HEAD0 == params | CAD 87.2 vs params 87.2 |
| PASS | CAD HC_PF == params | CAD 30.1 vs params 30.1 |
| PASS | CAD us_can_h == params | CAD 12.0 vs params 12.0 |
| PASS | CAD us_can_cc == params | CAD 26.0 vs params 26.0 |
| PASS | CAD us_can_d == params | CAD 16.0 vs params 16.0 |
| PASS | ultrasonic assembly: no interfering parts | clear |
| PASS | LiDAR assembly: no interfering parts | clear |
| PASS | ultrasonic assembly: no printed part runs into the motors, tyres, caster, plate, bank or battery holder | clear |
| PASS | LiDAR assembly: no printed part runs into the motors, tyres, caster, plate, bank or battery holder | clear |
| PASS | rotor group and pinion clear everything through 360 deg | clear at every 5 deg |
| PASS | SONAR_SWEPT_R == the transducer can rim, and covers the printed rotor parts | can rim 47.05 mm, printed parts 42.72 mm, params 47.05 mm |
| PASS | head's lowest point == SONAR_HEAD_Z0 | 87.20 vs 87.2 |
| PASS | LD19 window at SENSOR_PLANE_Z (seat + optic height) | seat 70.01 + 28.0 = 98.01 |
| PASS | LiDAR assembly: nothing static reaches the scan band | all below z 93 |
| PASS | ultrasonic assembly: only the encoder gantry reaches the scan band | gantry only |
| PASS | ultrasonic blind slice (ray-cast) == params.SONAR_BLIND_HALF_DEG | 2.92 deg half-angle centred at 180.00 vs 2.92 at 180.0 |
| PASS | [deck] inside the collision outline at every height (lowest 49.0) | 0.0 mm^2 outside |
| PASS | [battery_cage] inside the collision outline at every height (lowest 23.0) | 0.0 mm^2 outside |
| PASS | [ballast_tray] inside the collision outline at every height (lowest 12.0) | 0.0 mm^2 outside |
| PASS | [ballast_lid] inside the collision outline at every height (lowest 12.0) | 0.0 mm^2 outside |
| PASS | [harness_plug] inside the collision outline at every height (lowest 52.0) | 0.0 mm^2 outside |
| PASS | [turret_shim] inside the collision outline at every height (lowest 52.0) | 0.0 mm^2 outside |
| PASS | [turret_rail] inside the collision outline at every height (lowest 56.0) | 0.0 mm^2 outside |
| PASS | [us_base] inside the collision outline at every height (lowest 59.0) | 0.0 mm^2 outside |
| PASS | [us_gantry] inside the collision outline at every height (lowest 68.0) | 0.0 mm^2 outside |
| PASS | [lidar_base] inside the collision outline at every height (lowest 59.0) | 0.0 mm^2 outside |
| PASS | [lidar_ballast_lid] inside the collision outline at every height (lowest 85.5) | 0.0 mm^2 outside |
| PASS | [us_rotor] inside the collision outline at every height (lowest 78.0) | 0.0 mm^2 outside |
| PASS | [us_head_carrier] inside the collision outline at every height (lowest 87.2) | 0.0 mm^2 outside |
| PASS | [us_counterweight] inside the collision outline at every height (lowest 87.2) | 0.0 mm^2 outside |
| PASS | [us_pinion] inside the collision outline at every height (lowest 81.5) | 0.0 mm^2 outside |
| PASS | outline battery_cage == measured battery_cage | measured (-74.3, -29.7, -47.8, 47.8, 23.0) vs (-74.3, -29.7, -47.8, 47.8, 23.0) |
| PASS | outline ballast_tray == measured ballast_tray | measured (67.0, 83.0, -44.5, 44.5, 12.0) vs (67.0, 83.0, -44.5, 44.5, 12.0) |
| PASS | outline harness_plug == measured harness_plug | measured (51.0, 72.0, 45.1, 58.7, 52.0) vs (51.0, 72.0, 45.1, 58.7, 52.0) |
| PASS | outline deck_shelf == measured deck | measured X -112.0..-37.0, Y -92.0..92.0, lowest 49.0 vs (-112.0, -37.0, -92.0, 92.0, 49.0) |
| PASS | outline deck_mid == measured deck | measured X -37.0..37.0, Y -49.0..49.0, lowest 49.0 vs (-37.0, 37.0, -49.0, 49.0, 49.0) |
| PASS | outline deck_front == measured deck | measured X 37.0..121.0, Y -75.0..75.0, lowest 49.0 vs (37.0, 121.0, -75.0, 75.0, 49.0) |
| PASS | the narrow middle of the deck lies within the clear plate | deck middle (-37.0, 37.0, -49.0, 49.0) vs plate (-78.0, 130.0, -49.0, 49.0) |
| PASS | the wide parts of the deck stay clear of the tyres | wide parts over a tyre: []; middle half-width 49.0 vs tyre inner face 53.5 |
| PASS | footprint.BOXES == params.OUTLINE | 9 boxes vs 9 |
| PASS | footprint WHEEL_LEFT == params | (0.0, 0.066, 0.035, 0.0125) vs (0.0, 0.066, 0.035, 0.0125) |
| PASS | footprint WHEEL_RIGHT == params | (0.0, -0.066, 0.035, 0.0125) vs (0.0, -0.066, 0.035, 0.0125) |
| PASS | footprint CASTER == params | (0.113, 0.0, 0.028, 0.0) vs (0.113, 0.0, 0.028, 0.0) |
| PASS | footprint sonar head == params | (0.088, 0.04705, 0.0872) vs (0.088, 0.04705, 0.0872) |
| PASS | sim/domain_randomization.py sonar blind half-angle == params (2.92) | found [2.92] |
| PASS | src/robot/sensors.py sonar blind half-angle == params (2.92) | found [2.92] |
| PASS | randomised blind half-angle range brackets params | "sonar_blind_half_deg":    (2.5,   3.4 |
| PASS | sim pinned sensor_mount_height_m == params (0.098 m) | found [0.098] |
| PASS | sim pinned lidar_fwd_offset_m == params (0.088 m) | found [0.088] |
| PASS | sim pinned sonar_fwd_offset_m == params (0.088 m) | found [0.088] |
| PASS | sim pinned sonar_arm_m == params (0.042 m) | found [0.0421] |
| PASS | sim SCAN_PLANE_M == params SENSOR_PLANE_Z | SCAN_PLANE_M = 0.098 |
| PASS | sim cone taper == params CONE_TOP_D / CONE_BASE_D | CONE_TOP_RATIO = 30.0 / 101.6 |
| PASS | odometry ENC_CPR == params ENC_COUNTS_PER_WHEEL_REV | odometry [1440.0] vs params 1440.0 |
| PASS | odometry WHEEL_RADIUS_M == params WHEEL_DIAMETER / 2 | odometry [0.035] vs params 0.035 |
| PASS | src/robot/motors.py wheel base == params TRACK_WIDTH | found [0.132] vs 0.132 |
| PASS | sim/rl/world2d.py wheel base == params TRACK_WIDTH | found [0.132] vs 0.132 |
| PASS | sim/rl/world2d.py wheel base == params TRACK_WIDTH | found [0.132] vs 0.132 |

## Printed parts

Every part prints in the orientation it is exported in, without supports.

| part | size (mm) | volume | PLA (solid) |
|---|---|--:|--:|
| deck | 233 x 184 x 26 | 111.7 cm³ | 138.5 g |
| turret_shim | 87 x 46 x 6 | 8.9 cm³ | 11.0 g |
| turret_rail | 87 x 54 x 7 | 11.4 cm³ | 14.1 g |
| harness_plug | 21 x 14 x 23 | 3.7 cm³ | 4.6 g |
| battery_cage | 45 x 96 x 23 | 17.1 cm³ | 21.2 g |
| ballast_tray | 16 x 89 x 34 | 13.8 cm³ | 17.1 g |
| ballast_lid | 13 x 86 x 4 | 4.2 cm³ | 5.2 g |
| us_base | 82 x 46 x 40 | 34.9 cm³ | 43.3 g |
| us_gantry | 75 x 73 x 15 | 14.3 cm³ | 17.8 g |
| us_rotor | 43 x 40 x 44 | 17.6 cm³ | 21.8 g |
| us_head_carrier | 36 x 49 x 11 | 7.2 cm³ | 9.0 g |
| us_counterweight | 18 x 30 x 22 | 8.5 cm³ | 10.5 g |
| us_pinion | 30 x 30 x 4 | 1.4 cm³ | 1.7 g |
| lidar_base | 79 x 54 x 28 | 35.1 cm³ | 43.6 g |
| lidar_ballast_lid | 21 x 39 x 2 | 1.6 cm³ | 2.0 g |
| tol_coupon | 48 x 31 x 10 | 6.7 cm³ | 8.4 g |
| cone | 102 x 102 x 229 | 36.4 cm³ | 45.1 g |
| wall_corner | 103 x 103 x 50 | 40.2 cm³ | 49.9 g |

_Values marked (MEASURE) in `hardware/params.py` and `hardware/cad/sensorbot.scad` must be confirmed on the real kit and parts before the final print._
