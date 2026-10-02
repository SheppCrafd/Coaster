"""
params.py -- the robot's dimensions as the Python side uses them.

The printed parts are modelled in hardware/cad/sensorbot.scad (OpenSCAD). This file
restates the numbers the simulator's collision outline, the sensor models and the
Gazebo / Isaac exports need, in millimetres and degrees. hardware/verify_fit.py checks
every value here against the CAD (its datums, and measurements of the rendered,
assembled parts) and against the copies in src/robot/ and sim/.

Frame: +X forward, +Y left, +Z up; origin = the driven (rear) axle midpoint on the
floor, which is also the turn centre and what odometry.py integrates.

(MEASURE) values depend on the exact kit and parts bought: confirm them on the real
hardware, then change them in sensorbot.scad and here together.
"""

# --------------------------------------------------------------------------- #
# Chassis kit (sensorbot.scad, "kit & component parameters")
# --------------------------------------------------------------------------- #
PLATE_TOP_Z    = 45.0    # (MEASURE) floor -> top of the acrylic plate; the CAD accepts 40-52
PLATE_T        = 3.0     # (MEASURE)
PLATE_X0       = -62.0   # (MEASURE) rear edge
PLATE_X1       = 150.0   # (MEASURE) front edge: the robot's frontmost point
PLATE_HW_MID   = 58.0    # (MEASURE) half-width between the wheel cut-outs
PLATE_HW_FRONT = 76.0    # (MEASURE) half-width ahead of the wheels
PLATE_WIDE_X   = 36.0    # (MEASURE) where the plate widens, just ahead of the wheel cut-outs
TRACK_WIDTH    = 150.0   # (MEASURE) wheel centre to wheel centre
WHEEL_DIAMETER = 66.0    # (MEASURE)
WHEEL_WIDTH    = 26.0
CASTER_X       = 130.0   # (MEASURE) axle -> caster swivel axis
CASTER_SWEEP_R = 16.0    # (MEASURE) radius the caster fork sweeps as it swivels
CASTER_BALL_D  = 12.0    # (MEASURE) caster wheel / ball, for the Gazebo / Isaac exports
MOTOR_X0       = -69.0   # (MEASURE) TT gearmotor + encoder, rear end
MOTOR_X1       = 11.0    # (MEASURE) gearbox front end
MOTOR_IN_Y     = 34.0    # (MEASURE) inboard face of each motor, |Y|
MOTOR_Z0       = 22.0    # (MEASURE) lowest point of the motor body
ENC_COUNTS_PER_WHEEL_REV = 1440.0   # (MEASURE + FREEZE) as odometry.py decodes them

CHASSIS_TOP_Z = PLATE_TOP_Z          # names used by sim/gen_urdf.py and sim/gen_usd.py
CHASSIS_PLATE_THICKNESS = PLATE_T

# --------------------------------------------------------------------------- #
# Deck (printed; sits on the acrylic plate)
# --------------------------------------------------------------------------- #
DECK_X0, DECK_X1 = -98.0, 115.0
DECK_STEP_X  = 37.0      # the deck widens here, ahead of the wheels
DECK_HW_REAR = 58.0
DECK_HW_FRONT = 69.0
DECK_THICK   = 3.0
DECK_TOP_Z   = PLATE_TOP_Z + DECK_THICK
DECK_CX      = (DECK_X0 + DECK_X1) / 2          # bounding box, for the exports
DECK_LEN_X   = DECK_X1 - DECK_X0
DECK_WID_Y   = 2 * DECK_HW_FRONT

# --------------------------------------------------------------------------- #
# Sensors
# --------------------------------------------------------------------------- #
SENSOR_PLANE_Z = 95.0    # floor -> LiDAR scan plane and HC-SR04 acoustic axis
SPIN_AXIS_X    = 88.0    # both sensors spin about this axis
FRONT_MOUNT_CENTER_X = SPIN_AXIS_X
SONAR_ARM_RADIUS = 40.0  # HC-SR04 transducer faces' distance from the spin axis

HCSR04_PCB_L, HCSR04_PCB_W = 45.0, 20.0
HCSR04_CAN_D     = 16.0
HCSR04_CAN_H     = 12.0  # can height above the board's front face
HCSR04_CAN_PITCH = 26.0  # can centre to can centre
HCSR04_BOARD_FRONT_R = 28.2   # board front face from the spin axis (sensorbot.scad HC_PF)
# The rotating head's outermost point is a can's front rim:
SONAR_SWEPT_R = ((HCSR04_BOARD_FRONT_R + HCSR04_CAN_H) ** 2
                 + (HCSR04_CAN_PITCH / 2 + HCSR04_CAN_D / 2) ** 2) ** 0.5    # 45.35
SONAR_HEAD_Z0 = 84.2     # lowest point of the rotating head (sensorbot.scad Z_HEAD0)

# Self-occlusion: the slice behind the ultrasonic head blocked by the encoder gantry
# neck. verify_fit ray-casts it from the rendered parts; src/robot/sensors.py and the
# simulator blank the same slice.
SONAR_BLIND_CENTER_DEG = 180.0
SONAR_BLIND_HALF_DEG   = 2.92
LIDAR_BLIND_HALF_DEG   = 0.0

LIDAR_BODY_L = LIDAR_BODY_W = 38.59     # (DATASHEET) LD19
LIDAR_BODY_H = 33.50

# --------------------------------------------------------------------------- #
# Collision outline (plan view). Each entry: (x0, x1, y0, y1, z0) -- a box in
# plan and the lowest point of what it covers. A course cone is widest at the
# floor, so each part meets a cone at its lowest point. src/robot/footprint.py
# holds the same table in metres; verify_fit checks that every printed part lies
# inside entries no higher than the part's own lowest point.
# The drive wheels, the caster's swivel circle and the ultrasonic head's swept
# circle are added separately (they aren't boxes).
# --------------------------------------------------------------------------- #
_P = PLATE_TOP_Z - PLATE_T
OUTLINE = {
    "plate_mid":     (PLATE_X0, PLATE_WIDE_X, -PLATE_HW_MID, PLATE_HW_MID, _P),
    "plate_front":   (PLATE_WIDE_X, PLATE_X1, -PLATE_HW_FRONT, PLATE_HW_FRONT, _P),
    "deck_rear":     (DECK_X0, DECK_STEP_X, -DECK_HW_REAR, DECK_HW_REAR, PLATE_TOP_Z),
    "belly_frame":   (-84.0, 38.0, -31.0, 31.0, 15.0),
    "battery_tray":  (-90.0, -4.0, -22.9, 22.9, 18.0),
    "cradle_floor":  (32.0, 111.6, -49.8, 49.8, 15.0),
    "cradle_ears":   (32.0, 111.6, -57.8, 57.8, 31.0),
    "harness_plug":  (18.0, 39.0, 45.1, 58.7, 48.0),
    "motor_left":    (MOTOR_X0, MOTOR_X1, MOTOR_IN_Y, TRACK_WIDTH / 2 - WHEEL_WIDTH / 2, MOTOR_Z0),
    "motor_right":   (MOTOR_X0, MOTOR_X1, -(TRACK_WIDTH / 2 - WHEEL_WIDTH / 2), -MOTOR_IN_Y, MOTOR_Z0),
}

# --------------------------------------------------------------------------- #
# Printer and course props
# --------------------------------------------------------------------------- #
BED_X = BED_Y = BED_Z = 250.0

CONE_BASE_D = 101.6      # course cone: 4 in across at the floor (src/robot/course.py)
CONE_TOP_D  = 30.0
CONE_HEIGHT = 228.6      # 9 in
