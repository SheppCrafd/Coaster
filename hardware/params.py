"""
params.py -- the robot's sizes, as the Python code uses them.

The printed parts are designed in hardware/cad/sensorbot.scad (OpenSCAD). This file repeats the
numbers that the simulation's collision outline, the sensor models, and the Gazebo and Isaac
exports need. The sizes are in millimetres and degrees. hardware/verify_fit.py checks every value
here against the 3D design (its reference points, and measurements taken on the finished,
assembled parts). It also checks them against the copies in src/robot/ and sim/.

The coordinates: +X is forward, +Y is left, and +Z is up. The origin is the middle of the driven
(rear) axle on the floor. That is also the point the robot turns around, and what odometry.py adds up.

Values marked (MEASURE) depend on the exact kit and parts you bought. Check them on the real
hardware, then change them in sensorbot.scad and here, both together.
"""

# --------------------------------------------------------------------------- #
# The chassis kit (see "kit & component parameters" in sensorbot.scad)
# --------------------------------------------------------------------------- #
PLATE_TOP_Z    = 45.0    # (MEASURE) from the floor to the top of the clear plate; the design accepts 40 to 52
PLATE_T        = 3.0     # (MEASURE)
PLATE_X0       = -62.0   # (MEASURE) the rear edge
PLATE_X1       = 150.0   # (MEASURE) the front edge: the robot's frontmost point
PLATE_HW_MID   = 58.0    # (MEASURE) half the width between the wheel cut-outs
PLATE_HW_FRONT = 76.0    # (MEASURE) half the width ahead of the wheels
PLATE_WIDE_X   = 36.0    # (MEASURE) where the plate gets wider, just ahead of the wheel cut-outs
TRACK_WIDTH    = 150.0   # (MEASURE) from one wheel's centre to the other's
WHEEL_DIAMETER = 66.0    # (MEASURE)
WHEEL_WIDTH    = 26.0
CASTER_X       = 130.0   # (MEASURE) from the axle to the caster's swivel axis
CASTER_SWEEP_R = 16.0    # (MEASURE) the radius the caster's fork sweeps as it swivels
CASTER_BALL_D  = 12.0    # (MEASURE) the caster's wheel or ball, for the Gazebo and Isaac exports
MOTOR_X0       = -69.0   # (MEASURE) the rear end of the TT motor and its wheel sensor
MOTOR_X1       = 11.0    # (MEASURE) the front end of the gearbox
MOTOR_IN_Y     = 34.0    # (MEASURE) the inner face of each motor, as |Y|
MOTOR_Z0       = 22.0    # (MEASURE) the lowest point of the motor body
ENC_COUNTS_PER_WHEEL_REV = 1440.0   # (MEASURE, then keep fixed) the counts per wheel turn, the way odometry.py counts them

CHASSIS_TOP_Z = PLATE_TOP_Z          # the names that sim/gen_urdf.py and sim/gen_usd.py use
CHASSIS_PLATE_THICKNESS = PLATE_T

# --------------------------------------------------------------------------- #
# The deck (printed; it sits on the clear plate)
# --------------------------------------------------------------------------- #
DECK_X0, DECK_X1 = -98.0, 115.0
DECK_STEP_X  = 37.0      # the deck gets wider here, ahead of the wheels
DECK_HW_REAR = 58.0
DECK_HW_FRONT = 69.0
DECK_THICK   = 3.0
DECK_TOP_Z   = PLATE_TOP_Z + DECK_THICK
DECK_CX      = (DECK_X0 + DECK_X1) / 2          # the middle of the box around the deck, for the exports
DECK_LEN_X   = DECK_X1 - DECK_X0
DECK_WID_Y   = 2 * DECK_HW_FRONT

# --------------------------------------------------------------------------- #
# Sensors
# --------------------------------------------------------------------------- #
SENSOR_PLANE_Z = 95.0    # from the floor to the LiDAR's scanning level and the HC-SR04's sound axis
SPIN_AXIS_X    = 88.0    # both sensors spin around this axis
FRONT_MOUNT_CENTER_X = SPIN_AXIS_X
SONAR_ARM_RADIUS = 40.0  # the distance from the spin axis to the faces of the HC-SR04's transducers

HCSR04_PCB_L, HCSR04_PCB_W = 45.0, 20.0
HCSR04_CAN_D     = 16.0
HCSR04_CAN_H     = 12.0  # how far a transducer "can" sticks out from the board's front face
HCSR04_CAN_PITCH = 26.0  # the distance between the centres of the two cans
HCSR04_BOARD_FRONT_R = 28.2   # the distance from the spin axis to the board's front face (HC_PF in sensorbot.scad)
# The outermost point of the turning head is the front rim of a can:
SONAR_SWEPT_R = ((HCSR04_BOARD_FRONT_R + HCSR04_CAN_H) ** 2
                 + (HCSR04_CAN_PITCH / 2 + HCSR04_CAN_D / 2) ** 2) ** 0.5    # 45.35
SONAR_HEAD_Z0 = 84.2     # the lowest point of the turning head (Z_HEAD0 in sensorbot.scad)

# The blind slice: the slice behind the ultrasonic head that is blocked by the neck of the
# angle-sensor gantry. verify_fit.py measures it on the finished parts by casting rays. The code
# in src/robot/sensors.py and the simulation blank out the same slice.
SONAR_BLIND_CENTER_DEG = 180.0
SONAR_BLIND_HALF_DEG   = 2.92
LIDAR_BLIND_HALF_DEG   = 0.0

LIDAR_BODY_L = LIDAR_BODY_W = 38.59     # (from the DATASHEET) the LD19
LIDAR_BODY_H = 33.50

# --------------------------------------------------------------------------- #
# The collision outline, seen from above. Each entry is (x0, x1, y0, y1, z0): a box seen from above,
# and the height of the lowest point of what it covers. A course cone is widest at the floor, so each
# part meets a cone at its lowest point. src/robot/footprint.py holds the same table in metres.
# verify_fit.py checks that every printed part lies inside entries that are no higher than the
# part's own lowest point. The drive wheels, the circle the caster swivels through, and the circle
# swept by the ultrasonic head are added separately, because they are not boxes.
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
# The printer and the course props
# --------------------------------------------------------------------------- #
BED_X = BED_Y = BED_Z = 250.0

CONE_BASE_D = 101.6      # a course cone is 4 in across at the floor (see src/robot/course.py)
CONE_TOP_D  = 30.0
CONE_HEIGHT = 228.6      # 9 in
