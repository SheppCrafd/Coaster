"""
params.py -- ONE source of truth for every dimension in the robot.

All units millimetres, degrees. Imported by:
    hardware/generate.py     (builds the STLs)
    hardware/verify_fit.py   (checks fit + clearances + sensor heights)
    sim/gen_urdf.py          (URDF, converted to metres there)
    sim/gen_usd.py           (USD, converted to metres there)

Assembly coordinate frame:
    +X = robot forward,  +Y = robot left,  +Z = up
    origin = robot rotation centre, projected onto the FLOOR (z = 0)

Numbers marked (DATASHEET) are from the manufacturer's drawing.
Numbers marked (MEASURE) you must confirm on your actual hardware before the
final print -- they depend on the exact chassis kit you buy.
"""

# --------------------------------------------------------------------------- #
# Chassis  (typical 4WD acrylic-plate "smart car" kit -- MEASURE yours)
# --------------------------------------------------------------------------- #
CHASSIS_PLATE_THICKNESS = 4.0
CHASSIS_TOP_Z           = 45.0   # (MEASURE) floor -> top face of the chassis plate
WHEEL_DIAMETER          = 66.0   # (MEASURE)
WHEEL_WIDTH             = 26.0
TRACK_WIDTH             = 150.0  # (MEASURE) left wheel centre <-> right wheel centre
WHEELBASE               = 150.0  # (MEASURE) front axle <-> rear axle

# --------------------------------------------------------------------------- #
# Printed deck  (bolts on top of the chassis plate)
# --------------------------------------------------------------------------- #
DECK_LEN_X  = 165.0
DECK_WID_Y  = 100.0
DECK_THICK  = 4.0
DECK_Z0     = CHASSIS_TOP_Z            # deck underside rests on the chassis plate
DECK_TOP_Z  = DECK_Z0 + DECK_THICK     # 49.0

# deck -> chassis: 4 obround slots (bolt to whatever holes the plate has) + VHB tape
FOOT_SLOT_LEN = 22.0
FOOT_SLOT_WID = 4.5
FOOT_XY = [(+62, +38), (+62, -38), (-62, +38), (-62, -38)]   # (X, Y) on the deck

# rear ballast tray -- an open-top walled box moulded into the deck itself.
# Fill with coins-on-edge / M5 washers / lead shot to match the two build masses.
BALLAST_TRAY_X0 = -82.0
BALLAST_TRAY_X1 = -58.0
BALLAST_TRAY_Y  = 78.0
BALLAST_WALL_H  = 14.0

# --------------------------------------------------------------------------- #
# Shared front sensor mount -- BOTH lidar_mast and servo_cradle bolt to this
# --------------------------------------------------------------------------- #
FRONT_MOUNT_CENTER_X    = 55.0    # forward of the rotation centre
FRONT_MOUNT_BOLT_SQUARE = 30.0    # 4x M3 on a 30 mm square
FRONT_MOUNT_BOLT_D      = 3.4     # M3 clearance
SENSOR_PLANE_Z          = 95.0    # floor -> LiDAR scan plane AND HC-SR04 acoustic axis

# --------------------------------------------------------------------------- #
# LDROBOT LD19 / D300 lidar    (DATASHEET: LDROBOT LD19 Datasheet V1.0)
# --------------------------------------------------------------------------- #
LIDAR_BODY_L = 38.59
LIDAR_BODY_W = 38.59
LIDAR_BODY_H = 33.50
LIDAR_WEIGHT_G = 47.0
LIDAR_BASE_TO_SCANPLANE = 24.0   # optical-window centre above module base (approx; VERIFY on unit)
LIDAR_MOUNT_HOLE_D = 2.7         # clearance for M2.5  (datasheet: 3x Ø2.50 through)
LIDAR_HOLE_SPAN_LAT = 46.80      # (DATASHEET) between the two front mounting holes (across, Y)
LIDAR_HOLE_SPAN_FWD = 31.92      # (DATASHEET) front hole line -> rear centre hole (along X)
# 3 ears in the ROBOT frame: front-left, front-right, rear-centre  (+X forward, +Y left)
LIDAR_HOLES_XY = [(+LIDAR_HOLE_SPAN_FWD / 2, +LIDAR_HOLE_SPAN_LAT / 2),
                  (+LIDAR_HOLE_SPAN_FWD / 2, -LIDAR_HOLE_SPAN_LAT / 2),
                  (-LIDAR_HOLE_SPAN_FWD / 2, 0.0)]

# --------------------------------------------------------------------------- #
# SG90 micro servo   (typical TowerPro dimensions)
# --------------------------------------------------------------------------- #
SERVO_BODY_L = 22.8
SERVO_BODY_W = 12.2
SERVO_BODY_H = 22.5
SERVO_FLANGE_SPAN       = 32.2   # tab tip -> tab tip (along body length)
SERVO_FLANGE_HOLE_PITCH = 27.8   # between the 2 mounting screws
SERVO_FLANGE_HOLE_D     = 1.8    # pilot for an M2 self-tapper
SERVO_FLANGE_FROM_BASE  = 16.0   # flange underside above the body bottom
SERVO_SHAFT_FROM_TABEND = 5.9    # output-shaft axis, offset from the near tab end
SERVO_TOP_ABOVE_FLANGE  = 6.0    # body top (where the shaft emerges) above the flange
SERVO_HORN_STACK        = 6.0    # shaft protrusion + single-arm horn thickness

# --------------------------------------------------------------------------- #
# HC-SR04 ultrasonic
# --------------------------------------------------------------------------- #
HCSR04_PCB_L = 45.0
HCSR04_PCB_W = 20.0
HCSR04_PCB_T = 1.6
HCSR04_CAN_D = 16.0
HCSR04_CAN_PITCH = 26.0   # transducer centre <-> centre
HCSR04_CAN_H = 12.0
HCSR04_HEADER_H = 9.0     # 4-pin header protrudes from the back long edge

# --------------------------------------------------------------------------- #
# L298N motor-driver module (common red board)
# --------------------------------------------------------------------------- #
L298N_PCB_L = 43.0
L298N_PCB_W = 43.0
L298N_HEIGHT = 27.0
L298N_HOLE_PITCH = 37.5   # square
L298N_HOLE_D = 3.4
# The L298N mounts on the chassis LOWER plate next to the battery (short motor
# wires, heavy/low). Not on the printed deck. Kept here for the sim model.
L298N_XY = (-10.0, 0.0)   # (X, Y) under the chassis

# --------------------------------------------------------------------------- #
# 18650 x2 holder -- mounts UNDER the chassis plate (zip ties), NOT on the deck.
# Dimensions kept here for the sim mass model only.
# --------------------------------------------------------------------------- #
BATT_L = 76.0
BATT_W = 38.0
BATT_H = 21.0
BATT_XY = (-20.0, 0.0)    # (X, Y) holder centre, under the chassis

# --------------------------------------------------------------------------- #
# Raspberry Pi 4 Model B
# --------------------------------------------------------------------------- #
PI_BOARD_L = 85.0
PI_BOARD_W = 56.0
PI_HOLE_RECT_X = 58.0
PI_HOLE_RECT_Y = 49.0
PI_HOLE_D = 2.7
PI_STANDOFF_H = 8.0
PI_COMPONENT_H = 20.0     # tallest part (RJ45/USB stack) above the PCB
PI_XY  = (-30.0, 0.0)     # (X, Y) board centre on the deck
PI_YAW = 90.0            # 90 -> Pi's 85 mm length runs along Y (across the robot)

# --------------------------------------------------------------------------- #
# Derived / assembly reference values (used by verify_fit + sim)
# --------------------------------------------------------------------------- #
LIDAR_BASE_Z       = SENSOR_PLANE_Z - LIDAR_BASE_TO_SCANPLANE      # 71.0
LIDAR_MAST_HEIGHT  = LIDAR_BASE_Z - DECK_TOP_Z                     # 22.0
SERVO_FLANGE_Z     = DECK_TOP_Z + 4.0 + SERVO_FLANGE_FROM_BASE     # base plate + walls
HORN_TOP_Z         = SERVO_FLANGE_Z + SERVO_TOP_ABOVE_FLANGE + SERVO_HORN_STACK
ULTRASONIC_HEAD_RISE = SENSOR_PLANE_Z - HORN_TOP_Z                 # head lifts cans this far
PAN_AXIS_X         = FRONT_MOUNT_CENTER_X + (SERVO_BODY_L / 2 - SERVO_SHAFT_FROM_TABEND)

# --------------------------------------------------------------------------- #
# Printer
# --------------------------------------------------------------------------- #
BED_X = 180.0
BED_Y = 180.0
BED_Z = 180.0
CLEARANCE_MIN = 3.0   # min air gap we require between any two rigid components (mm)
