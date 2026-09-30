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
             -- for this 2WD + front-caster drivetrain that is the DRIVEN
                (rear) AXLE midpoint, which is also what odometry.py integrates

Numbers marked (DATASHEET) are from the manufacturer's drawing.
Numbers marked (MEASURE) you must confirm on your actual hardware before the
final print -- they depend on the exact chassis kit you buy.
"""

# --------------------------------------------------------------------------- #
# Chassis  (typical 2WD acrylic-plate "smart car" kit: 2 driven rear wheels +
#           1 free front caster / universal wheel -- MEASURE yours)
# --------------------------------------------------------------------------- #
CHASSIS_PLATE_THICKNESS = 4.0
CHASSIS_TOP_Z           = 45.0   # (MEASURE) floor -> top face of the chassis plate
WHEEL_DIAMETER          = 66.0   # (MEASURE)
WHEEL_WIDTH             = 26.0
TRACK_WIDTH             = 150.0  # (MEASURE) left driven wheel centre <-> right driven wheel centre
CASTER_X                = 130.0  # (MEASURE) driven axle (origin) -> front caster contact, forward
CASTER_BALL_D           = 12.0   # (MEASURE) caster ball / roller diameter

# --------------------------------------------------------------------------- #
# Printed deck  (bolts on top of the chassis plate)
# --------------------------------------------------------------------------- #
# The deck spans from behind the driven axle (ballast + battery/Pi mass over the
# drive wheels for traction) forward to the sensor mount near the caster end.
DECK_CX     = 25.0                     # deck-plate centre, forward of the driven axle
DECK_LEN_X  = 185.0
DECK_WID_Y  = 100.0
DECK_THICK  = 4.0
DECK_Z0     = CHASSIS_TOP_Z            # deck underside rests on the chassis plate
DECK_TOP_Z  = DECK_Z0 + DECK_THICK     # 49.0

# deck -> chassis: 4 obround slots (bolt to whatever holes the 2WD plate has) + VHB tape
FOOT_SLOT_LEN = 22.0
FOOT_SLOT_WID = 4.5
FOOT_XY = [(+92, +38), (+92, -38), (-46, +38), (-46, -38)]   # (X, Y) on the deck (MEASURE the plate)

# rear ballast tray -- an open-top walled box moulded into the deck itself, BEHIND
# the driven axle. Fill with coins/washers/shot to match the two build masses.
BALLAST_TRAY_X0 = -64.0
BALLAST_TRAY_X1 = -40.0
BALLAST_TRAY_Y  = 78.0
BALLAST_WALL_H  = 14.0

# --------------------------------------------------------------------------- #
# Shared front sensor mount -- BOTH lidar_mast and sonar_turret_base slide onto
# this. A dovetail rail (deck) + matching socket (module) for tool-free
# alignment, plus ONE M3 retention screw so it can't walk out under vibration.
# Swap = undo 1 screw, slide the module off sideways (+/-Y), slide the other
# one on, re-tighten. FRONT_MOUNT_BOLT_D is also reused (unrelated bolt) by
# the sonar encoder-post screws -- do not repurpose it.
# --------------------------------------------------------------------------- #
FRONT_MOUNT_CENTER_X    = 88.0    # forward of the rotation centre (= driven axle), toward the caster end
FRONT_MOUNT_BOLT_D      = 3.4     # M3 clearance (encoder-post screws; unrelated to the dovetail)
DOVETAIL_LEN       = 30.0   # rail length along the slide axis (Y) -- module footprint sets the limit
DOVETAIL_BASE_W    = 10.0   # rail width at the deck surface (wide end)
DOVETAIL_TOP_W     = 6.0    # rail width at its outer face (narrow end) -- base > top locks it in Z
DOVETAIL_H         = 3.0    # rail height above the deck -- must stay under the 4 mm base wall
                            # thickness of both lidar_mast and sonar_turret_base (socket depth =
                            # DOVETAIL_H + DOVETAIL_CLEARANCE must fit inside that wall, not poke through)
DOVETAIL_CLEARANCE = 0.4    # socket oversize per side for a snug slip fit, not a press fit
                            # (was 0.3 -- too tight against typical FDM tolerance)
DOVETAIL_SCREW_D       = 3.4    # M3 clearance -- the module's through-hole (screw passes freely)
DOVETAIL_SCREW_PILOT_D = 2.6    # M3 self-tap pilot -- smaller, into the deck+rail so it actually bites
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
# Ultrasonic: 360-degree spinning sonar
# --------------------------------------------------------------------------- #
#   A continuous-rotation micro servo (shaft up) spins a rotor arm carrying the
#   HC-SR04. An AS5600 magnetic encoder on a fixed thin post over the top reads a
#   diametric magnet in the rotor's crown -> true absolute rotor angle. A 6-wire
#   12 mm capsule slip ring carries the HC-SR04's 4 wires so nothing winds up.
#   Same footprint / flange as an SG90 -- an FS90R or a continuous SG90 fits.
CRSERVO_BODY_L = 22.8
CRSERVO_BODY_W = 12.2
CRSERVO_BODY_H = 22.5
CRSERVO_FLANGE_SPAN       = 32.2
CRSERVO_FLANGE_HOLE_PITCH = 27.8
CRSERVO_FLANGE_HOLE_D     = 1.8   # pilot for an M2 self-tapper
CRSERVO_FLANGE_FROM_BASE  = 16.0  # flange underside above the body bottom
CRSERVO_TOP_ABOVE_FLANGE  = 6.0   # body top (shaft emerges) above the flange
CRSERVO_HORN_STACK        = 6.0   # shaft protrusion + horn thickness

AS5600_PCB_D        = 22.0        # round breakout (MEASURE yours)
AS5600_MOUNT_PITCH  = 18.0        # 2x M2 across the board
AS5600_MOUNT_HOLE_D = 2.4
AS5600_MAGNET_GAP   = 1.5         # datasheet 0.5-3.0 mm, chip face to magnet face
MAGNET_D = 6.3                    # 6 mm diametric magnet + fit clearance
MAGNET_H = 2.8

SLIPRING_BODY_D   = 12.5          # 12 mm capsule slip ring
SLIPRING_BODY_LEN = 20.0
SLIPRING_FLANGE_D = 19.0

SONAR_ARM_RADIUS  = 40.0          # HC-SR04 acoustic axis distance from the spin axis
SONAR_SPIN_HZ     = 1.25          # nominal rotor speed (rev/s) -- calibrated per session
SONAR_PING_HZ     = 20.0          # HC-SR04 max reliable ping rate -> ~16 points/rev

# Encoder POST -- a thin lens-section pillar (NOT a blocking beam). It carries
# the AS5600 over the spin axis; its only obstruction of the sonar is a narrow
# rearward shadow, modelled 1:1 in the sim (SONAR_BLIND_* below) so RTSG stays
# zero. Wide radially (stiff cantilever), thin tangentially (small shadow).
POST_R      = -80.0               # post centreline, local X (rearward, toward the robot body)
POST_TANG   = 4.0                # tangential width -- what the transducer sees
POST_RAD    = 13.0               # radial depth -- cantilever stiffness
POST_ARM_T  = 8.0                # top arm thickness (holds the AS5600)

# Sonar self-occlusion arc, body frame. Centre 180 deg = dead astern (nearest
# real obstacle is farthest there). SONAR_BLIND_HALF_DEG is set to the CAD
# shadow that hardware/verify_fit.py measures from the real meshes, and the sim
# (sim/rl/world2d.py + env.py + domain_randomization.py) nulls the sonar return
# inside +-SONAR_BLIND_HALF_DEG of the centre -- identical to src/robot/sensors.py.
SONAR_BLIND_CENTER_DEG = 180.0
SONAR_BLIND_HALF_DEG   = 3.75    # verify_fit asserts this == the measured CAD shadow
LIDAR_BLIND_HALF_DEG   = 0.0     # LD19 ribbon-exit sector -- small; DR-ranged 0-3 deg in the sim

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
# IMU -- MPU-6050 GY-521 breakout   (onboard heading from the gyro)
# --------------------------------------------------------------------------- #
#   Only gyro Z is used. Must sit RIGID and LOW, within ~20 mm of the rotation
#   centre in X and Y so chassis translation doesn't lever into the gyro as
#   apparent yaw. Bolts flat to `imu_bracket`, which in turn bolts to the deck.
IMU_PCB_L        = 21.2   # (MEASURE) GY-521 board long edge
IMU_PCB_W        = 15.6   # (MEASURE)
IMU_PCB_T        = 1.6
IMU_HDR_H        = 8.5    # 8-pin header down the long edge (points to the deck rear)
IMU_HOLE_PITCH_X = 15.2   # (DATASHEET GY-521) 2x M2.5, along the long edge
IMU_HOLE_PITCH_Y = 0.0    # single row (2 holes) offset to one side
IMU_HOLE_OFFSET_Y = 5.6   # hole row this far from the board centreline
IMU_MOUNT_HOLE_D = 2.8    # M2.5 clearance
IMU_XY           = (0.0, -28.0)    # (X, Y) board centre -- ON the driven axle (= turn centre), offset in Y clear of the Pi
IMU_YAW          = 0.0
IMU_BRACKET_H    = 6.0    # deck top -> IMU PCB underside (keeps it off deck-flex, near axle plane)
IMU_BRACKET_WALL = 3.0

# --------------------------------------------------------------------------- #
# Wheel encoders -- dual-channel Hall quadrature, integral to the drive motors
# --------------------------------------------------------------------------- #
#   Buy the "TT gearmotor WITH encoder" variant. Same yellow gearbox body and
#   shaft as the plain TT, so `motor_mount` is UNCHANGED -- the motor just gains
#   a small PCB on its back face and a 6-pin JST tail (VCC, GND, C1, C2 per side).
#   Nothing new to print; this block is the sim/odometry source of truth.
ENC_MOTOR_BACK_PCB_L = 24.0   # encoder PCB on the motor rear (clearance check only)
ENC_MOTOR_BACK_PCB_W = 20.0
ENC_MOTOR_BACK_PCB_H = 9.0    # sticks out the back of the gearbox
ENC_COUNTS_PER_WHEEL_REV = 1440.0   # (MEASURE + FREEZE) counts per wheel rev as odometry.py decodes them
                                    # (x2 on channel A); set by `python -m src.robot.calibrate odometry`
ENC_WHEEL_RADIUS_MM      = WHEEL_DIAMETER / 2.0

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
L298N_XY = (-25.0, 0.0)   # (X, Y) under the chassis, behind the driven axle

# --------------------------------------------------------------------------- #
# 18650 x2 holder -- mounts UNDER the chassis plate (zip ties), NOT on the deck.
# Dimensions kept here for the sim mass model only.
# --------------------------------------------------------------------------- #
BATT_L = 76.0
BATT_W = 38.0
BATT_H = 21.0
BATT_XY = (-32.0, 0.0)    # (X, Y) holder centre, under the chassis -- mass over/behind the driven axle for traction

# --------------------------------------------------------------------------- #
# Raspberry Pi 4 Model B (or 3 Model B+ -- identical footprint)   (DATASHEET:
# 85 x 56 mm; 4x M2.5 holes on a 58 x 49 mm rectangle). Replaced the Pi Zero 2 W
# on 2026-09-30: the Zero 2 W was out of stock at every reseller. The LD19 still
# wires direct to the GPIO UART (/dev/serial0), so src/robot/ is unchanged.
# LAYOUT: at PI_XY/PI_YAW below the 85 x 56 board covers X [-32, 24], Y [-42.5,
# 42.5], so in plan view it sits over IMU_XY; the Pi rides above the IMU on its
# standoffs and verify_fit's ">=0.4 mm air to the Pi" check passes -- keep it so.
# --------------------------------------------------------------------------- #
PI_BOARD_L = 85.0
PI_BOARD_W = 56.0
PI_HOLE_RECT_X = 58.0
PI_HOLE_RECT_Y = 49.0
PI_HOLE_D = 2.7
PI_STANDOFF_H = 8.0
PI_COMPONENT_H = 16.0     # tallest part (USB-A stack) above the PCB
PI_XY  = (-4.0, 0.0)      # (X, Y) board centre -- over the driven axle (weight on the drive wheels)
PI_YAW = 90.0            # 90 -> Pi's 65 mm length runs along Y (across the robot)

# --------------------------------------------------------------------------- #
# Derived / assembly reference values (used by verify_fit + sim)
# --------------------------------------------------------------------------- #
LIDAR_BASE_Z       = SENSOR_PLANE_Z - LIDAR_BASE_TO_SCANPLANE      # 71.0
LIDAR_MAST_HEIGHT  = LIDAR_BASE_Z - DECK_TOP_Z                     # 22.0

CRSERVO_FLANGE_Z   = DECK_TOP_Z + 4.0 + CRSERVO_FLANGE_FROM_BASE   # base plate + walls
ROTOR_HUB_Z        = CRSERVO_FLANGE_Z + CRSERVO_TOP_ABOVE_FLANGE + CRSERVO_HORN_STACK
SONAR_ARM_RISE     = SENSOR_PLANE_Z - ROTOR_HUB_Z                  # arm lifts the HC-SR04 this far

# --- rotor thrust bearing --------------------------------------------------- #
#   The rotor used to hang from the servo horn alone (a "hook"), with the only
#   other contact a light electrical slip-ring coupling never meant to carry
#   mechanical load. That's an unsupported cantilevered arm spinning at speed
#   -- a real wobble/vibration risk, not just a look. Fix: a printed thrust-
#   bearing ring on the rotor's underside rides on the turret base's lid (its
#   own flat top, already there) so the rotor's weight sits on a real bearing
#   surface, with the horn only driving rotation -- not doing double duty as
#   the sole structural support.
TURRET_LID_TOP_Z        = CRSERVO_FLANGE_Z + 3.0     # world Z of the base's lid top (bearing landing)
ROTOR_BEARING_CLEARANCE = 0.3                        # operating gap, ring bottom -> lid top
ROTOR_BEARING_OD        = 22.0                        # matches the hub diameter -- one continuous
                                                       # cylinder from the bed up, no printed step
ROTOR_BEARING_ID        = 15.0                        # clears the slip-ring body (12.5mm) + wiring
# printed ring height: the full hub-to-lid gap, minus the clearance (the ring
# is part of the same rigid rotor body as the hub -- no internal gap; the
# clearance is realized by placing the whole mesh ROTOR_BEARING_CLEARANCE
# higher than the lid, not by a gap inside the print)
ROTOR_BEARING_DROP = ROTOR_HUB_Z - TURRET_LID_TOP_Z - ROTOR_BEARING_CLEARANCE
# where the rotor MESH's local z=0 (bed) lands in the assembly -- use this,
# not ROTOR_HUB_Z, for placing sonar_turret_rotor.stl (ROTOR_HUB_Z stays the
# horn/sensor reference height, unchanged, used everywhere else above)
ROTOR_MESH_BASE_Z  = ROTOR_HUB_Z - ROTOR_BEARING_DROP
SPIN_AXIS_X        = FRONT_MOUNT_CENTER_X                          # servo shaft on the mount centre
ROTOR_CAP_PEG_D    = 3.0   # sonar_rotor_cap alignment peg diameter (cradle boss / cap pilot hole)
ROTOR_CAP_PEG_H    = 2.6   # peg height
SONAR_HEAD_H       = HCSR04_CAN_D + 6.0                            # rotor head vertical extent
ROTOR_TOP_Z        = SENSOR_PLANE_Z + SONAR_HEAD_H / 2 + 2.0       # magnet crown top
POST_Z             = ROTOR_TOP_Z + POST_ARM_T + AS5600_MAGNET_GAP + 1.0   # encoder-post arm TOP (chip ~1 mm proud)
# rotor swept radius = worst-case corner of the HC-SR04 head as it spins
SONAR_SWEPT_R      = ((SONAR_ARM_RADIUS + 8.0) ** 2
                     + ((HCSR04_CAN_PITCH + HCSR04_CAN_D + 12.0) / 2) ** 2) ** 0.5

# --------------------------------------------------------------------------- #
# Printer
# --------------------------------------------------------------------------- #
BED_X = 250.0
BED_Y = 250.0
BED_Z = 250.0
CLEARANCE_MIN = 3.0   # min air gap we require between any two rigid components (mm)

# --------------------------------------------------------------------------- #
# Print aesthetics + filament budget
# --------------------------------------------------------------------------- #
#   Visual language (reference: LeRobot LeKiwi / SO-101): outer convex vertical
#   edges filleted CORNER_R, top edges chamfered CHAMFER, component pockets get a
#   shallow BEZEL_DEPTH lip. No concave / inside-corner fillets (they misprint on
#   layer 2). Bottom faces stay flat on the plate.
CHAMFER      = 1.0    # 45 deg top-edge bevel
CORNER_R     = 3.0    # outer vertical-edge fillet radius
BEZEL_DEPTH  = 0.8    # recess lip depth around a seated component

#   Modelled solid-volume ceiling per part (cm^3). verify_fit fails a part that
#   comes in heavier -- this keeps the lightening pockets from being filled back in.
#   Set just above the achieved lightened volume; every value is below the
#   pre-polish volume, so a regression trips the check.
VOLUME_BUDGET_CM3 = {
    "deck":                 75.0,   # was 72.0; smaller lightening cells (12->8mm bridge span) trade
                                    # some lightening for a printable underside -- 73.4 cm^3 actual
    "lidar_mast":           36.0,   # was 32.0; the ribbed roof over the hollow interior (fixing an
                                    # unsupported ~36mm bridge) costs some of the lightening back
                                    # -- 34.8 cm^3 actual
    "sonar_turret_base":    37.0,   # was 29.5; L/R walls now run full width to support the lid
                                    # instead of a thin rib + an overhanging lid -- 35.8 cm^3 actual
    "sonar_turret_rotor":   56.0,   # was 23.0; added a solid mirrored counterweight (balance) and a
                                    # thrust-bearing ring (real support from below, not just the servo
                                    # horn) -- 52.2 cm^3 actual, roughly 65g PLA. This more than doubles
                                    # the old rotor mass; if the CR servo struggles to spin it up to
                                    # SONAR_SPIN_HZ, the counterweight can be hollowed out some --
                                    # it's deliberately generous since the real HC-SR04 module's weight
                                    # (the thing it's compensating for) isn't known precisely from here.
    "sonar_rotor_cap":       6.0,   # new -- the sensor head's other half (see build_sonar_rotor_cap
                                    # in generate.py); small, roughly-estimated ceiling, tighten once
                                    # a real print gives an actual volume.
    "sonar_encoder_post":   24.0,   # unchanged -- a support rib was tried here and reverted (RTSG:
                                    # it widened the real sonar shadow past what the simulator
                                    # assume). This part needs sliced print supports; see generate.py.
    "battery_clip":         20.0,   # was 19.0 (chamfer-only; ceiling for headroom)
    "imu_bracket":           2.8,   # open frame (see generate.py) -- 2.6 cm^3 actual
    "wall_corner_bracket":  80.0,   # was 100.0/75.0; arena accessory, not robot -- 200mm tall,
                                    # a standalone floor jig under paper tension, not a lightened
                                    # robot part. Rebuilt as two nested, individually-connected L
                                    # walls (`_l_flush`) instead of one L split by a slot -- the
                                    # split version's outer sub-walls never shared any footprint at
                                    # all (a real, reported print-quality problem: two independent
                                    # ~200mm flaps). No gusset needed now that both walls are each
                                    # one piece -- 65.9 cm^3 actual; not swept/collision-
                                    # checked against anything
    "cone":                 40.0,   # course prop, not robot -- 37.9 cm^3 modelled = ~47g PLA,
                                    # under the docs/course.md 50g/cone budget; not collision-checked
}

# --------------------------------------------------------------------------- #
# Arena wall corner bracket -- NOT a robot part. Free-standing jig, one per
# course corner (4x), that tapes to the floor and grips a rolled-paper wall at
# a 90-degree turn (see docs/bill-of-materials.md "Arena -- walls"). Prints
# flat, no supports. Sized for ordinary kraft/butcher paper; re-check
# WALL_SLOT_GAP against your actual roll's thickness before printing all 4.
WALL_BRACKET_ARM_LEN   = 34.0   # each arm's reach from the corner, along the wall run
WALL_BRACKET_WALL_T    = 2.6    # thickness of each slot-gripping wall
WALL_BRACKET_SLOT_GAP  = 3.0    # gap the paper sits in -- clearance over typical paper thickness
WALL_BRACKET_POST_H    = 197.0  # total bracket height (+ FOOT_T) = 200 mm -- comfortably under the
                                # 250 mm bed limit; grips the paper along its full height instead
                                # of just the base
WALL_BRACKET_FOOT_T    = 3.0    # base-plate thickness (tapes to the floor)
WALL_BRACKET_FOOT_MARGIN = 7.0  # how far the foot extends past the post, for tape contact
WALL_BRACKET_EDGE_BEVEL  = 2.0  # radius of the outer wall's rounded exterior corner edge
WALL_BRACKET_FILLET_R    = 1.0  # curved (quarter-circle) top-edge fillet radius, every leg

# --------------------------------------------------------------------------- #
# Course cone -- NOT a robot part, not swept/collision-checked. 14 needed
# (print x14). MUST match docs/course.md, src/robot/course.py CONE_RADIUS_M/
# CONE_HEIGHT_M, and src/robot/obs_spec.py's CONES_XY layout (the sim's
# course_generator.py freezes the hero course at this exact size). See
# hardware/cones/README.md for the full re-freeze procedure if these change.
CONE_BASE_D  = 101.6  # 4 in -- overall max width, < the 127 mm (5 in) limit
CONE_TOP_D   = 30.0   # open top diameter -- a standard tapered shape, not a sharp point
CONE_HEIGHT  = 228.6  # 9 in -- < the 240 mm limit; clears a 250 mm bed in one piece
CONE_WALL_T  = 0.8    # side-wall thickness -- ~2 perimeters at a 0.4 mm nozzle (2x0.4mm)
CONE_FLOOR_T = 1.2    # solid floor -- structural base + keeps dropped-in ballast from falling through
