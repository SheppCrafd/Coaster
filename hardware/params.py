"""
params.py -- the robot's sizes, as the Python code uses them.

The printed parts are designed in hardware/cad/sensorbot.scad (OpenSCAD), and the kit's clear plate in
hardware/cad/kit_plate.scad. This file repeats the numbers that the simulation's collision outline, the sensor
models, and the Gazebo and Isaac exports need. The sizes are in millimetres and degrees. hardware/verify_fit.py
checks every value here against the 3D design (its reference points, and measurements taken on the finished,
assembled parts). It also checks them against the copies in src/robot/ and sim/.

The coordinates: +X is forward, +Y is left, and +Z is up. The origin is the middle of the driven
(rear) axle on the floor. That is also the point the robot turns around, and what odometry.py adds up.

Values marked (MEASURE) depend on the exact kit and parts you bought. Check them on the real
hardware, then change them in the .scad files and here, both together.
"""

import math

# --------------------------------------------------------------------------- #
# The chassis kit (see kit_plate.scad)
# --------------------------------------------------------------------------- #
PLATE_TOP_Z    = 49.0    # (MEASURED) from the floor to the top of the clear plate
PLATE_T        = 3.0     # (MEASURE)
PLATE_X0       = -78.0   # (MEASURED) the rear edge (the tip of the rear curve)
PLATE_X1       = 130.0   # (MEASURED) the front edge (the tip of the front curve)
PLATE_HW_MID   = 49.3    # half the width of the plate between the wheels (from the photos of the plate; the ruler said 49)
PLATE_HW_FRONT = 49.3    # the plate is the same width ahead of the wheels
TRACK_WIDTH    = 132.0   # (MEASURED) from one wheel's centre to the other's
WHEEL_DIAMETER = 70.0    # (MEASURE)
WHEEL_WIDTH    = 25.0
CASTER_X       = 113.0   # (MEASURE) from the axle to the caster's swivel axis (the photos give 112.5)
CASTER_SWEEP_R = 28.0    # (MEASURED) the radius the caster's fork sweeps as it swivels
CASTER_BALL_D  = 22.0    # (MEASURE) the caster's wheel or ball, for the Gazebo and Isaac exports
MOTOR_X0       = -18.0   # (MEASURED) the rear end of the TT motor
MOTOR_X1       = 65.0    # (MEASURED) the front end of the motor (its wheel sensor)
MOTOR_IN_Y     = 20.5    # (MEASURED) the innermost point of each motor, as |Y|
MOTOR_Z0       = 20.0    # (MEASURED) the lowest point of the motor body
# The counts per wheel turn, the way odometry.py counts them: measured by `calibrate odometry`
# and saved in src/robot/calibration.json (read from there, so there is only one copy).
ENC_COUNTS_PER_WHEEL_REV = float(__import__("json").loads(
    (__import__("pathlib").Path(__file__).resolve().parents[1] / "src" / "robot" / "calibration.json")
    .read_text(encoding="utf-8")).get("ENC_CPR", 1440.0))

CHASSIS_TOP_Z = PLATE_TOP_Z          # the names that sim/gen_urdf.py and sim/gen_usd.py use
CHASSIS_PLATE_THICKNESS = PLATE_T

# The clear plate's outline seen from above (the same shape as outline() in kit_plate.scad): a front curve with rounded
# corners, straight sides, and a wide rear skirt whose back is another curve with rounded ends.
PLATE_FRONT_CX, PLATE_CORNER_R = -1.6, 12.7      # the front curve's centre on the X axis, and the corners' radius
PLATE_STEP_X = -42.0                             # where the rear skirt starts
PLATE_REAR_CX, PLATE_TIP_R = 41.0, 6.2           # the rear curve's centre on the X axis, and the skirt ends' radius


def _arc(cx, cy, r, a0, a1, err):
    """Points along a circular arc (degrees, a0 to a1), as a polygon that lies just OUTSIDE the arc (every edge
    touches it), never more than err mm outside it. The ends are on the arc."""
    span = a1 - a0
    step = 2 * math.degrees(math.acos(1 / (1 + err / r)))
    n = max(1, math.ceil(abs(span) / step))
    d = span / n
    pts = [(cx + r * math.cos(math.radians(a0)), cy + r * math.sin(math.radians(a0)))]
    ro = r / math.cos(math.radians(d / 2))
    pts += [(cx + ro * math.cos(math.radians(a0 + (i + 0.5) * d)), cy + ro * math.sin(math.radians(a0 + (i + 0.5) * d)))
            for i in range(n)]
    pts.append((cx + r * math.cos(math.radians(a1)), cy + r * math.sin(math.radians(a1))))
    return pts


def plate_outline(err=0.1):
    """The clear plate's outline, counter-clockwise, as (x, y) points in mm. It lies outside the real shape by at
    most err mm, so the simulated robot is never smaller than the real one."""
    hw, x1, x0 = PLATE_HW_MID, PLATE_X1, PLATE_X0
    rf = x1 - PLATE_FRONT_CX                         # the front curve's radius
    rr = PLATE_REAR_CX - x0                          # the rear curve's radius
    yc = hw - PLATE_CORNER_R                         # the front corner's centre
    xc = PLATE_FRONT_CX + math.sqrt((rf - PLATE_CORNER_R) ** 2 - yc ** 2)
    a_f = math.degrees(math.atan2(yc, xc - PLATE_FRONT_CX))   # where the front curve meets the corner
    xt = PLATE_STEP_X - PLATE_TIP_R                  # the skirt end's centre
    yt = math.sqrt((rr - PLATE_TIP_R) ** 2 - (xt - PLATE_REAR_CX) ** 2)
    a_r = math.degrees(math.atan2(yt, xt - PLATE_REAR_CX))    # where the rear curve meets the skirt end (about 128 deg)
    upper = (_arc(PLATE_FRONT_CX, 0.0, rf, 0.0, a_f, err)[:-1]          # the front curve, from the tip
             + _arc(xc, yc, PLATE_CORNER_R, a_f, 90.0, err)            # the front corner
             + [(PLATE_STEP_X, hw)]                                     # the straight side, to the step
             + _arc(xt, yt, PLATE_TIP_R, 0.0, a_r, err)[:-1]           # the step line, then the skirt's end
             + _arc(PLATE_REAR_CX, 0.0, rr, a_r, 180.0, err))           # the rear curve, to the rear tip
    upper = [p for i, p in enumerate(upper) if i == 0 or math.dist(p, upper[i - 1]) > 1e-6]
    lower = [(x, -y) for x, y in reversed(upper[1:-1])]
    return [(round(x, 3), round(y, 3)) for x, y in upper + lower]


# --------------------------------------------------------------------------- #
# The body (printed; it sits on the clear plate and holds the power bank, with the Pi under its roof)
# --------------------------------------------------------------------------- #
BODY_X0, BODY_X1 = -73.5, 128.5  # its rear and front ends
BODY_HW      = 47.8      # half its width: it stays 1.5 inside the plate's edge
ROOF_TOP_Z   = 95.5      # the top of the roof
MODULE_PLATE_Z = 70.0    # the underside of a sensor module's plate, where it rests on the body
# The names that sim/gen_urdf.py and sim/gen_usd.py use for the box round the body
DECK_X0, DECK_X1 = BODY_X0, BODY_X1
DECK_THICK   = ROOF_TOP_Z - PLATE_TOP_Z
DECK_TOP_Z   = ROOF_TOP_Z
DECK_CX      = (DECK_X0 + DECK_X1) / 2
DECK_LEN_X   = DECK_X1 - DECK_X0
DECK_WID_Y   = 2 * BODY_HW

# --------------------------------------------------------------------------- #
# Sensors
# --------------------------------------------------------------------------- #
SENSOR_PLANE_Z = 101.0   # from the floor to the LiDAR's scanning level and the HC-SR04's sound axis
SPIN_AXIS_X    = 83.5    # both sensors spin around this axis
FRONT_MOUNT_CENTER_X = SPIN_AXIS_X
GOOGLY_EYE_DIAMETER = 10.0       # mm, adhesive accessory on each side of the front module clip
GOOGLY_PUPIL_DIAMETER = 6.5      # mm, free-moving pupil inside each eye
GOOGLY_EYE_CENTER_Y = 27.0       # mm, midpoint between the front clip edge and body edge
GOOGLY_EYE_CENTER_Z = 70.0       # mm, centred on the module-plate level
ORBIT_R_HEAD = 40.0      # in the head's own board channel: the spin axis to the faces of the HC-SR04's transducers
# The HC-SR04 runs in us_extender (sensorbot.scad, 2026-12-04): an upside-down V that clips into the head's channel
# and holds the board tilted EXT_TILT_DEG up, in front of the channel, so its beam stops hearing the floor.
EXT_TILT_DEG = 15.0      # how far the board leans back
# The board is 5.0 thick at its edges (chips on its back, measured 2026-12-06), so the extender's slot is 5 deep and
# the board's front face sits 3.4 (5.0 - 1.6) further along the beam than a bare board would (EXT_U0 in sensorbot.scad).
_EXT_SXF, _EXT_SZF, _EXT_U0 = 36.0, 96.5, 5.0 - 1.6
EXT_XF = _EXT_SXF + _EXT_U0 * math.cos(math.radians(EXT_TILT_DEG))   # 39.28: the board's front-bottom edge, from the spin axis
EXT_ZF = _EXT_SZF + _EXT_U0 * math.sin(math.radians(EXT_TILT_DEG))   # 97.38: ... and its height

HCSR04_PCB_L, HCSR04_PCB_W = 45.0, 20.0
HCSR04_CAN_D     = 16.0
HCSR04_CAN_H     = 12.0  # how far a transducer "can" sticks out from the board's front face
HCSR04_CAN_PITCH = 26.0  # the distance between the centres of the two cans
HCSR04_CAN_Z    = 10.0  # the cans' centre line, up the board from its bottom edge
HCSR04_BOARD_FRONT_R = ORBIT_R_HEAD - HCSR04_CAN_H   # 28.0: the spin axis to the board's front face, in the head's channel
# Without the extender, the outermost point of the turning head is the front rim of a can:
SONAR_SWEPT_R_HEAD = ((HCSR04_BOARD_FRONT_R + HCSR04_CAN_H) ** 2
                      + (HCSR04_CAN_PITCH / 2 + HCSR04_CAN_D / 2) ** 2) ** 0.5    # 45.18
_EA = math.radians(EXT_TILT_DEG)
# In the extender: where the ping starts (the cans' front faces, seen from above), and the circle the cans sweep
# (the bottom of each front rim swings out with the tilt). EXT_SWEPT_R in sensorbot.scad.
SONAR_ARM_RADIUS = round(EXT_XF + HCSR04_CAN_H * math.cos(_EA) - HCSR04_CAN_Z * math.sin(_EA), 1)   # 48.3 (48.287)
SONAR_SWEPT_R = max(math.hypot(EXT_XF + HCSR04_CAN_H * math.cos(_EA)
                               - (HCSR04_CAN_Z + HCSR04_CAN_D / 2 * math.sin(math.radians(p))) * math.sin(_EA),
                               HCSR04_CAN_PITCH / 2 + HCSR04_CAN_D / 2 * math.cos(math.radians(p)))
                    for p in range(360))    # 53.2
SONAR_BEAM_Z = EXT_ZF + HCSR04_CAN_H * math.sin(_EA) + HCSR04_CAN_Z * math.cos(_EA)    # 110.2: the sound axis's height
SONAR_HEAD_Z0 = 90.2     # the lowest point of the turning head (Z_HEAD0 in sensorbot.scad)

# The blind slice: the slice behind the ultrasonic head that is blocked by the neck of the
# angle-sensor gantry. verify_fit.py measures it on the finished parts by casting rays. The code
# in src/robot/sensors.py and the simulation blank out the same slice. (2.92 before the neck was set
# back for us_extender; it lies inside the shared rear blind arc either way.)
SONAR_BLIND_CENTER_DEG = 180.0
SONAR_BLIND_HALF_DEG   = 2.74
LIDAR_BLIND_HALF_DEG   = 0.0

LIDAR_BODY_L = LIDAR_BODY_W = 38.59     # (from the DATASHEET) the LD19
LIDAR_BODY_H = 33.50

# --------------------------------------------------------------------------- #
# The collision outline, seen from above. Each box is (x0, x1, y0, y1, z0): a box seen from above, and the
# height of the lowest point of what it covers. A course cone is widest at the floor, so each part meets a cone
# at its lowest point. OUTLINE_POLYS holds outlines that are not boxes: (points, z0). src/robot/footprint.py holds
# the same, in metres. verify_fit.py checks that every printed part lies inside entries that are no higher than the
# part's own lowest point. The drive wheels, the circle the caster swivels through, and the circle swept by the
# ultrasonic head are added separately, because they are not boxes.
# Everything on top of the plate stays inside the plate's outline, so the plate's outline covers it.
# --------------------------------------------------------------------------- #
_P = PLATE_TOP_Z - PLATE_T
OUTLINE = {
    "undertray_cage":  (-66.9, -22.3, -39.8, 39.8, 23.5),    # the cage for the 18650 battery holder, under the plate
    "undertray_tab_left":  (-38.8, -30.8, 39.8, 46.0, 42.5),     # its two side tabs
    "undertray_tab_right": (-38.8, -30.8, -46.0, -39.8, 42.5),
    "undertray_mid":   (-22.3, 28.0, -28.1, 28.1, 37.5),     # the spine, its front tabs and the turn sensor's pads
    "undertray_front": (26.0, 90.5, -44.5, 44.5, 40.0),      # the spine's front part and the two arms to the caster screws
    "switch_clip":     (-76.0, -66.9, -11.6, 11.6, 30.9),    # the clip for the battery's on/off switch
    "gy521":           (-4.75, 10.75, -10.5, 10.5, 19.4),    # the turn sensor and the jumper housings on its pins
    "motor_left":      (MOTOR_X0, MOTOR_X1, MOTOR_IN_Y, TRACK_WIDTH / 2 - WHEEL_WIDTH / 2, MOTOR_Z0),
    "motor_right":     (MOTOR_X0, MOTOR_X1, -(TRACK_WIDTH / 2 - WHEEL_WIDTH / 2), -MOTOR_IN_Y, MOTOR_Z0),
}
OUTLINE_POLYS = {
    "plate": (plate_outline(), _P),
}

# --------------------------------------------------------------------------- #
# The printer and the course props
# --------------------------------------------------------------------------- #
BED_X = BED_Y = BED_Z = 250.0

CONE_BASE_D = 101.6      # a course cone is 4 in across at the floor (see src/robot/course.py)
CONE_TOP_D  = 30.0
CONE_HEIGHT = 228.6      # 9 in


# --------------------------------------------------------------------------- #
# The raised rear roof: the whole roof behind the sensor head is 4 cm taller, for
# the wiring. It rises above SENSOR_PLANE_Z, so it blocks a wide arc behind both sensors.
# --------------------------------------------------------------------------- #
REAR_ROOF_TOP_Z = ROOF_TOP_Z + 40.0
# tub_expander.stl (40 mm tall) sits under roof.stl, whose front edge is at x = 24.0 (from the STLs).
REAR_ROOF_X1 = 24.0


def rear_roof_shadow_half_deg(arm_r: float, can_offsets: tuple, beam_half_deg: int) -> float:
    """The half-width (degrees, centred straight behind) of the arc in which some ray of the
    sensor's beam runs into the raised rear roof. arm_r is how far the emitter sits from the
    spin axis; can_offsets are its sideways offsets; beam_half_deg is the beam's spread."""
    import math

    def hits(ox, oy, a):
        dx, dy = math.cos(a), math.sin(a)
        if dx >= 0 or (REAR_ROOF_X1 - ox) / dx < 0:
            return False
        return abs(oy + (REAR_ROOF_X1 - ox) / dx * dy) <= BODY_HW

    worst = 0.0
    for k in range(1801):
        phi = k / 10.0
        th = math.radians(180.0 - phi)
        for s in can_offsets:
            ox = SPIN_AXIS_X + arm_r * math.cos(th) - s * math.sin(th)
            oy = arm_r * math.sin(th) + s * math.cos(th)
            if any(hits(ox, oy, th + math.radians(b)) for b in range(-beam_half_deg, beam_half_deg + 1)):
                worst = phi
    return worst
REAR_ROOF_X0 = BODY_X0
EXPANDER_Z0 = 93.0        # it stands on the tub's top lip; the roof sits on it
EXPANDER_H = 40.0
# (MEASURED 2026-12-02 on the kitchen scale) the whole robot, ready to run. Without a sensor module it
# weighs 869 g; with the LiDAR module 959 g (module 90 g); with the ultrasonic module 975 g (module 106 g).
# The LiDAR module's weight box is filled until both read within 10 g, so both run at about 975 g.
# sim/gen_urdf.py sizes the body so the simulated robot weighs exactly this.
ROBOT_MASS_MEASURED_G = 975.0
EXPANDER_MASS_G = 44.0    # tub_expander.stl: 35.8 cm^3 of thin wall, printed solid, PLA 1.24 g/cm^3
