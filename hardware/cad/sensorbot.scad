// sensorbot.scad: the design of every printed part. Change a number, and the parts change to match.
//
// THE PARTS: 10 for the robot, one test piece, and the props for the course.
//   The base (3):              body       sits on the clear plate. It holds the power bank, and the sensor module drops onto it.
//                              roof       the flat lid over the body. The Raspberry Pi hangs under it, upside down.
//                              undertray  under the clear plate. It holds the 18650 battery holder, the motor driver and the turn sensor.
//   The ultrasonic module (5): us_base, us_gantry, us_rotor, us_head, us_pinion
//                              (and us_extender, optional: it clips into us_head and tilts the HC-SR04 up by EXT_TILT)
//   The LiDAR module (2):      lidar_base, lidar_lid
//   The test piece (1):        fit_test. Print it first, and tune the tolerances below until every fit on it is right.
//   The course props:          cone, wall_corner
// Only M2, M2.5 and M3 screws and nuts, 10 cm cable ties and printed clips hold it together. The base is fixed only
// through holes the clear plate already has, so nothing needs drilling. Nothing reaches past the edge of the clear plate.
// A sensor module swaps without tools: press the two clips (one at the front, one beside the wiring dock), lift the
// module straight off, and press the other one straight down until both clips click. Its wiring plugs itself in.
//
// The coordinates: millimetres. +X is forward, +Y is left, +Z is up. The origin is the middle of the drive axle, on the floor.
// The clear plate and everything the kit fixes to it come from kit_plate.scad.
// To make one part, turned the way it prints (its bottom face at z = 0):  openscad -D 'part=\"body\"' -o body.stl sensorbot.scad
// To see an assembly in the robot's frame, use part="asm_us" or part="asm_lidar".
// You do not have to run these by hand: hardware/build_stl.py makes every part and both assemblies. Print in PLA only.

KIT_EMBED = true;
include <kit_plate.scad>

part = "asm_us";
rot_a = 0;    // for the assemblies only: the angle of the turning head, in degrees (the small gear follows at -rot_a*Z_ROTOR/Z_PINION)
E = 0.01;     // a tiny overlap, so that joined parts become one solid
O = 0.1;      // how far a cut reaches past each face it cuts through, to leave no thin skin

// ================= (MEASURE) sizes of the parts you buy =================
// MEASURE means: check this on your own part and type in your number. MEASURED means it has been checked.
// The slip ring (B07KNTXYHP): a flat flange on the end with the turning wires, the body hanging below it, and a small round
// head on top of the flange that turns, with the turning wires coming out of its top.
sr_d           = 12.5;  // MEASURED: the diameter of the body
sr_len         = 16.0;  // MEASURED: the length of the body below the flange
sr_flange_d    = 24.0;  // MEASURED
sr_flange_t    = 1.5;   // MEASURED
sr_flange_edge = 1.6;   // MEASURED: from the edge of the flange to the edge of each of its 3 screw holes (120 degrees apart)
sr_rot_d       = 10.0;  // MEASURED: the diameter of the round head on the turning end
sr_flange_hole_d = 3.0; // MEASURED: the diameter of the flange holes (M3 passes)
sr_boss_h      = 1.0;   // MEASURED: how far the round head sticks up above the flange
// The FS90R servo
sv_l = 22.8; sv_w = 12.2; sv_h = 23.0;          // MEASURED: the size of the body
sv_flange_span = 32.2; sv_hole_sp = 27.8;         // MEASURED: the length of the mounting flange, and the distance between its holes
sv_flange_z    = 16.0;  // the height of the underside of the flange above the bottom of the body
sv_shaft_end   = 5.0;   // MEASURED: the distance from the end of the body to the centre of the shaft
sv_flange_t    = 2.75;  // MEASURED: the thickness of the flange
sv_flange_hole_d = 2.0; // MEASURED: the diameter of the flange holes (only M2 fits)
sv_wire_z      = 5.5;   // MEASURED: the height of the servo cable's centre above the bottom of the body (it leaves the end away from the shaft)
// The FS90R cross-shaped horn (from the servo's bag), with its arms trimmed to horn_span
horn_top_h = 10.0;  // MEASURED: the top of the horn above the top of the servo case, with the horn pressed fully on
horn_arm_t = 2.0;   // MEASURED: the thickness of an arm
horn_arm_w = 7.0;   // MEASURED: the width of an arm at the hub (the widest point)
horn_span  = 19.0;  // trim the arms to this length from tip to tip
horn_hub_d = 7.0;   // MEASURED: the outside diameter of the hub
horn_screw_h = 1.0; // MEASURED: the height of the horn screw's head
// HC-SR04
us_pcb = [45, 20, 1.6]; us_can_d = 16; us_can_h = 12; us_can_cc = 26;
us_can_z  = 10.0;   // MEASURED: the height of the transducer "can" centre line above the board edge OPPOSITE the pins
us_back_h = 3.9;    // MEASURED: the tallest part on the back of the board
// The AS5600 angle sensor and its magnet
as_board = 23.0;        // MEASURED: the size of the board
as_hole_sp = 15.5;      // MEASURED: the distance between its screw holes
as_gap = 2.0;           // the gap from the chip's face to the top of the hub (the magnet is then 2.1 from the chip)
as_hole_d = 3.5;        // MEASURED: the diameter of the board's holes. At 3.1 or more, M3 screws are used; otherwise M2
MAG_D = 6; MAG_T = 2.5; // the magnet that comes with it
// The LD19 LiDAR
ld_body = 38.59; ld_h = 33.5; ld_front_sp = 46.80; ld_rear_dx = 31.92;
ld_optic_h  = 28.0;     // MEASURED: the height of the centre of the window above its base
ld_front_dx = 11.5;     // MEASURED: how far the front holes are ahead of the spin axis
ld_hole_d = 2.5;        // MEASURED: the diameter of the holes in the LD19's base (M2.5)
ld_base_t = 4.0;        // MEASURED: the thickness of the LD19's base at the holes
// The GY-521 turn sensor
imu_pcb = [21.0, 15.5]; imu_hole_sp = 15.0; imu_hole_off = 5.6;   // MEASURED: the board, the distance between its holes, and their offset from one long edge
imu_hole_d = 3.0;       // MEASURED: the diameter of its holes (M3)
// The L298N motor driver
l298_sq = 43.5; l298_hole = 36.5; l298_hole_d = 3.0;   // MEASURED: the board, the distance between its holes, and their diameter (M3)
l298_h = 26.1;          // from the solder side of the board to the bottom of the heat sink (ls_h + the board)
ls_w = 16.0; ls_d = 25.0; ls_h = 24.5;   // MEASURED from a photo (about +-2): the heat sink's length along the board, its depth (ls_d is a guess), its height
l298_low = 16.0;        // MEASURED from a photo (about +-2): the tallest part on the board other than the heat sink (the screw terminals)
// The Raspberry Pi 4 (from its mechanical drawing)
pi_pcb = [85, 56]; PI_PCB = 1.5;   // MEASURED: the thickness of the board
pi_tall = 16.0;         // the tallest part on the board (the USB and network sockets)
usbc_h = 7.0;           // MEASURED: how far the plugged-in USB-C plug stands above the board
usbc_w = 12.0; usbc_l = 25.0;   // NOT MEASURED: the width of the USB-C plug, and its length with the cable's strain relief
// Power
BANK = [143, 68, 15];   // MEASURED: the power bank: length (along X) x width x height
bank_plug_l = 30;       // MEASURED: the room the bank's plugged-in USB-A cable needs past the bank's port end
batt = [40, 75, 20];    // MEASURED: the holder for the two 18650 cells: X (short side) x Y (long side, across the robot) x Z (height)
isw  = [20, 13, 7];     // MEASURED: its on/off switch on the lead: length x width x height
// The jumper wires (Dupont)
dp_len = 14.0;          // MEASURED: the length of a jumper-wire housing
dp_pin = 6.0;           // MEASURED: how far the male pin sticks out past its housing (the part that plugs in is dp_pin - 1.6)
DP = 2.54;              // the spacing of the pins
// The course (paper walls)
paper_gap = 3.0;        // MEASURED: the real thickness of the paper, plus a little room
caster_r = 28;          // MEASURED: the radius the caster sweeps as it swivels
// Bundles of wires (MEASURE), each laid flat like a ribbon: [width, thickness]
W_STATOR = [5.4, 0.9];   // the fixed side of the slip ring: 6 wires, 28 AWG
W_ROTOR  = [3.6, 0.9];   // the turning side of the slip ring, to the HC-SR04: 4 wires used
W_SERVO  = [3.9, 1.3];   // FS90R ribbon
W_CLR    = 1.5;          // the room left around every bundle

// ================= TOLERANCES (TUNE THESE after you print the test piece, fit_test) =================
// A tolerance is the extra room that a joint needs so that two parts fit. Printers differ, so print fit_test first.
// If a fit on it is too tight or too loose, change the matching number below, and print fit_test again.
T_SLIDE  = 0.30;  // on each side: for parts that slide or drop in (the power bank, the battery holder)
T_SNUG   = 0.15;  // on each side: for a snug fit that holds position (the locating pins, the jumper housings, the board channels)
T_PRESS  = 0.10;  // on each side: for a press fit (the magnet, the LiDAR module's lid)
T_BEAR   = 0.30;  // on each side: for the turning head's bore on its stub (the "journal")
GEAR_BL  = 0.20;  // the total play between the gear teeth, measured round the pitch circle and shared between both gears
GEAR_CL  = 0.25;  // the room at the tooth tips, in "modules" (a unit of tooth size)
GEAR_PA  = 20;    // the pressure angle (the slant of the tooth faces)
// Hole sizes: there is ONE value for each type, and every hole of that type uses it
H_M2 = 2.4; H_M25 = 2.9; H_M3 = 3.4;   // holes the screw passes through freely
P_M2 = 1.7; P_M25 = 2.1; P_M3 = 2.5;   // small holes in PLA, for screws that cut their own thread
H_KIT = 0.6;                            // extra room in holes that line up with the clear plate's holes (they are known to +/-0.5 mm)
NUT_M3_AF = 5.5; NUT_M3_T = 2.5;        // MEASURED: the M3 nut: across its flats, and its thickness
NUT_M25_AF = 5.0; NUT_M25_T = 2.0;      // MEASURED
NUT_M2_AF = 4.0; NUT_M2_T = 1.6;
NUT_G = 0.37;                           // MEASURED: the weight of one M3 nut in grams
// The screw kit (row 17 of the parts list, B0FF4T2HMJ): Phillips pan-head screws only, 25 of each length, and 100 nuts of each size
KIT = [["M2",[6,8,10,12]],["M2.5",[6,8,12,16]],["M3",[8,12,16,20]]];
KIT_PER_LEN = 25; KIT_NUTS = 100;
SUPPLIED = ["US_HORN"];                 // screws that come with a part you buy
PAN_M3_K = 2.4;  PAN_M3_DK = 5.6;       // the pan heads in the kit: height and diameter
PAN_M25_K = 2.0; PAN_M25_DK = 5.0;
PAN_M2_K = 1.6;  PAN_M2_DK = 4.0;
CB_ADD_D = 0.6; CB_ADD_H = 0.3;         // a counterbore (a recess for a screw head) is the head + 0.6 wide and + 0.3 deep
CB_M3_D = PAN_M3_DK + CB_ADD_D;   CB_M3_H = PAN_M3_K + CB_ADD_H;     // 6.2 x 2.7
CB_M25_D = PAN_M25_DK + CB_ADD_D; CB_M25_H = PAN_M25_K + CB_ADD_H;   // 5.6 x 2.3
CB_M2_D = PAN_M2_DK + CB_ADD_D;   CB_M2_H = PAN_M2_K + CB_ADD_H;     // 4.6 x 1.9
DRV_D = 7.0;                            // a Phillips #1 screwdriver: 7 across the shaft, 5 across the tip
EPS = 1e-6;
function kit_min(sz, need) = let(c=[for(k=KIT) if(k[0]==sz) for(x=k[1]) if(x>=need-EPS) x]) len(c)>0 ? min(c) : undef;

// ================= the look =================
R_TOP = 1.2;   // every top edge is rounded with this radius
R_V   = 3.0;   // the usual radius of the corners seen from above

// ================= fixed reference points ("datums") =================
PT = plate_top;  PB = plate_top - plate_t;      // the top and the underside of the clear plate
BODY_IN = 1.5;   BODY_HW = half_w - BODY_IN;    // the body stays 1.5 inside the plate's edge: 47.8 to each side
BODY_X0 = -73.5;                                // the rear end of the body
WALL = 2.5;                                     // the outside walls
REAR_X1 = 24.0;                                 // the roof covers the body behind this; the sensor module sits in front of it
FLOOR_TOP = 53.5;                               // the top of the floor, where the power bank rests (clear of the motor bracket tongues)
BANK_X1 = 101.5;  BANK_X0 = BANK_X1 - BANK[0] - 2*T_SLIDE;   // the bank's space: from -42.1 to 101.5. Its USB end faces the rear,
                                                // where its cable has room under the Pi (it slides in from the rear)
BANK_HY = BANK[1]/2 + T_SLIDE;                  // 34.3
BANK_PORT_Y0 = 8.0;                             // the bank's USB port is on its +Y side: the cable needs the room from here to the bank's edge
BANK_Z0 = FLOOR_TOP;  BANK_Z1 = BANK_Z0 + BANK[2];   // 53.5 to 68.5
IN_W = 2.0;  IN_Y1 = BANK_HY + IN_W;            // the walls each side of the bank, from 34.3 to 36.3
GUIDE_TOP = 67.0;                               // the top of those walls
CH_Y1 = BODY_HW - WALL;                         // 45.3: the wiring channels run between 36.3 and 45.3 on each side
MOD_Z0 = 70.0;  MP_T = 3.0;  MOD_Z1 = MOD_Z0 + MP_T;   // the module plate: its underside rests on the walls at 70; its top is 73
Z_PLANE = MOD_Z1 + ld_optic_h;                  // 101.0: the height of the scanning level (the LD19 sits on the module plate)
AXIS_X = 83.5;                                  // both sensors turn about this axis
ORBIT_R = 40.0;                                 // from the axis to the faces of the HC-SR04's transducers
ROOF_Z0 = 93.0;  ROOF_Z1 = 95.5;                // the roof
WALL_TOP = ROOF_Z0;                             // the outside walls behind REAR_X1 reach the roof
// The Raspberry Pi hangs upside down under the roof: its parts face down, its microSD end faces the rear
PI_X0 = -65.8;  PI_Y_GPIO = -41;  PI_Y_USBC = PI_Y_GPIO + pi_pcb[1];   // its rear end, its pin-header edge (-41) and its USB-C edge (15)
PI_Z1 = 91.0;  PI_Z0 = PI_Z1 - PI_PCB;          // the board, 89.5 to 91.0
PI_HOLES = [for(x=[3.5, 61.5]) for(y=[3.5, 52.5]) [PI_X0 + x, PI_Y_USBC - y]];
PI_HDR = [PI_X0 + 7.1, PI_X0 + 57.9, PI_Y_USBC - 55.04, PI_Y_USBC - 49.96];   // the 40-pin header's jumper housings: X from, X to, Y from, Y to
PI_USBC_X = PI_X0 + 11.2;
SD_Y = PI_Y_USBC - 28;                          // the middle of the microSD card, at the Pi's rear end
assert(FLOOR_TOP >= PT + tongue_up + 1.0, "the bank would sit on the motor bracket tongues");
assert(MOD_Z0 - BANK_Z1 >= 1.5, "the module plate is within 1.5 of the power bank");
assert(PI_Z0 - pi_tall - BANK_Z1 >= 5.0, "the Pi's sockets are within 5 of the power bank");
assert(ROOF_Z1 <= Z_PLANE - 5.5, "the roof reaches the band the sensors see");

// ================= worked out from the above =================
// The ultrasonic head
HC_PF   = ORBIT_R - us_can_h;                   // 28.0: from the axis to the front face of the HC-SR04's board
HC_PB   = HC_PF - us_pcb[2];                    // 26.4: its back face
HC_BK   = 2.5;                                  // the carrier's back plate
HC_X0   = HC_PB - 0.4 - us_back_h - HC_BK;      // 19.6: the back of the carrier
HC_LIP  = HC_PF + T_SNUG + 1.2;                 // 29.35: the front of the side posts
HC_HW   = us_pcb[0]/2 + T_SNUG;                 // 22.65: half the width of the board channel
HC_W    = HC_HW + 1.85;                         // 24.5
HC_IN   = us_can_cc/2 + us_can_d/2 + 0.5;       // 21.5: the side posts stay clear of the cans
HC_FLOOR = 0.8;
Z_HCB   = Z_PLANE - us_can_z;                   // 91.0: the bottom edge of the HC-SR04
HC_TOP  = Z_HCB + us_pcb[1];                    // 111.0: its top edge, with the pins
Z_HEAD0 = Z_HCB - HC_FLOOR;                     // 90.2: the lowest point of the turning head
SONAR_SWEPT_R = norm([HC_PF + us_can_h, us_can_cc/2 + us_can_d/2]);   // 45.18: the circle the transducer cans sweep
// The gears and the servo
GEAR_M = 1; Z_ROTOR = 33; Z_PINION = 27;
CD = GEAR_M*(Z_ROTOR + Z_PINION)/2;             // 30
PIN_PHASE = 180 - (floor(Z_PINION/2) + 0.5)*360/Z_PINION;   // turns the small gear so a gap between its teeth faces the head's tooth at 0 degrees
SV_X = AXIS_X + CD;                             // 113.5: the servo sits in front of the head
Z_PIN1 = Z_HEAD0 - 1.5;                         // 88.7: the top of the small gear
Z_PIN0 = Z_PIN1 - 3.5;                          // 85.2
SV_TOP = Z_PIN1 - 0.5 - horn_top_h;             // 78.2: the top of the servo case
SV_BOT = SV_TOP - sv_h;                         // 55.2
SV_FL_Z = SV_BOT + sv_flange_z;                 // 71.2: the flange rests here, on a shelf in the module plate
SV_YC = -(sv_l/2 - sv_shaft_end);               // -6.4: the middle of the servo body (its shaft is at Y = 0)
Z_THRUST = 81.0;  Z_GEAR0 = Z_THRUST + 1.5;  Z_GEAR1 = Z_PIN1;      // the head's disc sits on the collar at 81
Z_COLTOP = 102.0;                               // the top of the journal, where the slip ring's flange sits
Z_SRTOP  = Z_COLTOP + sr_flange_t + sr_boss_h;  // 104.5: the top of the slip ring's turning head
SRC_D    = sr_flange_d + 2*1.0;                 // 26: the room round the slip ring's flange
SRC_Z1   = Z_COLTOP + sr_flange_t + PAN_M3_K + 1.0;   // 106.9: 1.0 above the flange screws' heads
RN_Z     = SRC_Z1 + 1.4;                        // 108.3: where the head's neck narrows
SR_HR    = sr_flange_d/2 - sr_flange_edge - sr_flange_hole_d/2;   // 8.9: the radius of the flange's 3 holes
SRW_D    = sr_d + 0.5;                          // the bore the slip ring's body hangs in
ST_BORE  = 8.6;  ST_EX_W = W_STATOR[0] + 2*W_CLR;  ST_EX_H = 4.0;   // the fixed-side wires: the bore and the exit
RB       = 24.4 + 2*T_BEAR;                     // the bore of the turning head, on the 24.4 journal
NECK_R   = 15.0;                                // the rotor's neck, which the head clips onto
Z_HUBTOP = 128.5;  Z_CHIP = Z_HUBTOP + as_gap;  Z_ASB0 = Z_CHIP + 1.5;   // the magnet, the chip, and the underside of the AS5600 board
Z_ARM0 = Z_ASB0 + 2.0;  Z_ARM1 = Z_ARM0 + 14;   // the gantry's arm, 14 deep
RW_Z0 = HC_TOP + 0.5;  RW_Z1 = RW_Z0 + W_ROTOR[1] + 2*W_CLR;   // the exit for the turning wires, just above the HC-SR04
RW_HW = W_ROTOR[0]/2 + W_CLR;
GRV_Z = 105.5;                                  // the groove the head clips into
// The gantry (it holds the AS5600 over the head; its 5-wide neck is the only thing in the sensors' band)
POST_X0 = AXIS_X - 58.5;  POST_X1 = AXIS_X - 49;   // 25.0 to 34.5: behind the head
NECK_X1 = AXIS_X - 52;                           // 31.5: the neck's front, set back so the cans clear it with us_extender fitted
GT_Y0 = -2.5;  NECK_W = 5.0;  GT_FOOT_W = 22.0; // the gantry prints lying on its Y = -2.5 face
GT_Z0 = 80.0;  GT_Z1 = 87.0;                    // the gantry's foot sits on the post that is part of us_base
NECK_Z0 = GT_Z1;  NECK_Z1 = Z_PLANE + 15;
GT_SCR = [[27.0, 15.5], [32.5, 15.5]];          // two M3 x 16 screws hold the foot to the post
// The jumper-wire dock (on the body) and socket (on each module). Both hold 2 x 6 housings standing up.
// The dock holds male housings with their pins up; the module's socket holds female housings, which land on the pins
// as the module drops on. The housings slide into each one from its rear end, past a small bump.
DK_CX = 6*DP + 0.4;  DK_CY = 2*DP + 0.4;  DK_W = 1.6;   // the pocket (15.64 x 5.48) and its walls
DK_X0 = 27.0;  DK_X1 = DK_X0 + DK_CX + 2*DK_W;  DK_Y = -40.0;
DK_HSG0 = 55.2;  DK_HSG1 = DK_HSG0 + dp_len;   // the dock's male housings: 55.2 to 69.2
DK_TOP = DK_HSG1 + 0.6;                         // a 0.6 comb over them, with two slots for the two rows of pins
PIN_TOP = DK_HSG1 + dp_pin;                     // 75.2: the tips of the pins
SK_HSG0 = MOD_Z0 + 0.6;  SK_HSG1 = SK_HSG0 + dp_len;   // the socket's female housings: 70.6 to 84.6
SK_TOP = SK_HSG1 + 0.8;
DK_ROWS = [DK_Y - DP/2, DK_Y + DP/2];
DK_COLS = [for(i=[0:5]) DK_X0 + DK_W + 0.2 + DP/2 + i*DP];
// Locating: two pins on the body go into two holes in the module plate. Two springy clips on the body hold it down: one at
// the front, which hooks over the plate's front edge, and one beside the wiring dock, which hooks through a slot in the plate.
PIN_D = 4.0;  PIN_H = 5.5;
LOC_PINS = [[30.0, 41.0], [108.0, 41.0]];
RC_X = [DK_X1+1.16, DK_X1+3.16];  RC_Y = [DK_Y-3, DK_Y+3];  RC_Z0 = 58.0;   // the rear clip: 2 thick, 6 wide, bending from z 58
RC_SLOT = [RC_X[0]-0.3, RC_X[1]+1.4];                                    // its slot in the module plate (X from, X to)
FRONT_IN = x_front - BODY_IN - WALL;            // 126.0: the inside face of the body's front wall, on the centre line
CATCH_HW = 6.0;  CATCH_Z0 = 52.0;  CATCH_Z1 = MOD_Z1 + 2.0;   // the clip: 12 wide, bending from z 52
// The kit's holes that hold the base down (each is a screw from the top of the body, through the plate, into a nut in the undertray)
SB = [ // [x, y, size, the thickness the body's part has at the hole]
  [-20.5,  24.1, "M2.5"], [-20.5, -24.1, "M2.5"],   // K6 pair
  [-34.8,  42.5, "M2.5"], [-34.8, -42.5, "M2.5"],   // K7 pair
  [ 16.3,   0.0, "M2.5"],                           // C1
  [-14.8,   0.0, "M2"],                             // C3
  [ 85.6,  39.5, "M3"],   [ 85.6, -39.5, "M3"]];    // the middle slot of each set of three beside the caster
function hd(sz)  = sz=="M3" ? H_M3 : sz=="M2.5" ? H_M25 : H_M2;
function cbd(sz) = sz=="M3" ? CB_M3_D : sz=="M2.5" ? CB_M25_D : CB_M2_D;
function cbh(sz) = sz=="M3" ? CB_M3_H : sz=="M2.5" ? CB_M25_H : CB_M2_H;
function naf(sz) = sz=="M3" ? NUT_M3_AF : sz=="M2.5" ? NUT_M25_AF : NUT_M2_AF;
function nt(sz)  = sz=="M3" ? NUT_M3_T : sz=="M2.5" ? NUT_M25_T : NUT_M2_T;
function pil(sz) = sz=="M3" ? P_M3 : sz=="M2.5" ? P_M25 : P_M2;
ROOF_SCR = [[-63, 44.6], [-63, -44.6], [-10, 44.6], [-10, -44.6]];   // (the front pair stays clear of the dock's loading path)   // four M2.5 x 8 screws hold the roof on
ROOF_BOSS_Z = WALL_TOP - 1.5;                   // the bosses in the body stop 1.5 under the roof; the roof has its own 1.5 bosses
// The undertray
UT_Z1 = PB;                                     // its top face is against the plate's underside
CG_X1i = -24.3;  CG_X0i = CG_X1i - (batt[0] + 2*T_SLIDE);   // the battery holder's space: -64.9 to -24.3
CG_HYi = batt[1]/2 + T_SLIDE;  CG_W = 2.0;
CG_Z0 = UT_Z1 - 0.5 - batt[2] - 2.0;            // 23.5: the bottom of the cage, with the snap bumps under the holder
BATT_Z0 = CG_Z0 + 2.0;                          // 25.5: the underside of the holder
SPINE_Z0 = UT_Z1 - 6;                           // the spine is 6 deep
FR_Z0 = UT_Z1 - 4;                              // the two arms at the front of the undertray are 4 deep
// The L298N motor driver lies over the rear of the power bank, parts down, with its heat sink hanging behind the bank. It sits on
// four posts on a ring tray that rests on the bank. The tray is its own printed part, and the body and roof are not changed for it.
LB_X0 = -65.5;  LB_Y0 = -34.0;                  // the board's rear corner on the -Y side: its heat sink end is toward the rear
L298_Z0 = BANK_Z1 + l298_low;                   // 84.5: the underside of the board; its parts hang 16 below it, down onto the bank
L298_Z1 = L298_Z0 + 1.6;                        // the board's top face, where the screw heads are
L298_HOLES = [for(i=[0,1]) for(j=[0,1]) [LB_X0 + (l298_sq - l298_hole)/2 + i*l298_hole, LB_Y0 + (l298_sq - l298_hole)/2 + j*l298_hole]];
LT_Z0 = GUIDE_TOP;  LT_Z1 = BANK_Z1 + 2.0;  LT_T = LT_Z1 - LT_Z0;   // the ring tray: its top is 2 above the bank; it is 3.5 thick, with a recess in its underside over the bank
LT_R = 5.0;                                     // the ring is this wide outside the board's edge
IMU_X = 3.0;                                    // the GY-521, upside down under the spine, near the axle
IMU_PAD_Z0 = SPINE_Z0 - 2.5;
IMU_HX = IMU_X - imu_pcb[1]/2 + imu_hole_off;
IMU_Z1 = IMU_PAD_Z0;  IMU_Z0 = IMU_Z1 - 1.6;
SW_X = [-74.4, -67.2];                          // the on/off switch's clip, behind the battery cage
assert(imu_hole_d >= 3.0 && l298_hole_d >= 3.0, "the GY-521 and L298N take M3");

// ================= building blocks =================
module rr(x0,x1,y0,y1,r=R_V){ rc = max(0.01, min(r, (x1-x0)/2-0.01, (y1-y0)/2-0.01));
  translate([x0+rc,y0+rc]) offset(r=rc) square([x1-x0-2*rc, y1-y0-2*rc]); }
// A solid pulled up from a flat shape, h tall, with its top edge rounded (radius rt) and a small bevel on its bottom edge (cb)
module solid(h, rt=R_TOP, cb=0){
  rt2 = max(0, min(rt, h - cb - 0.2)); n = 4;
  if (cb > 0) linear_extrude(cb + E) offset(delta=-cb) children();
  translate([0,0,cb]) linear_extrude(h - rt2 - cb + (rt2 > 0 ? E : 0)) children();
  if (rt2 > 0) for(i=[0:n-1]) let(a1=(i+1)*90/n, z0=h-rt2+rt2*sin(i*90/n), z1=h-rt2+rt2*sin(a1))
    translate([0,0,z0]) linear_extrude(z1 - z0 + (i < n-1 ? E : 0)) offset(delta=-rt2*(1-cos(a1))) children();
}
module slab(x0,x1,y0,y1,z0,z1,r=R_V,rt=R_TOP){ translate([0,0,z0]) solid(z1-z0, rt) rr(x0,x1,y0,y1,r); }
module box(x0,x1,y0,y1,z0,z1){ translate([min(x0,x1),min(y0,y1),min(z0,z1)]) cube([abs(x1-x0),abs(y1-y0),abs(z1-z0)]); }
module cyl(x,y,z0,z1,d,fn=0){ translate([x,y,z0]) if (fn > 0) cylinder(d=d,h=z1-z0,$fn=fn); else cylinder(d=d,h=z1-z0); }
module hole(x,y,z0,z1,d){ cyl(x,y,z0-E,z1+E,d,32); }
module nutp(x,y,z0,h,sz){ translate([x,y,z0]) cylinder(d=(naf(sz)+2*T_SNUG)/cos(30),h=h,$fn=6); }   // a pocket for a nut; its flats face +-Y
module ring2d(w){ difference(){ children(); offset(delta=-w) children(); } }
// A straight-toothed gear with the standard tooth curve (involute). Each tooth is thinned by GEAR_BL/2.
function invd(a) = tan(a)*180/PI - a;
function gpt(r,a) = [r*cos(a), r*sin(a)];
function gpsi(hp,rb,r) = hp - invd(acos(min(1,rb/r)));
module gear2d(z,m,bore){
  rp=m*z/2; rb=rp*cos(GEAR_PA); ra=rp+m; rf=rp-(1+GEAR_CL)*m; t=360/z; r0=max(rb,rf);
  hp=(PI*m/2-GEAR_BL/2)/(2*rp)*180/PI + invd(GEAR_PA);
  rs=[for(k=[0:6]) r0+(ra-r0)*k/6];
  difference(){
    polygon([for(i=[0:z-1]) let(c=i*t) each concat(
      [gpt(rf, c-gpsi(hp,rb,r0))],
      [for(r=rs) gpt(r, c-gpsi(hp,rb,r))],
      [for(k=[6:-1:0]) gpt(rs[k], c+gpsi(hp,rb,rs[k]))],
      [gpt(rf, c+gpsi(hp,rb,r0))])]);
    circle(d=bore);
  }
}

// ================= THE BODY =================
// Seen from above, the body is the clear plate's shape, 1.5 smaller all round, and never wider than the plate's middle.
module body2d(){ intersection(){ offset(delta=-BODY_IN) outline(); translate([BODY_X0,-BODY_HW]) square([x_front-BODY_X0+5, 2*BODY_HW]); } }
module front2d(){ intersection(){ body2d(); translate([REAR_X1,-60]) square([200,120]); } }
module rear2d(){ intersection(){ body2d(); translate([BODY_X0-1,-60]) square([REAR_X1-BODY_X0+1,120]); } }
// The floor under the power bank: it rests on the plate, with windows over the motor bracket tongues and to save plastic
FLOOR_WIN = [[-69,-49],[-40,-27],[-9,9],[36,66],[72,93]];   // [X from, X to] of each pair of windows, at |Y| from 3.5 to 29
module floor2d(){
  difference(){
    intersection(){ body2d(); translate([BODY_X0,-IN_Y1-0.5]) square([BANK_X1+2.0-BODY_X0, 2*IN_Y1+1.0]); }
    for(s=[1,-1]) translate([tongue_x[0]-1.5, s>0 ? bracket_y0-1.5 : -(bracket_y0+3+1.5)]) square([tongue_x[1]-tongue_x[0]+3, 3+3]);   // the bracket tongues
    for(w=FLOOR_WIN) for(s=[1,-1]) translate([w[0], s>0 ? 3.5 : -29]) offset(r=3) offset(delta=-3) square([w[1]-w[0], 25.5]);
  }
}
module body(){
  difference(){
    union(){
      // the floor, and the outside walls: up to the roof behind REAR_X1, up to the module plate in front of it
      translate([0,0,PT]) linear_extrude(FLOOR_TOP-PT) floor2d();
      translate([0,0,PT]) solid(WALL_TOP-PT) intersection(){ ring2d(WALL) body2d(); rear2d(); }
      translate([0,0,PT]) solid(MOD_Z0-PT, 0.6) intersection(){ ring2d(WALL) body2d(); front2d(); }
      // the front panel of the part under the roof: it closes the space over the Pi and carries the roof's front edge
      intersection(){ box(REAR_X1-2.0, REAR_X1, -BODY_HW, BODY_HW, MOD_Z0, WALL_TOP); translate([0,0,PT]) linear_extrude(WALL_TOP-PT) body2d(); }
      // the walls each side of the bank, with a front stop at each corner
      for(s=[1,-1]) box(-70, BANK_X1+0.5, s>0 ? BANK_HY : -IN_Y1, s>0 ? IN_Y1 : -BANK_HY, PT, GUIDE_TOP);
      for(s=[1,-1]) box(BANK_X1, BANK_X1+2.5, s>0 ? 30.5 : -IN_Y1-0.3, s>0 ? IN_Y1+0.3 : -30.5, PT, GUIDE_TOP);
      // a low ridge behind the bank: it slides in over it and drops behind it
      translate([BANK_X0-1.0, -20, FLOOR_TOP-E]) rotate([90,0,0]) translate([0,0,-40]) linear_extrude(40)
        polygon([[0,0],[1.0,0],[1.0,0.9],[0.55,0.9]]);
      // ties across the wiring channels, high up so the wires pass under them
      for(x=[-48,-10,60]) for(s=[1,-1]) box(x-2, x+2, s>0 ? IN_Y1-E : -CH_Y1-E, s>0 ? CH_Y1+E : -IN_Y1+E, GUIDE_TOP-3, GUIDE_TOP);
      // pads round the screws that hold the base down
      for(b=SB) if (abs(b[1]) > IN_Y1) hull(){ cyl(b[0],b[1],PT,FLOOR_TOP,10); box(b[0]-5,b[0]+5,b[1],b[1]+sign(b[1])*(CH_Y1-abs(b[1])+0.5),PT,FLOOR_TOP); }
      // the bosses for the roof screws
      for(p=ROOF_SCR) intersection(){ cyl(p[0],p[1],PT,ROOF_BOSS_Z,6); linear_extrude(200) body2d(); }
      // the jumper-wire dock, in the -Y channel, with the rear clip in front of it
      dock_body();
      rear_clip();
      // the locating pins' bosses: the rear one hangs from the outside wall, so the wires in the channel pass under it
      intersection(){ hull(){ cyl(LOC_PINS[1][0],LOC_PINS[1][1],PT,MOD_Z0,8); box(LOC_PINS[1][0]-4,LOC_PINS[1][0]+4,LOC_PINS[1][1],CH_Y1+1,PT,MOD_Z0); }
                      translate([0,0,PT]) linear_extrude(MOD_Z0-PT) body2d(); }
      hull(){ cyl(LOC_PINS[0][0],LOC_PINS[0][1],MOD_Z0-6,MOD_Z0,7); box(LOC_PINS[0][0]-3.5,LOC_PINS[0][0]+3.5,LOC_PINS[0][1],CH_Y1+E,MOD_Z0-6,MOD_Z0);
              box(LOC_PINS[0][0]-3.5,LOC_PINS[0][0]+3.5,CH_Y1-E,CH_Y1,MOD_Z0-6-(CH_Y1-LOC_PINS[0][1]+3.5),MOD_Z0); }
      for(p=LOC_PINS) loc_pin(p);
      // the clip at the front: it springs forward as the module's plate passes, then hooks over its front edge
      catch_hook();
    }
    // the holes for the screws that hold the base down, each with its head sunk below the top of the floor or pad
    for(b=SB){ hole(b[0],b[1],PT-O,FLOOR_TOP+O,hd(b[2])+H_KIT); cyl(b[0],b[1],FLOOR_TOP-cbh(b[2]),FLOOR_TOP+O,cbd(b[2])+H_KIT,32); }
    // the rear panel: a slot the bank slides in through, and a notch to reach the Pi's microSD card
    translate([BODY_X0-1, -BANK_HY-0.3, FLOOR_TOP-E]) cube([7, 2*BANK_HY+0.6, BANK_Z1+1.0-FLOOR_TOP+E]);
    translate([BODY_X0-1, SD_Y-7, PI_Z0-3]) cube([7, 14, WALL_TOP-PI_Z0+3+O]);
    // grooves in the outside walls, so a screwdriver reaches the screws in the wiring channels
    for(b=SB) if (abs(b[1]) > IN_Y1 && b[0] < 0) box(b[0]-3.8, b[0]+3.8, sign(b[1])*(CH_Y1-0.2), sign(b[1])*(abs(b[1])+3.8), FLOOR_TOP+8, WALL_TOP+O);
    // gaps in the bank's side walls beside the screws next to it, for the screwdriver
    for(b=SB) if (abs(b[1]) > IN_Y1 && b[0] > 50) box(b[0]-4, b[0]+4, sign(b[1])*(BANK_HY-O), sign(b[1])*(IN_Y1+O), FLOOR_TOP, GUIDE_TOP+O);
    // small M2.5 holes for the roof screws
    for(p=ROOF_SCR) hole(p[0],p[1],ROOF_BOSS_Z-8,ROOF_BOSS_Z+O,P_M25);
    // the clip is cut free from the front wall by two slits
    for(s=[1,-1]) box(FRONT_IN-4, x_front, s>0 ? CATCH_HW : -CATCH_HW-1.0, s>0 ? CATCH_HW+1.0 : -CATCH_HW, CATCH_Z0, MOD_Z0+O);
    // pockets over the caster's four screw heads (in the floor, and in the front wall)
    for(h=[HOLES_PAIRED[0], HOLES_PAIRED[1]]) for(s=[1,-1]) cyl(h[0],s*h[1],PT-O,PT+2.6,8);
    dock_cuts();
  }
}
module loc_pin(p){ cyl(p[0],p[1],MOD_Z0-E,MOD_Z0+PIN_H-1.2,PIN_D); translate([p[0],p[1],MOD_Z0+PIN_H-1.2-E]) cylinder(d1=PIN_D,d2=PIN_D-2,h=1.2); }
module catch_hook(){
  // the part of the front wall above the module plate's underside, and the hook on top
  intersection(){ translate([0,0,MOD_Z0-E]) linear_extrude(CATCH_Z1-MOD_Z0+E) intersection(){ ring2d(WALL) body2d(); translate([FRONT_IN-3,-CATCH_HW]) square([10,2*CATCH_HW]); }
                  box(FRONT_IN-3, x_front, -CATCH_HW, CATCH_HW, MOD_Z0-E, CATCH_Z1); }
  hull(){ box(FRONT_IN-1.6, FRONT_IN+0.5, -CATCH_HW, CATCH_HW, MOD_Z1+0.15, MOD_Z1+0.95);
          box(FRONT_IN, FRONT_IN+0.5, -CATCH_HW, CATCH_HW, CATCH_Z1-0.01, CATCH_Z1); }
}
module dock_body(){
  y0 = DK_Y - DK_CY/2 - DK_W;  y1 = DK_Y + DK_CY/2 + DK_W;
  box(DK_X0, DK_X1, y0, y1, PT, DK_TOP);
  box(DK_X1-E, RC_X[1], y0, y1, PT, RC_Z0);                               // the foot of the rear clip
}
// The rear clip: a springy tab that rises through the module plate's slot and hooks over the slot's rear edge.
// Push its top forward to let the module go.
module rear_clip(){
  box(RC_X[0], RC_X[1], RC_Y[0], RC_Y[1], RC_Z0-E, MOD_Z1+2.0);
  hull(){ box(RC_X[0]-1.2, RC_X[0]+E, RC_Y[0], RC_Y[1], MOD_Z1+0.15, MOD_Z1+0.95);
          box(RC_X[0]-0.01, RC_X[0]+E, RC_Y[0], RC_Y[1], MOD_Z1+2.0-0.01, MOD_Z1+2.0); }
}
module dock_cuts(){
  // the pocket for the 12 male housings, open at its rear end
  box(DK_X0-1, DK_X1-DK_W, DK_Y-DK_CY/2, DK_Y+DK_CY/2, DK_HSG0, DK_HSG1);
  // the comb over them: a slot for each row of pins, open at the rear end
  for(y=DK_ROWS) box(DK_X0-1, DK_X1-DK_W-0.4, y-0.5, y+0.5, DK_HSG1-0.3, DK_TOP+O);
  // under them, two slots for the wires and a narrow middle bar; the wires leave by the open rear end
  for(s=[1,-1]) box(DK_X0-1, DK_X1-DK_W, DK_Y + (s>0 ? 0.5 : -DK_CY/2+0.7), DK_Y + (s>0 ? DK_CY/2-0.7 : -0.5), PT-O, DK_HSG0+0.3);
  box(DK_X0-1, DK_X1-DK_W, DK_Y-DK_CY/2-0.3, DK_Y+DK_CY/2+0.3, PT-O, DK_HSG0-1.2);
}
// the small bump at the rear entrance of the dock and of each socket, which the housings snap past
module entry_bumps(x, z0, z1){ for(s=[1,-1]) translate([x, DK_Y + s*(DK_CY/2), z0]) rotate([0,0,s>0?180:0]) linear_extrude(z1-z0) polygon([[-0.6,0],[0.6,0],[0,-0.3]]); }

// ================= THE ROOF =================
// A flat lid. The Pi hangs under it on four short posts. Vents over the Pi's processor, and a notch over its microSD card.
module roof2d(){ difference(){ offset(r=1) offset(delta=-1) rear2d(); translate([BODY_X0-1, SD_Y-7]) offset(r=2) offset(delta=-2) square([PI_X0-BODY_X0+3, 14]); } }
module roof(){
  difference(){
    union(){
      translate([0,0,ROOF_Z0]) solid(ROOF_Z1-ROOF_Z0) roof2d();
      // a lip that drops 1.5 inside the walls, so the roof sits square
      translate([0,0,ROOF_Z0-1.5]) linear_extrude(1.5+E) difference(){
        intersection(){ offset(delta=-WALL-0.3) rear2d(); translate([-70,-60]) square([REAR_X1-8.5+70,120]); }
        offset(delta=-WALL-1.9) rear2d();
        for(p=ROOF_SCR) translate(p) circle(d=7);
        translate([PI_X0-1, PI_Y_GPIO-1]) square([pi_pcb[0]+2, pi_pcb[1]+2]); }
      for(p=PI_HOLES) cyl(p[0],p[1],PI_Z1,ROOF_Z0+E,6);
      for(p=ROOF_SCR) intersection(){ cyl(p[0],p[1],ROOF_BOSS_Z,ROOF_Z0+E,6); translate([0,0,ROOF_BOSS_Z-1]) linear_extrude(5) offset(delta=-WALL-0.3) rear2d(); }
    }
    for(p=concat(PI_HOLES, ROOF_SCR)) { hole(p[0],p[1],ROOF_BOSS_Z-1,ROOF_Z1+1,H_M25); cyl(p[0],p[1],ROOF_Z1-CB_M25_H,ROOF_Z1+O,CB_M25_D,32); }
    // vents over the Pi's processor
    for(i=[-3:3]) translate([PI_X0+29, PI_Y_USBC-32+i*4.5, ROOF_Z0-O]) linear_extrude(ROOF_Z1-ROOF_Z0+2*O) offset(r=1) square([30,0.4],center=true);
  }
}

// ================= THE UNDERTRAY =================
// It hangs under the clear plate: the battery cage behind the motors, a spine between them, and the motor driver's frame in front.
UT_ARM_X = 67.5;                                // where the spine ends and the two front arms start
module ut_frame2d(){
  for(s=[1,-1]) hull(){ translate([UT_ARM_X, s*12]) circle(r=4); translate([SB[6][0], s*abs(SB[6][1])]) circle(r=5); }
}
module undertray(){
  difference(){
    union(){
      // the battery cage
      difference(){ slab(CG_X0i-CG_W, CG_X1i+CG_W, -CG_HYi-CG_W, CG_HYi+CG_W, CG_Z0, UT_Z1, 3, 0);
                    box(CG_X0i, CG_X1i, -CG_HYi, CG_HYi, CG_Z0-O, UT_Z1+O); }
      // snap bumps under the holder's long edges
      for(s=[1,-1]) for(x=[-56,-44,-32]) translate([x-3, s*CG_HYi, CG_Z0]) rotate([90,0,90]) linear_extrude(6)
        polygon(s>0 ? [[0,0],[0,2.0],[-1.2,1.2+0.0]] : [[0,0],[0,2.0],[1.2,1.2]]);
      // the tabs for the K6 and K7 screws
      for(s=[1,-1]) slab(CG_X1i+CG_W-E, SB[0][0]+4, s*SB[0][1]-4, s*SB[0][1]+4, UT_Z1-3.5, UT_Z1, 2, 0);
      for(s=[1,-1]) slab(SB[2][0]-4, SB[2][0]+4, s>0 ? CG_HYi+CG_W-E : -abs(SB[2][1])-3.5, s>0 ? abs(SB[2][1])+3.5 : -CG_HYi-CG_W+E, UT_Z1-3.5, UT_Z1, 2, 0);
      // the spine, from the cage forward between the motors to the two front arms
      slab(CG_X1i+CG_W-E, UT_ARM_X+E, -9, 9, SPINE_Z0, UT_Z1, 2, 0);
      // the pads that hold the GY-521 turn sensor
      for(s=[1,-1]) cyl(IMU_HX, s*imu_hole_sp/2, IMU_PAD_Z0, SPINE_Z0+E, 6);
      // the two front arms, out to the screws beside the caster
      translate([0,0,FR_Z0]) linear_extrude(UT_Z1-FR_Z0) ut_frame2d();
      // the clip for the battery's on/off switch, behind the cage
      difference(){ box(SW_X[0]-1.6, CG_X0i-CG_W+E, -isw[0]/2-1.6, isw[0]/2+1.6, UT_Z1-isw[1]-2.1, UT_Z1);
                    box(SW_X[0], SW_X[1], -isw[0]/2-0.15, isw[0]/2+0.15, UT_Z1-isw[1]-2.1-O, UT_Z1-0.5);
                    for(s=[1,-1]) box(SW_X[0]+1.5, SW_X[1]-1.5, s>0 ? isw[0]/2 : -isw[0]/2-2, s>0 ? isw[0]/2+2 : -isw[0]/2, UT_Z1-isw[1]-2.1-O, UT_Z1-2); }
      // a snap bump under the switch's bottom edge
      translate([SW_X[0], 6, UT_Z1-isw[1]-0.5-1.6]) rotate([90,0,0]) linear_extrude(12) polygon([[0,0],[0.8,0.8],[0,1.6]]);
    }
    // the holes and nut pockets for the screws that hold the base down
    for(b=SB) { hole(b[0],b[1],UT_Z1-12,UT_Z1+O,hd(b[2])+H_KIT);
                nz0 = b[0] > 50 ? FR_Z0 : (abs(b[1]) < 5 ? SPINE_Z0 : UT_Z1-3.5);
                nutp(b[0],b[1],nz0-O,nt(b[2])+0.2+O,b[2]); }
    // notches for the battery leads, open at the bottom, in the front and rear walls of the cage
    for(x=[CG_X1i-O, CG_X0i-CG_W-O]) box(x, x+CG_W+2*O, -6, 6, CG_Z0-O, UT_Z1-6);
    // small holes for the GY-521 screws (they cut their own thread)
    for(s=[1,-1]) hole(IMU_HX,s*imu_hole_sp/2,IMU_PAD_Z0-O,UT_Z1-1.5,P_M3);
  }
}

// ================= THE DRIVER TRAY =================
// A ring that rests on the power bank, round the L298N's edge, with four posts that carry the board by its screw holes.
// The board's parts hang down through the ring (they are 16 tall, so the posts lift it that high); the heat sink hangs behind
// the bank. Behind the bank the ring's -Y side rests on the wall beside it (the ring is thick enough to reach it, and has a 1.5
// deep recess underneath where it lies on the bank).
module lt_outer2d(){ rr(LB_X0-LT_R, LB_X0+l298_sq+LT_R, LB_Y0-LT_R, LB_Y0+l298_sq+LT_R, 3); }
module lt_window2d(){ rr(LB_X0-0.5, LB_X0+l298_sq+0.5, LB_Y0-0.5, LB_Y0+l298_sq+0.5, 2); }
module driver_tray(){
  difference(){
    union(){
      translate([0,0,LT_Z0]) linear_extrude(LT_T) intersection(){ offset(delta=-WALL-0.6) body2d(); union(){ difference(){ lt_outer2d(); lt_window2d(); } for(p=L298_HOLES) hull(){ translate(p) circle(d=7); translate([p[0] + (p[0] < LB_X0+l298_sq/2 ? -6 : 6), p[1] + (p[1] < LB_Y0+l298_sq/2 ? -6 : 6)]) circle(d=2); } } }
      // the posts under the board's four screw holes
      for(p=L298_HOLES) cyl(p[0],p[1],LT_Z0,L298_Z0,7.0,48);
    }
    // the recess in the underside, where the ring lies on the power bank
    box(LB_X0-LT_R-1, BANK_X1, -BANK_HY+0.3, BANK_HY, LT_Z0-O, BANK_Z1+0.05);
    // the small holes for the screws: they cut their own thread in the posts
    for(p=L298_HOLES) hole(p[0],p[1],L298_Z0-6.4-1.0,L298_Z0+O,P_M3);
  }
}

// ================= THE MODULE PLATE (shared by both modules) =================
// It fills the body's outline in front of REAR_X1, rests on the body's walls, and has a notch for the front clip.
module mp2d(){ difference(){ intersection(){ offset(delta=-0.3) body2d(); translate([REAR_X1+0.3,-60]) square([200,120]); }
                             translate([FRONT_IN-0.5,-CATCH_HW-1]) square([10, 2*CATCH_HW+2]); } }
module module_plate(){
  translate([0,0,MOD_Z0]) solid(MP_T) mp2d();
  socket_body();
}
module socket_body(){ slab(DK_X0, DK_X1, DK_Y-DK_CY/2-DK_W, DK_Y+DK_CY/2+DK_W, MOD_Z1-E, SK_TOP, 1.5); }
module module_plate_cuts(){
  for(p=LOC_PINS) hole(p[0],p[1],MOD_Z0-O,MOD_Z1+O,PIN_D+2*T_SNUG);
  box(RC_SLOT[0], RC_SLOT[1], RC_Y[0]-0.4, RC_Y[1]+0.4, MOD_Z0-O, MOD_Z1+O);                    // the slot for the rear clip
  // the socket: a comb at the bottom with a slot for each row of pins, the pocket for 12 female housings, and a comb
  // on top with a slot for each row's wires. All are open at the rear end, where the housings slide in.
  // (they run back out through the plate's rear edge, so the housings can slide in from behind)
  for(y=DK_ROWS) box(REAR_X1-1, DK_X1-DK_W-0.4, y-0.5, y+0.5, MOD_Z0-O, SK_HSG0+0.3);
  box(REAR_X1-1, DK_X1-DK_W, DK_Y-DK_CY/2, DK_Y+DK_CY/2, SK_HSG0, SK_HSG1);
  for(y=DK_ROWS) box(REAR_X1-1, DK_X1-DK_W-0.4, y-0.8, y+0.8, SK_HSG1-0.3, SK_TOP+O);
}
// a loop on the top of a module for a cable tie (the tie passes under its bridge)
module tie_loop(x, y, a=0){ translate([x,y,MOD_Z1-E]) rotate([0,0,a]) difference(){ translate([-3,-2.5,0]) cube([6,5,4]); translate([-3.5,-1.6,-O]) cube([7,3.2,2.2]); } }

// ================= THE ULTRASONIC MODULE =================
module us_base(){
  difference(){
    union(){
      module_plate();
      cyl(AXIS_X,0,MOD_Z1-E,Z_THRUST,40);                       // the collar; its top is the face the head turns on
      cyl(AXIS_X,0,Z_THRUST-E,Z_COLTOP,24.4);                   // the journal (the stub the head turns on)
      slab(POST_X0, POST_X1, GT_Y0, GT_Y0+GT_FOOT_W, MOD_Z1-E, GT_Z0, 2, 0);   // the lower part of the gantry's post
      for(t=[[60,-22,-40],[96,-30,90],[40,-30,20],[30,8,90]]) tie_loop(t[0],t[1],t[2]);
    }
    module_plate_cuts();
    hole(AXIS_X,0,MOD_Z1-1.2,Z_COLTOP+1,ST_BORE);               // the bore for the slip ring's fixed-side wires
    box(AXIS_X-25,AXIS_X,-ST_EX_W/2,ST_EX_W/2,MOD_Z1+1.2,MOD_Z1+1.2+ST_EX_H);   // their exit, out of the back of the collar
    hole(AXIS_X,0,Z_COLTOP-sr_len-1.0,Z_COLTOP+1,SRW_D);        // the bore the slip ring's body hangs in
    for(k=[0:2]) hole(AXIS_X+SR_HR*cos(90+120*k),SR_HR*sin(90+120*k),Z_COLTOP-8,Z_COLTOP+1,P_M3);   // its 3 flange screws
    // the servo: its body hangs through the plate, its flange rests on a 1.2 shelf, and its cable comes up beside it
    box(SV_X-sv_w/2-0.5, SV_X+sv_w/2+0.5, SV_YC-sv_l/2-0.5, SV_YC+sv_l/2+0.5, MOD_Z0-O, MOD_Z1+O);
    box(SV_X-sv_w/2-0.5, SV_X+sv_w/2+0.5, SV_YC-sv_flange_span/2-0.5, SV_YC+sv_flange_span/2+0.5, SV_FL_Z, MOD_Z1+O);
    for(s=[-1,1]) hole(SV_X, SV_YC+s*sv_hole_sp/2, MOD_Z0-O, SV_FL_Z+O, H_M2);
    box(SV_X-4, SV_X+4, SV_YC-sv_flange_span/2-5, SV_YC-sv_flange_span/2-1.5, MOD_Z0-O, MOD_Z1+O);
    for(p=GT_SCR) hole(p[0],p[1],MOD_Z0+1.0,GT_Z0+O,P_M3);      // small holes for the gantry's two screws
  }
}
module us_gantry(){ // printed lying flat on its Y = -2.5 face
  difference(){
    union(){
      box(POST_X0, POST_X1, GT_Y0, GT_Y0+GT_FOOT_W, GT_Z0, GT_Z1);                   // the foot
      box(POST_X0, NECK_X1, GT_Y0, GT_Y0+NECK_W, GT_Z1-E, NECK_Z1+E);                // the neck: 5 wide where the sensors look
      box(POST_X0, POST_X1, GT_Y0, GT_Y0+9, NECK_Z1-E, Z_ARM1);
      box(POST_X0, AXIS_X+13, GT_Y0, GT_Y0+9, Z_ARM0, Z_ARM1);                        // the arm, 14 deep
      hull(){ box(POST_X1-E, POST_X1, GT_Y0, GT_Y0+9, Z_ARM0-8, Z_ARM0); box(POST_X1, POST_X1+8, GT_Y0, GT_Y0+9, Z_ARM0-E, Z_ARM0); }
      box(AXIS_X-11.5, AXIS_X+11.5, GT_Y0, GT_Y0+9, Z_ASB0+1.6, Z_ARM0+E);            // the pad for the AS5600
    }
    for(p=GT_SCR){ hole(p[0],p[1],GT_Z0-O,GT_Z1+O,H_M3); }
    for(x=[AXIS_X-as_hole_sp/2, AXIS_X+as_hole_sp/2]) hole(x,0,Z_ASB0,Z_ARM0+7,P_M3);
    box(POST_X0-E, POST_X0+2.2, -1.6, 1.6, GT_Z1, Z_ARM1-2);                          // a groove for the AS5600 cable, on the rear face
    for(x=[44:11:66]) box(x, x+8, GT_Y0-1, GT_Y0+10, Z_ARM0+3, Z_ARM1-3);             // windows to save plastic
  }
}
// The rotor: the disc it turns on, the big gear, and the neck and hub. The head clips onto the neck.
module us_rotor(){ // in the head's own frame (x along the HC-SR04's beam); printed upright, disc down
  union(){
    difference(){
      union(){
        cyl(0,0,Z_THRUST,Z_GEAR0,40);
        translate([0,0,Z_GEAR0-E]) linear_extrude(Z_GEAR1-Z_GEAR0) gear2d(Z_ROTOR,GEAR_M,20);
        cyl(0,0,Z_GEAR1-E,RN_Z,2*NECK_R);
        translate([0,0,RN_Z-E]) cylinder(r1=NECK_R,r2=11,h=4+2*E);
        cyl(0,0,RN_Z+4,Z_HUBTOP,22);
        box(-1.5, 1.5, -NECK_R-1.5, -NECK_R+0.2, Z_HEAD0, GRV_Z-1.0);               // the key that turns the head
      }
      hole(0,0,Z_THRUST-1,Z_COLTOP,RB);
      hole(0,0,Z_COLTOP-E,SRC_Z1,SRC_D);                        // room round the slip ring's flange and its screw heads
      hole(0,0,SRC_Z1-O,RW_Z1,8);                               // the chamber for the turning wires
      box(0,13,-RW_HW,RW_HW,RW_Z0,RW_Z1);                       // their exit, towards the HC-SR04
      // the groove the head's two fingers clip into
      translate([0,0,GRV_Z]) difference(){ cylinder(r=NECK_R+1,h=1.0); translate([0,0,-O]) cylinder(r=NECK_R-0.6,h=1.0+2*O); }
      // the magnet's pocket, with three ribs that grip it
      difference(){ hole(0,0,Z_HUBTOP-MAG_T-0.1,Z_HUBTOP+1,MAG_D+2*T_PRESS+0.3);
        for(a=[0,120,240]) rotate([0,0,a]) translate([MAG_D/2,-0.5,Z_HUBTOP-MAG_T-0.2]) cube([1,1,MAG_T+0.3]); }
    }
    // the drive tube: it sits on the slip ring's turning head, and the turning wires pass up through it, so it turns them
    difference(){ cyl(0,0,Z_SRTOP+0.1,SRC_Z1+E,sr_rot_d); hole(0,0,Z_SRTOP,SRC_Z1+2*E,sr_rot_d-4); }
  }
}
// The head: the carrier for the HC-SR04, the counterweight, and the tube that clips onto the rotor. Printed upright.
CW_X0 = -40;  CW_X1 = -22.4;  CW_HW = 15;  CW_TOP = Z_HEAD0 + 21.8;
CW_TX = [-35.5, -27.5];  CW_TY = 11.1;  CW_NMAX = 5;  CW_TRIM_L = 20;
CW_WELL_Z = CW_TOP - CW_NMAX*NUT_M3_T;
TUBE_R0 = NECK_R + T_SNUG;  TUBE_R1 = 18.0;  TUBE_Z1 = GRV_Z + 1.5;
module us_head(){
  difference(){
    union(){
      cyl(0,0,Z_HEAD0,TUBE_Z1,2*TUBE_R1);
      // the two clip fingers' lips, which drop into the rotor's groove
      for(a=[60,240]) rotate([0,0,a]) rotate_extrude(angle=60, $fn=120)
        polygon([[TUBE_R0+0.05,GRV_Z-0.5],[TUBE_R0-0.6,GRV_Z+0.1],[TUBE_R0-0.6,GRV_Z+0.9],[TUBE_R0+0.05,GRV_Z+1.25]]);
      // the carrier
      box(HC_X0, HC_X0+HC_BK, -HC_W, HC_W, Z_HEAD0, HC_TOP+3);                              // the back plate
      for(s=[1,-1]) box(HC_X0, HC_LIP, s>0?HC_IN:-HC_W, s>0?HC_W:-HC_IN, Z_HEAD0, HC_TOP+3);   // the side posts
      box(HC_X0, HC_LIP, -HC_W, HC_W, Z_HEAD0, Z_HCB);                                       // the floor
      for(s=[1,-1]) box(HC_PF+T_SNUG, HC_LIP, s>0?8:-HC_IN, s>0?HC_IN:-8, Z_HCB-E, Z_HCB+1.5);   // lips in front of the board's bottom edge
      box(TUBE_R1-1, HC_X0+E, -8, 8, Z_HEAD0, TUBE_Z1);                                       // joins the carrier to the tube
      // the counterweight
      box(CW_X0, CW_X1, -CW_HW, CW_HW, Z_HEAD0, CW_TOP);
      box(CW_X1-E, -TUBE_R1+1, -8, 8, Z_HEAD0, TUBE_Z1);
    }
    hole(0,0,Z_HEAD0-O,TUBE_Z1+O,2*TUBE_R0);
    box(-1.8, 1.8, -TUBE_R0-2.0, -TUBE_R0+1, Z_HEAD0-O, GRV_Z-0.5);                          // the slot for the rotor's key
    for(a=[60,120,240,300]) rotate([0,0,a]) translate([TUBE_R0-1, -0.5, Z_HEAD0+1.8]) cube([TUBE_R1-TUBE_R0+2, 1.0, 30]);   // the slits that free the fingers
    // the board's channel, open at the top, and the slits that let the side posts spring outward for its snaps
    box(HC_PB-T_SNUG, HC_PF+T_SNUG, -HC_HW, HC_HW, Z_HCB, HC_TOP+3+O);
    for(s=[1,-1]) box(HC_X0+HC_BK, HC_X0+HC_BK+1.0, s>0?HC_IN-O:-HC_W-O, s>0?HC_W+O:-HC_IN+O, Z_HCB+2, HC_TOP+3+O);
    // the counterweight's trim wells: an M3 x 20 bolt comes up from below through 1 to 5 nuts
    for(x=CW_TX) for(y=[-CW_TY,CW_TY]) { hole(x,y,Z_HEAD0-1,CW_WELL_Z+O,H_M3); cyl(x,y,Z_HEAD0-O,Z_HEAD0+CB_M3_H,CB_M3_D,32);
      translate([x,y,CW_WELL_Z]) cylinder(d=(NUT_M3_AF+2*T_SNUG)/cos(30),h=CW_TOP-CW_WELL_Z+O,$fn=6); }
  }
  // the snaps over the board's top corners (a slope on top, so the board pushes them aside on its way down)
  for(s=[1,-1]) translate([HC_PB, s*HC_HW, HC_TOP]) rotate([90,0,90]) linear_extrude(us_pcb[2]) polygon(s>0 ? [[0,0],[-0.6,0],[-0.6,0.6],[0,1.4]] : [[0,0],[0.6,0],[0.6,0.6],[0,1.4]]);
}

// ---- us_extender: an optional slot-on piece that holds the HC-SR04 tilted up by EXT_TILT ----
// Why: the board sits about 10 cm above the floor and its beam is about +-15 deg wide, so it hears the floor at the same
// range in every direction (rings in the scans). Tilting it back by about the beam's half-width lifts the beam off the floor.
// Shape: an upside-down V, seen from the side.
//   The left leg is a tongue shaped like the HC-SR04's board. It slides down into us_head's 1.9 mm channel, and the
//   head's snaps click over its shoulders.
//   The right leg leans back by EXT_TILT. It carries a 5.3 mm slot for the board (5 thick, chips on its back), open at the top, with a ledge under
//   the board, a rail behind each of its edges and a lip in front of each.
//   The legs meet at the top, behind the board's top edge. The middle of the tongue is cut away, so the parts on the
//   board's back fit inside the V. A foot under the ledge reaches the bed, so the piece prints upright on both legs.
// Where the board goes: in front of the tongue, low enough that its jumper housings pass under the gantry's arm, and
// just far enough forward that its top corners clear the head's side posts.
// Cost: the cans reach further out (EXT_SWEPT_R, about 50 mm, without the extender 45.2). The gantry's neck is set back
// to NECK_X1 to clear them, and the cans' circle passes the plate's front edge.
// Fitting the board: cans forward, slide it down the slot from above until it sits on the ledge.
// hardware/verify_us_extender.py checks it against the head, the rotor, the gantry and the board.
EXT_TILT     = 15;     // how far the board leans back
EXT_SXF      = 36.0;   // the slot's frame: where a bare 1.6 board's front-bottom edge would sit, from the spin axis
EXT_SZF      = 96.5;   // ... and its height. The rails behind the board are placed from here; they don't move.
EXT_T_TONGUE = 0.2;    // each side of the tongue in the old channel
EXT_GAP      = 0.2;    // from the head everywhere else
EXT_RAIL_T   = 2.4;    // the rails behind the board's edges
EXT_WALL     = 1.5;    // the walls beside its edges
EXT_LIP_T    = 1.2;    // the lips in front of its edges
EXT_LEDGE    = 1.6;    // the ledge under it
EXT_BOARD_T  = 5.0;    // MEASURED (Micah, 2026-12-06): the board is 5 thick at its edges, chips on its back within 0.5
                       // of both ends. The slot is this deep: its back (the rails) stays, its front (the lips) moves
                       // forward, so the board's front face, and the cans, sit EXT_U0 further along the beam.
EXT_WIDE     = 0.5;    // the slot is this much wider on each side than the board (1 mm in all, Micah 2026-12-06)
EXT_U0       = EXT_BOARD_T - us_pcb[2];   // 3.4: how far the board's front face sits in front of the slot's frame
EXT_XF       = EXT_SXF + EXT_U0*cos(EXT_TILT);   // 39.28: the board's front-bottom edge, from the spin axis
EXT_ZF       = EXT_SZF + EXT_U0*sin(EXT_TILT);   // 97.38: ... and its height
EXT_RAIL_V1  = 21.5;   // how far up the board the rails reach (it is 20 tall): their tops join the tongue's
EXT_SIDE_V1  = 16.5;   // how far up the board the walls and lips reach: above this they would meet the head's posts
EXT_BRIDGE_V1 = 7.5;   // the bridges from each rail out to its wall, behind the board's edge, stop here (same reason)
EXT_TOP      = 117.5;  // the top of the tongue's side strips, where the two legs meet
EXT_SIDE_Y0  = 18.5;   // the rails and the tongue's side strips stay outside the parts on the board's back (|y| <= 18)
EXT_BACK_U   = -5.9;   // the parts on the board's back reach 5.5 behind its front face; the tongue's middle stays behind this
EXT_FOOT     = 0.4;    // the chamfer on the bed edges, against elephant's foot
EXT_CAR_TOP  = HC_TOP + 3;            // 114: the top of the head's side posts and back plate
EXT_SNAP_IN  = HC_HW - 0.6;           // 22.05: how far in the head's snaps reach
EXT_SNAP_TOP = HC_TOP + 1.4;          // 112.4: the top of the snaps
EXT_CAN_Y    = HC_IN - EXT_GAP;       // 21.3: the lips stay outside the transducer cans
EXT_X0 = HC_PB - T_SNUG + EXT_T_TONGUE;  EXT_X1 = HC_PF + T_SNUG - EXT_T_TONGUE;   // the tongue: 26.45..27.95
EXT_YT = HC_HW - EXT_T_TONGUE;        // 22.45
EXT_YN = EXT_SNAP_IN - 0.2;           // 21.85: the neck, past the snaps
EXT_YO = HC_HW + EXT_WIDE + EXT_WALL; // 24.65: the outside of the walls (they move out with the wider slot)
// ... so the middle of the tongue ends where that plane meets the tongue's front face (flat, not a knife edge)
EXT_MID_TOP  = EXT_SZF + (EXT_BACK_U - (EXT_X1 - EXT_SXF)*cos(EXT_TILT))/sin(EXT_TILT);   // 103.7 (in the slot's frame: unchanged)
EXT_BEAM_Z = EXT_ZF + us_can_h*sin(EXT_TILT) + us_can_z*cos(EXT_TILT);   // 110.2: the beam's centre (Z_PLANE without it)
// the furthest point of the cans' front rims from the spin axis (the bottom of each rim swings out with the tilt)
EXT_SWEPT_R = max([for(p=[0:1:359]) norm([EXT_XF + us_can_h*cos(EXT_TILT) - (us_can_z + us_can_d/2*sin(p))*sin(EXT_TILT),
                                           us_can_cc/2 + us_can_d/2*cos(p)])]);
// the board's own frame: u along the beam from its front face, v up the board from its bottom edge
// the slot's frame: u along the beam from where a bare board's front face would be, v up the board from its bottom edge
module ext_place(){ c = cos(EXT_TILT); s = sin(EXT_TILT); multmatrix([[c,0,-s,EXT_SXF],[0,1,0,0],[s,0,c,EXT_SZF],[0,0,0,1]]) children(); }
module ext_lbox(u0,u1,y0,y1,v0,v1){ ext_place() box(u0,u1,y0,y1,v0,v1); }
module ext_tongue(){ // the left leg
  F = EXT_FOOT;
  difference(){
    union(){
      hull(){ box(EXT_X0+F, EXT_X1-F, -EXT_YT+F, EXT_YT-F, Z_HCB, Z_HCB+0.01); box(EXT_X0, EXT_X1, -EXT_YT, EXT_YT, Z_HCB+F, Z_HCB+F+0.01); }
      box(EXT_X0, EXT_X1, -EXT_YT, EXT_YT, Z_HCB+F, HC_TOP-0.15);
      box(EXT_X0, EXT_X1, -EXT_YN, EXT_YN, HC_TOP-0.2, EXT_SNAP_TOP+0.2);                 // the neck, past the snaps
      hull(){ box(EXT_X0, EXT_X1, -EXT_YN, EXT_YN, EXT_SNAP_TOP+0.2, EXT_SNAP_TOP+0.21);   // wide again above them, by a 45-deg step
              box(EXT_X0, EXT_X1, -EXT_YT, EXT_YT, EXT_SNAP_TOP+0.8, EXT_SNAP_TOP+0.81); }
      box(EXT_X0, EXT_X1, -EXT_YT, EXT_YT, EXT_SNAP_TOP+0.8, EXT_TOP);                     // up to where the legs meet
    }
    box(-60, 60, -EXT_SIDE_Y0, EXT_SIDE_Y0, EXT_MID_TOP, 200);                            // room for the parts on the board's back
  }
}
module ext_leg(){ // the right leg: the slot for the board, in the board's own frame
  hw = us_pcb[0]/2 + EXT_WIDE;  t = T_SNUG;  F = EXT_FOOT;  c = cos(EXT_TILT);  s = sin(EXT_TILT);
  ub = -us_pcb[2] - t - EXT_RAIL_T;  uc = -us_pcb[2] - t;               // the rails and the slot's back: where they were
  un = EXT_U0 + t;  uf = un + EXT_LIP_T;                                 // the slot's front, and the lips', moved forward
  xb = EXT_SXF + ub*c + EXT_LEDGE*s;  xf = EXT_SXF + uf*c + EXT_LEDGE*s;                  // the ledge's underside, back and front
  difference(){
    union(){
      for(sg=[1,-1]){
        ext_lbox(ub, uc+E, sg*EXT_SIDE_Y0, sg*EXT_CAN_Y, -EXT_LEDGE, EXT_RAIL_V1);        // the rail behind the edge (between the posts)
        ext_lbox(ub, uc+E, sg*(EXT_CAN_Y-E), sg*EXT_YO, -EXT_LEDGE, EXT_BRIDGE_V1);       // the bridge out to the wall
        ext_lbox(uc-E, uf, sg*(hw+t), sg*EXT_YO, -EXT_LEDGE, EXT_SIDE_V1);                // the wall beside the edge
        ext_lbox(un-E, uf, sg*EXT_CAN_Y, sg*EXT_YO, -EXT_LEDGE, EXT_SIDE_V1);             // the lip in front of it
      }
      ext_lbox(ub, uf, -EXT_YO, EXT_YO, -EXT_LEDGE, E);                                   // the ledge
      hull(){ ext_lbox(ub, uf, -EXT_YO, EXT_YO, -EXT_LEDGE, -EXT_LEDGE+0.01);             // the foot, down to the bed
              box(xb+F, xf-F, -EXT_YO+F, EXT_YO-F, Z_HCB, Z_HCB+0.01);
              box(xb, xf, -EXT_YO, EXT_YO, Z_HCB+F, Z_HCB+F+0.01); }
    }
    ext_lbox(uc, un, -(hw+t), hw+t, 0, 100);                                              // the slot, open at the top: 5.3 deep
  }
}
module us_extender(){ // in the head's own frame, like us_head
  intersection(){
    union(){ ext_tongue(); ext_leg(); }
    box(-60, 60, -60, 60, Z_HCB, 200);
  }
}
module us_pinion(){ // the cross-shaped pocket opens downwards: the small gear drops over the horn and hangs on its arms
  hz = SV_TOP + horn_top_h;
  difference(){
    translate([SV_X,0,Z_PIN0]) linear_extrude(Z_PIN1-Z_PIN0) gear2d(Z_PINION,GEAR_M,2.4);
    hole(SV_X,0,Z_PIN0-O,Z_PIN1+O,horn_hub_d+2*T_SNUG);
    for(a=[0,90]) translate([SV_X,0,Z_PIN0-O]) rotate([0,0,a])
      translate([-(horn_span/2+T_SNUG),-(horn_arm_w/2+T_SNUG),0]) cube([horn_span+2*T_SNUG,horn_arm_w+2*T_SNUG,hz-Z_PIN0+O]);
  }
}

// ================= THE LIDAR MODULE =================
LD_HOLES = [[AXIS_X+ld_front_dx, ld_front_sp/2], [AXIS_X+ld_front_dx, -ld_front_sp/2], [AXIS_X+ld_front_dx-ld_rear_dx, 0]];
// The weights: M3 nuts stacked in six-sided wells behind the LD19, under a press-fit lid. They make this module weigh
// the same as the ultrasonic module (weigh both, and add nuts until they match within 10 g).
BAL_X0 = 24.5;  BAL_X1 = 58.0;  BAL_Y0 = -32;  BAL_Y1 = 32;
BAL_AF = NUT_M3_AF + 0.3;  BAL_AC = BAL_AF/cos(30);  BAL_PX = BAL_AF + 1.2;  BAL_PY = BAL_AC + 1.2;
BAL_COLS = 4;  BAL_ROWS = 7;  BAL_N = 5;
BAL_FL = MOD_Z1 + 1.2;  BAL_PT = BAL_FL + BAL_N*NUT_M3_T + 0.3;  BAL_LID_T = 2.0;  BAL_TOP = BAL_PT + BAL_LID_T;
module bal_inner(c=0){ rr(BAL_X0+1.6+c, BAL_X1-1.6-c, BAL_Y0+1.6+c, BAL_Y1-1.6-c, 2); }
module lidar_base(){
  difference(){
    union(){
      module_plate();
      translate([0,0,MOD_Z1-E]) solid(BAL_TOP-MOD_Z1+E) rr(BAL_X0,BAL_X1,BAL_Y0,BAL_Y1,4);
      for(t=[[66,-34,0],[66,34,0]]) tie_loop(t[0],t[1],t[2]);
    }
    module_plate_cuts();
    for(p=LD_HOLES){ hole(p[0],p[1],MOD_Z0-O,MOD_Z1+O,H_M25); nutp(p[0],p[1],MOD_Z1-NUT_M25_T,NUT_M25_T+O,"M2.5"); }   // the nut sits flush under the LD19, 1.0 above the underside
    for(i=[0:BAL_COLS-1]) for(j=[0:BAL_ROWS-1])
      translate([(BAL_X0+BAL_X1)/2 + (i-(BAL_COLS-1)/2)*BAL_PX, (BAL_Y0+BAL_Y1)/2 + (j-(BAL_ROWS-1)/2)*BAL_PY, BAL_FL])
        rotate([0,0,30]) cylinder(d=BAL_AC,h=BAL_PT-BAL_FL+O,$fn=6);
    translate([0,0,BAL_PT]) linear_extrude(BAL_LID_T+O) bal_inner();
    box(BAL_X0-O, BAL_X0+1.6+O, -3, 3, BAL_TOP-1.2, BAL_TOP+O);   // a notch for prying the lid off
  }
}
module lidar_lid(){ // printed flat: 0.1 of clearance all round, and four ribs that crush, for a press fit
  translate([0,0,BAL_PT]) linear_extrude(BAL_LID_T) union(){
    bal_inner(T_PRESS);
    for(y=[BAL_Y0+12, BAL_Y1-12]) { translate([BAL_X0+1.6+T_PRESS-0.25,y-0.5]) square([0.25+E,1]); translate([BAL_X1-1.6-T_PRESS-E,y-0.5]) square([0.25+E,1]); }
  }
}

// ================= THE TEST PIECE =================
// One piece, smaller than two bank cards. Print it first. Snap the square coupon out of it (two thin sprues hold it),
// and test each fit with the real parts. If a fit is wrong, change the tolerance named in brackets, and print it again.
//  1 Press the coupon down onto the clip on the tall block until it clicks; push the clip's top to let it go. This is
//    exactly the clip that holds a sensor module on (T_SNUG, and the clip's own sizes).
//  2 Turn the coupon's big round hole on the round stub: it must turn freely with little play (T_BEAR).
//  3 Press an M2, an M2.5 and an M3 nut into the three six-sided pockets, and pass each screw through its hole (T_SNUG).
//  4 Drive an M2, an M2.5 and an M3 screw into the three small holes: each must cut its own thread and hold (P_M2, P_M25, P_M3).
//  5 Slide a male jumper housing into the left cell and a female one into the right cell: snug, not loose (T_SNUG).
//  6 Press the AS5600's magnet into its pocket (T_PRESS).   7 Pass a cable tie through its slot.
//  8 Slide an edge of the HC-SR04's board into the narrow slot: it must slide, without wobbling (T_SNUG).
FT_L = 84;  FT_W = 64;  FT_T = 2.4;
FT_CP = [3, 3, 38, MP_T];                    // the coupon: x, y, size, thickness (the module plate's thickness)
FT_SLOT = [30.5, 2.0];                       // the clip's slot in the coupon (its -X edge and its -Y edge, in the coupon's own frame)
FT_PED = [70, 82, 30, 42, 12];               // the block the coupon sits on to test the clip: x from, x to, y from, y to, height
FT_CLIP_X = 74.5;                            // the clip's -X face
module fit_test(){
  union(){
    difference(){
      union(){
        linear_extrude(FT_T) difference(){ rr(0,FT_L,0,FT_W,3); translate([FT_CP[0]-1,FT_CP[1]-1]) square(FT_CP[2]+2); }
        cyl(63,15,0,FT_T+6,RB-2*T_BEAR);                                                     // 2 the stub (24.4)
        slab(FT_PED[0],FT_PED[1],FT_PED[2],FT_PED[3],0,FT_PED[4],2,0.6);                       // 1 the block
        for(i=[0:2]) { cyl(48+i*9,50,0,8,8); cyl(48+i*9,59,0,8,8); }                         // 3, 4 the bosses
        slab(44,68,30.5,37.5,0,8,1.5,0.6);                                                    // 8 the board slot's block
        slab(73,83,47,61,0,8,1.5,0.6);                                                        // 5 the housing cells' block
        cyl(80,5,0,6,8);                                                                      // 6 the magnet's boss
      }
      // 1 room for the clip to spring forward, inside the block
      box(FT_CLIP_X-1.5, FT_CLIP_X+2+2.0, FT_PED[2]+2, FT_PED[3]-2, FT_T, FT_PED[4]+O);
      for(i=[0:2]) let(sz=["M2","M2.5","M3"][i]) { hole(48+i*9,50,-1,9,hd(sz)); nutp(48+i*9,50,8-nt(sz)-0.2,nt(sz)+0.3,sz); }
      for(i=[0:2]) hole(48+i*9,59,1.0,9,[P_M2,P_M25,P_M3][i]);
      box(45,69,34-us_pcb[2]/2-T_SNUG,34+us_pcb[2]/2+T_SNUG,2,8+O);                          // 8 a slot for the board's edge
      box(74.2,74.2+DP+0.4,48.2,48.2+DP+0.4,2,8+O);  box(77.8,77.8+DP+0.4,48.2,48.2+DP+0.4,2,8+O);   // 5 the two cells (as in the dock and the socket)
      hole(80,5,6-MAG_T-0.1,7,MAG_D+2*T_PRESS+0.3);                                          // 6 the magnet's pocket
      translate([45.5,40,-O]) linear_extrude(FT_T+2*O) rr(0,2.2,0,9,1);                       // 7 the cable-tie slot
    }
    // 6 the three ribs that grip the magnet
    for(a=[0,120,240]) translate([80,5,6-MAG_T-0.2]) rotate([0,0,a]) translate([MAG_D/2,-0.5,0]) cube([1,1,MAG_T+0.2]);
    // 1 the clip: the same section, spring length and hook as the rear clip on the body
    box(FT_CLIP_X, FT_CLIP_X+2, 33, 39, FT_T-E, FT_PED[4]+MP_T+2);
    hull(){ box(FT_CLIP_X-1.2, FT_CLIP_X+E, 33, 39, FT_PED[4]+MP_T+0.15, FT_PED[4]+MP_T+0.95);
            box(FT_CLIP_X-0.01, FT_CLIP_X+E, 33, 39, FT_PED[4]+MP_T+2-0.01, FT_PED[4]+MP_T+2); }
    // the coupon, joined by two thin sprues that snap
    difference(){
      linear_extrude(FT_CP[3]) translate([FT_CP[0],FT_CP[1]]) rr(0,FT_CP[2],0,FT_CP[2],3);
      hole(FT_CP[0]+FT_CP[2]/2, FT_CP[1]+FT_CP[2]/2, -1, FT_CP[3]+1, RB);                     // 2 the head's bore
      translate([FT_CP[0]+FT_SLOT[0], FT_CP[1]+FT_SLOT[1], -1]) cube([RC_SLOT[1]-RC_SLOT[0], RC_Y[1]-RC_Y[0]+0.8, FT_CP[3]+2]);   // 1 the clip's slot
    }
    for(y=[12, 30]) box(FT_CP[0]-1-E, FT_CP[0]+E, y, y+0.8, 0, 0.6);                          // the sprues
  }
}

// ================= PROPS FOR THE COURSE =================
cone_h = 228.6; cone_r0 = 101.6/2; cone_r1 = 30/2; cone_wall = 0.6; cone_floor = 0.6;
cone_rib_t = 1.2; cone_rib_d0 = 3.0; cone_rib_d1 = 1.5; cone_rib_z1 = 200;
function cone_r(z) = cone_r0 - (cone_r0-cone_r1)*z/cone_h;
module cone(){
  wh = cone_wall/cos(atan((cone_r0-cone_r1)/cone_h));
  difference(){ cylinder(r1=cone_r0, r2=cone_r1, h=cone_h, $fn=160);
    translate([0,0,cone_floor]) cylinder(r1=cone_r(cone_floor)-wh, r2=cone_r1-wh, h=cone_h-cone_floor+E, $fn=160); }
  for(i=[0:5]) rotate([0,0,i*60]) hull(){           // ribs inside only; the outside stays a clean, smooth taper
    translate([cone_r(cone_floor)-wh-cone_rib_d0, -cone_rib_t/2, cone_floor-E]) cube([cone_rib_d0+wh/2, cone_rib_t, E]);
    translate([cone_r(cone_rib_z1)-wh-cone_rib_d1, -cone_rib_t/2, cone_rib_z1]) cube([cone_rib_d1+wh/2, cone_rib_t, E]);
  }
}
wc_leg = 80; wc_h = 50; wc_t = 1.8; wc_base = 2.0; wc_flange = 16;
module wc_path(w){ offset(r=w/2) union(){ square([wc_leg, E]); square([E, wc_leg]); } }
module wall_corner(){
  difference(){
    union(){
      linear_extrude(wc_base) offset(r=2) offset(delta=-2) union(){
        translate([-paper_gap/2-wc_t-wc_flange,-paper_gap/2-wc_t-wc_flange]) square([wc_leg+paper_gap/2+wc_t+wc_flange, wc_flange+paper_gap+2*wc_t+8]);
        translate([-paper_gap/2-wc_t-wc_flange,-paper_gap/2-wc_t-wc_flange]) square([wc_flange+paper_gap+2*wc_t+8, wc_leg+paper_gap/2+wc_t+wc_flange]); }
      linear_extrude(wc_h) difference(){ wc_path(paper_gap+2*wc_t); wc_path(paper_gap); }
      for(i=[1:3]) { translate([i*22,-paper_gap/2-wc_t,0]) rotate([90,0,0]) linear_extrude(1.6) polygon([[-0.8,0],[0.8,0],[0.8,wc_h-6],[-0.8,wc_h-6]]);
                     translate([-paper_gap/2-wc_t,i*22,0]) rotate([90,0,90]) mirror([0,0,1]) linear_extrude(1.6) polygon([[-0.8,0],[0.8,0],[0.8,wc_h-6],[-0.8,wc_h-6]]); }
      // Small bumps that pinch the paper (0.4 into the gap) on the inner wall, every 20 mm, on both legs
      for(i=[1:3]) { translate([i*20+10,paper_gap/2-0.4,wc_base]) cube([6,0.4+E,wc_h-wc_base-4]);
                     translate([paper_gap/2-0.4,i*20+10,wc_base]) cube([0.4+E,6,wc_h-wc_base-4]); }
    }
    // a sloped edge at the mouth of the slot, to guide the paper in
    translate([0,0,wc_h-1.2]) linear_extrude(1.2+E) wc_path(paper_gap+1.2);
  }
}

// ================= THE PARTS YOU BUY, as simple blocks (for the assemblies and the checks) =================
module b_bank(){ box(BANK_X0+T_SLIDE, BANK_X1-T_SLIDE, -BANK[1]/2, BANK[1]/2, BANK_Z0, BANK_Z1); }
module b_bank_plug(){ box(BANK_X0-bank_plug_l, BANK_X0, BANK_PORT_Y0, BANK[1]/2-4, BANK_Z0+1, BANK_Z1); }   // the room the bank's cable needs: its port is on the +Y side (measured from a photo, about +-5)
module b_batt(){ box(CG_X0i+T_SLIDE, CG_X1i-T_SLIDE, -batt[1]/2, batt[1]/2, BATT_Z0, BATT_Z0+batt[2]); }
module b_switch(){ box(SW_X[0]+0.15, SW_X[1]-0.15, -isw[0]/2, isw[0]/2, UT_Z1-0.5-isw[1], UT_Z1-0.5); }
module b_pi(){
  box(PI_X0, PI_X0+pi_pcb[0], PI_Y_GPIO, PI_Y_USBC, PI_Z0, PI_Z1);                         // the board
  box(PI_X0+3, PI_X0+pi_pcb[0]-24, PI_Y_GPIO+6, PI_Y_USBC-3, PI_Z0-3, PI_Z0);              // the small parts under it
  box(PI_X0+pi_pcb[0]-23, PI_X0+pi_pcb[0]+2, PI_Y_GPIO+2, PI_Y_USBC-2, PI_Z0-pi_tall, PI_Z0);   // the USB and network sockets
  box(PI_HDR[0], PI_HDR[1], PI_HDR[2], PI_HDR[3], PI_Z0-2.5-dp_len, PI_Z0);                // the jumper housings on its pins
  box(PI_USBC_X-4.5, PI_USBC_X+4.5, PI_Y_USBC-7.35, PI_Y_USBC, PI_Z0-3.3, PI_Z0);                  // the USB-C socket, 7.35 deep and 3.3 tall (the Pi 4's drawing)
  box(PI_USBC_X-usbc_w/2, PI_USBC_X+usbc_w/2, PI_Y_USBC, PI_Y_USBC+usbc_l, PI_Z0-usbc_h, PI_Z0);   // the USB-C plug, outside the board's edge
}
module b_l298(){ box(LB_X0, LB_X0+l298_sq, LB_Y0, LB_Y0+l298_sq, L298_Z0, L298_Z1);                                  // the board
                 difference(){ box(LB_X0+1, LB_X0+l298_sq-1, LB_Y0+1, LB_Y0+l298_sq-1, L298_Z0-l298_low, L298_Z0);       // its parts, all as tall as the tallest,
                   for(p=L298_HOLES) box(p[0]-5.5, p[0]+5.5, p[1]-5.5, p[1]+5.5, L298_Z0-l298_low-O, L298_Z0+O); }          // but not round its four screw holes
                 box(LB_X0+1.5, LB_X0+1.5+ls_w, LB_Y0+l298_sq/2-ls_d/2, LB_Y0+l298_sq/2+ls_d/2, L298_Z0-ls_h, L298_Z0); }   // the heat sink, at the rear end
module b_imu(){ box(IMU_X-imu_pcb[1]/2, IMU_X+imu_pcb[1]/2, -imu_pcb[0]/2, imu_pcb[0]/2, IMU_Z0, IMU_Z1);
                box(IMU_X-imu_pcb[1]/2, IMU_X-imu_pcb[1]/2+2.6, -imu_pcb[0]/2+0.5, imu_pcb[0]/2-0.5, IMU_Z0-2.5-dp_len, IMU_Z0); }
module b_ld19(){ box(AXIS_X-ld_body/2, AXIS_X+ld_body/2, -ld_body/2, ld_body/2, MOD_Z1, MOD_Z1+ld_h);
                 for(p=LD_HOLES) cyl(p[0],p[1],MOD_Z1,MOD_Z1+ld_base_t,6.5); }
module b_servo(){ box(SV_X-sv_w/2, SV_X+sv_w/2, SV_YC-sv_l/2, SV_YC+sv_l/2, SV_BOT, SV_TOP);
                  box(SV_X-sv_w/2, SV_X+sv_w/2, SV_YC-sv_flange_span/2, SV_YC+sv_flange_span/2, SV_FL_Z, SV_FL_Z+sv_flange_t); }
module b_slipring(){ cyl(AXIS_X,0,Z_COLTOP-sr_len,Z_COLTOP,sr_d); cyl(AXIS_X,0,Z_COLTOP,Z_COLTOP+sr_flange_t,sr_flange_d); }
module b_as5600(){ box(AXIS_X-as_board/2, AXIS_X+as_board/2, -as_board/2, as_board/2, Z_ASB0, Z_ASB0+1.6); }
module b_hcsr04(){ // in the head's own frame
  box(HC_PB, HC_PF, -us_pcb[0]/2, us_pcb[0]/2, Z_HCB, HC_TOP);
  for(s=[1,-1]) translate([HC_PF, s*us_can_cc/2, Z_PLANE]) rotate([0,90,0]) cylinder(d=us_can_d, h=us_can_h);
  box(HC_PB-us_back_h, HC_PB, -18, 18, Z_HCB+2, HC_TOP-2);
  box(HC_PB-0.5, HC_PF+1.0, -5.1, 5.1, HC_TOP, HC_TOP+2.5+dp_len);    // its four pins, with jumper housings on them
}
module b_dock_hsg(){ box(DK_X0+DK_W+0.2, DK_X1-DK_W-0.2, DK_Y-DP, DK_Y+DP, DK_HSG0, DK_HSG1); }
module b_sock_hsg(){ box(DK_X0+DK_W+0.2, DK_X1-DK_W-0.2, DK_Y-DP, DK_Y+DP, SK_HSG0, SK_HSG1); }

// ================= THE SCREWS (in the robot's frame, assembled, with rot_a = 0) =================
// Each entry is [id, size, length, head, P, D, path]. P is the point on the screw's axis under its head; D points from the head
// to the tip. path lists every part the shank passes through and its role ("nut" marks the part that holds the nut).
SB_TAG = ["K6a","K6b","K7a","K7b","C1","C3","FRa","FRb"];
FASTENERS = concat(
 [for(i=[0:len(SB)-1]) let(b=SB[i]) [str("SB_",SB_TAG[i]), b[2], b[2]=="M3" ? 12 : 12, "pan", [b[0],b[1],FLOOR_TOP-cbh(b[2])+CB_ADD_H],[0,0,-1],
   [["body","clearance"],["acrylic_plate","clearance"],["undertray","nut"]]]],
 [for(i=[0:3]) [str("RF",i+1),"M2.5",8,"pan",[ROOF_SCR[i][0],ROOF_SCR[i][1],ROOF_Z1-CB_M25_H+CB_ADD_H],[0,0,-1],[["roof","clearance"],["body","pilot"]]]],
 [for(i=[0:3]) [str("PI",i+1),"M2.5",6,"pan",[PI_HOLES[i][0],PI_HOLES[i][1],ROOF_Z1-CB_M25_H+CB_ADD_H],[0,0,-1],
   [["roof","clearance"],["RPi4","bought:Raspberry Pi 4 PCB"],["loose_nut","nut"]]]],
 [for(i=[0:3]) [str("LN",i+1),"M3",8,"pan",[L298_HOLES[i][0],L298_HOLES[i][1],L298_Z1],[0,0,-1],[["L298N","bought:L298N module PCB"],["driver_tray","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("IMU",i+1),"M3",8,"pan",[IMU_HX,s*imu_hole_sp/2,IMU_Z0],[0,0,1],[["GY521","bought:GY-521 PCB"],["undertray","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_SV",i+1),"M2",8,"pan",[SV_X,SV_YC+s*sv_hole_sp/2,SV_FL_Z+sv_flange_t],[0,0,-1],
   [["FS90R","bought:FS90R mounting flange"],["us_base","clearance"],["loose_nut","nut"]]]],
 [["US_HORN","M2",4,"pan",[SV_X,0,SV_TOP+horn_top_h],[0,0,-1],[["servo_horn","bought:FS90R horn screw (supplied with the servo)"],["FS90R","bought:FS90R output spline"]]]],
 [for(i=[0:2]) [str("US_SR",i+1),"M3",8,"pan",[AXIS_X+SR_HR*cos(90+120*i),SR_HR*sin(90+120*i),Z_COLTOP+sr_flange_t],[0,0,-1],
   [["slip_ring","bought:slip-ring flange"],["us_base","pilot"]]]],
 [for(i=[0:1]) [str("US_GT",i+1),"M3",16,"pan",[GT_SCR[i][0],GT_SCR[i][1],GT_Z1],[0,0,-1],[["us_gantry","clearance"],["us_base","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_AS",i+1),"M3",8,"pan",[AXIS_X+s*as_hole_sp/2,0,Z_ASB0],[0,0,1],[["AS5600","bought:AS5600 board"],["us_gantry","pilot"]]]],
 [for(i=[0:3]) let(x=CW_TX[floor(i/2)], s=(i%2==0)?1:-1) [str("US_CWT",i+1),"M3",CW_TRIM_L,"pan",[AXIS_X+x,s*CW_TY,Z_HEAD0+CB_M3_H],[0,0,1],
   [["us_head","clearance"],["trim_nuts","nut"]]]],
 [for(i=[0:2]) [str("LD",i+1),"M2.5",6,"pan",[LD_HOLES[i][0],LD_HOLES[i][1],MOD_Z1+ld_base_t],[0,0,-1],[["LD19","bought:LD19 base"],["lidar_base","nut"]]]]
);
// ---- every screw is a kit pan-head screw of a kit length, and no length is used more than 25 times ----
function in_kit(sz,l) = len([for(k=KIT) if(k[0]==sz) for(x=k[1]) if(x==l) 1]) > 0;
function is_supplied(id) = len([for(q=SUPPLIED) if(q==id) 1]) > 0;
function fcount(sz) = len([for(f=FASTENERS) if(f[1]==sz) 1]);
function fcount_l(sz,l) = len([for(f=FASTENERS) if(f[1]==sz && f[2]==l && !is_supplied(f[0])) 1]);
for(f=FASTENERS){ assert(f[3]=="pan", str(f[0], " is not a pan head")); assert(is_supplied(f[0]) || in_kit(f[1],f[2]), str(f[0], ": ", f[1], " x ", f[2], " is not in the screw kit")); }
for(k=KIT) for(l=k[1]) assert(fcount_l(k[0],l) <= KIT_PER_LEN, str(k[0], " x ", l, ": more than ", KIT_PER_LEN, " used"));
function n_nut(sz) = len([for(f=FASTENERS) if(f[1]==sz && len([for(p=f[6]) if(p[1]=="nut") 1])>0) 1]);
BAL_M3 = 50;  BAL_M25 = 40;  NUT25_G = 0.20;   // the planned fill of the weight box: spare M3 nuts, then M2.5 nuts (they fit the same wells)
NUTS_M3  = n_nut("M3") + (CW_NMAX-1)*4 + BAL_M3;
NUTS_M25 = n_nut("M2.5") + BAL_M25;
assert(NUTS_M3 <= KIT_NUTS && NUTS_M25 <= KIT_NUTS && n_nut("M2") <= KIT_NUTS, "more nuts than the kit has");
assert(ceil(BAL_M3/BAL_N) + ceil(BAL_M25/floor((BAL_PT-BAL_FL)/NUT_M25_T)) <= BAL_COLS*BAL_ROWS, "the planned fill needs more wells");

// ---- how much thread holds, and how far each tip stays from anything it could reach ----
function eng_ok(top, tip, d) = top - tip >= 2*d;
assert(FLOOR_TOP - cbh("M2.5") + CB_ADD_H - 12 <= UT_Z1 - 3.5 - NUT_M25_T, "SB M2.5 x 12 does not pass its nut");
assert(FLOOR_TOP - cbh("M2.5") + CB_ADD_H - 12 <= SPINE_Z0, "SB C1 does not pass its nut");
assert(FLOOR_TOP - cbh("M2") + CB_ADD_H - 12 <= SPINE_Z0, "SB C3 does not pass its nut");
assert(FLOOR_TOP - cbh("M3") + CB_ADD_H - 12 <= FR_Z0, "SB M3 x 12 does not pass its nut");
assert(L298_Z1 - 8 >= LT_Z1 + 1.0 && eng_ok(L298_Z0, L298_Z1 - 8, 3), "LN M3 x 8");
assert(L298_Z0 - l298_low >= BANK_Z1, "the L298N's parts rest on the power bank");
assert(L298_Z0 - ls_h >= FLOOR_TOP + 1.0, "the L298N's heat sink reaches the floor");
assert(LB_X0 + 1.5 + ls_w <= BANK_X0 - 1.0, "the L298N's heat sink is not behind the power bank");
assert(IMU_Z0 + 8 <= PB - 1.0 && (IMU_Z0 + 8) - IMU_Z1 >= 6, "IMU M3 x 8");
assert(ROOF_Z1 - CB_M25_H + CB_ADD_H - 6 <= PI_Z0 - NUT_M25_T, "PI M2.5 x 6 does not pass its nut");
assert((ROOF_Z1 - CB_M25_H + CB_ADD_H - 8) <= ROOF_BOSS_Z - 5 && ROOF_BOSS_Z - 8 < ROOF_Z1 - CB_M25_H + CB_ADD_H - 8 - 0.5, "RF M2.5 x 8");
assert(MOD_Z1 + ld_base_t - 6 <= MOD_Z1 - NUT_M25_T + E && MOD_Z1 + ld_base_t - 6 >= MOD_Z0 + 0.5, "LD M2.5 x 6");
assert(SV_FL_Z + sv_flange_t - 8 <= MOD_Z0 - NUT_M2_T, "US_SV M2 x 8 does not pass its nut");
assert(GT_Z1 - 16 >= MOD_Z0 + 1.0 && (GT_Z0 - (GT_Z1 - 16)) >= 6, "US_GT M3 x 16");
assert(Z_HEAD0 + CB_M3_H + CW_TRIM_L >= CW_TOP && Z_HEAD0 + CB_M3_H + CW_TRIM_L <= Z_ARM0 - 1.0, "US_CWT");

// ---- clearances: 0.5 for parts that do not move, 1.0 round moving parts, 1.5 round wires ----
assert(SV_BOT - PT >= 2.5, "servo within 2.5 of the acrylic");
assert(Z_HEAD0 - Z_PIN1 >= 1.0, "the head within 1.0 of the small gear");
assert(SV_TOP + horn_top_h + horn_screw_h <= Z_HEAD0 - 1.0, "horn screw within 1.0 of the head");
assert(horn_span/2 + T_SNUG <= GEAR_M*Z_PINION/2 - (1+GEAR_CL)*GEAR_M - 2.5, "horn arms too long for the small gear");
assert(Z_PIN0 >= SV_TOP + 1.0, "small gear within 1.0 of the servo case");
assert(norm([CW_X0, CW_HW]) <= SONAR_SWEPT_R - 1.0, "counterweight outside the head's swept circle");
assert(AXIS_X - POST_X1 - SONAR_SWEPT_R >= 1.0, "gantry within 1.0 of the head's swept circle");
assert(Z_ASB0 - (MOD_Z1) > 0 && Z_ASB0 - Z_HUBTOP - 2.0 >= 1.0 - EPS, "AS5600 too close to the hub");
assert(HC_TOP + 2.5 + dp_len <= Z_ARM0 - 1.0, "the HC-SR04's jumper housings within 1.0 of the gantry's arm");
assert(NECK_Z0 + 4 <= Z_PLANE - 10 && NECK_Z1 - 4 >= Z_PLANE + 10, "gantry taper in the ultrasonic band");
assert(atan((NECK_W/2)/(AXIS_X - NECK_X1)) <= 2.93, "ultrasonic blind slice wider than 2.92 deg");
// (2-D check retired 2026-12-06: the 5 mm board puts the cans past the neck's front in plan view; whether they really
// clear it, at their heights, is verify_us_extender.py's 3-D sweep, which needs 1.0 mm.)
assert(SK_HSG0 + dp_pin - 1.6 <= PIN_TOP, "the pins do not reach the socket's housings");
assert(PIN_TOP - SK_HSG0 >= dp_pin - 1.6, "the pins go into the socket's housings less than the full depth");
assert(BAL_TOP <= Z_PLANE - 5 - 0.5, "the LiDAR's weight box reaches the band the sensors see");
assert(AXIS_X + SONAR_SWEPT_R <= x_front - 1.0, "the ultrasonic head reaches past the front of the plate");

// ================= ASSEMBLIES, AND CHOOSING WHICH PART TO MAKE =================
module asm_base(){ color("Gainsboro") body(); color("WhiteSmoke") roof(); color("Silver") undertray(); color("Khaki") driver_tray(); }
module asm_bought(){ color("DarkSlateGray") b_bank(); color("DimGray") b_batt(); color("Green") b_pi(); color("Red") b_l298(); color("Blue") b_imu(); }
module asm_us(){ asm_base(); asm_bought(); color("Orange"){ us_base(); us_gantry();
  translate([SV_X,0,0]) rotate([0,0,PIN_PHASE - rot_a*Z_ROTOR/Z_PINION]) translate([-SV_X,0,0]) us_pinion();
  translate([AXIS_X,0,0]) rotate([0,0,rot_a]) { us_rotor(); us_head(); } }
  color("SteelBlue") b_servo(); translate([AXIS_X,0,0]) rotate([0,0,rot_a]) color("Teal") b_hcsr04();
  plate(); attached(); }
module asm_lidar(){ asm_base(); asm_bought(); color("SteelBlue"){ lidar_base(); lidar_lid(); } color("Black") b_ld19(); plate(); attached(); }
module on_bed(z0){ translate([0,0,-z0]) children(); }
if (part=="asm_us") asm_us();
else if (part=="asm_lidar") asm_lidar();
else if (part=="body") on_bed(PT) body();
else if (part=="roof") rotate([180,0,0]) translate([0,0,-ROOF_Z1]) roof();                 // printed with its flat top on the bed
else if (part=="undertray") rotate([180,0,0]) translate([0,0,-UT_Z1]) undertray();         // printed with its top face on the bed
else if (part=="driver_tray") on_bed(LT_Z0) driver_tray();                               // printed with the ring flat on the bed, the posts up
else if (part=="us_base") on_bed(MOD_Z0) us_base();
else if (part=="us_gantry") rotate([90,0,0]) translate([0,-GT_Y0,0]) us_gantry();
else if (part=="us_rotor") on_bed(Z_THRUST) us_rotor();
else if (part=="us_head") on_bed(Z_HEAD0) us_head();
else if (part=="us_extender") on_bed(Z_HCB) us_extender();                               // printed upright, the tongue's bottom edge on the bed
else if (part=="us_pinion") on_bed(Z_PIN0) us_pinion();
else if (part=="lidar_base") on_bed(MOD_Z0) lidar_base();
else if (part=="lidar_lid") on_bed(BAL_PT) lidar_lid();
else if (part=="fit_test") fit_test();
else if (part=="cone") cone();
else if (part=="wall_corner") wall_corner();
