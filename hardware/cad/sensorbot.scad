// sensorbot.scad: the design of every printed part. Change a number, and the parts change to match.
//
// WHAT YOU CHANGE: only the numbers in the first two sections below. The first section holds the sizes of
// your kit and parts (each one marked MEASURE: measure it on your own parts and type it in). The second holds
// the tolerances for your printer (tune them after you print the test piece, tol_coupon). The rest of the file
// is the CAD code that builds the parts from those numbers. It also checks the design (the "assert" lines
// stop the build with a message if something no longer fits).
//
// The coordinates: millimetres. +X is forward, +Y is left, +Z is up. The origin is the middle of the rear axle, on the floor.
// To make one part, turned the way it prints (its bottom face at z=0):
//   openscad -D 'part="deck"' -o stl/deck.stl sensorbot.scad
// To see an assembly in the robot's frame, use  part="asm_us"  or  part="asm_lidar"
// You do not have to run these by hand. hardware/build_stl.py makes every part and both assemblies. Print in PLA only.

part = "asm_us";
rot_a = 0;  // for assemblies only: the angle of the turning head in degrees (the small gear follows at -rot_a*34/28)
$fn = 64;
E = 0.01;   // a tiny overlap, so that joined parts become one solid
O = 0.1;    // how far a cut reaches past each face it cuts through, to leave no thin skin

// ================= (MEASURE) sizes of your kit and parts =================
// MEASURE means: check this on your own parts and type in your number. The value shown is only a first guess.
plate_top      = 49.0;  // MEASURED: the height from the floor to the top of the clear plate. It must be from 40.0 to 52.0 (the build stops otherwise)
plate_t        = 3.0;   // MEASURE
plate_x0       = -78;   // MEASURED: the rear edge. The plate is 208 long and 98 wide
plate_x1       = 130;   // MEASURED: the front edge
plate_hw_front = 49;    // MEASURED: half the width of the plate ahead of the wheels
plate_hw_mid   = 49;    // MEASURED: half the width of the plate between the wheel cut-outs
track          = 132;   // MEASURED: the distance from the centre of one wheel to the centre of the other
wheel_d        = 70;    // MEASURE
wheel_w        = 25;    // MEASURE
caster_x       = 113;   // MEASURE
motor_x0       = -18;   // MEASURED: the rear end of the TT motor and its wheel sensor
motor_x1       = 65;    // MEASURED: the front end of the TT motor's gearbox
motor_in_y     = 20.5;    // MEASURED: the inner face of the motor, as |Y| (its distance from the centre line)
// The slip ring (seller listing B07KNTXYHP). It is shaped like a top hat. The flat flange (the brim) is on the end that carries the
// turning wires, and it is fixed to the body. The body hangs below the flange. A small round head, with the turning wires coming out of its top, sticks up above the flange.
sr_d           = 12.5;  // MEASURED: the diameter of the body
sr_len         = 16.0;  // MEASURED: the length of the body below the flange
sr_flange_d    = 24.0;  // MEASURED
sr_flange_t    = 1.5;   // MEASURED
sr_flange_edge = 1.6;   // MEASURED: from the edge of the flange to the edge of each of its 3 screw holes (the holes are 120 degrees apart)
sr_rot_d       = 10.0;  // MEASURED: the diameter of the round head on the turning end
sr_flange_hole_d = 3.0; // MEASURED: the diameter of the flange holes (M3 passes)
// The FS90R servo
sv_l = 22.8; sv_w = 12.2; sv_h = 23.0;          // MEASURED: the size of the body
sv_flange_span = 32.2; sv_hole_sp = 27.8;         // MEASURED: the width of the mounting flange, and the distance between its holes
sv_flange_z    = 16.0;  // the height of the underside of the flange above the bottom of the body
sv_shaft_end   = 5.0;   // MEASURED: the distance from the end of the body to the centre of the shaft
sv_spline_h    = 9.5;   // MEASURED: how far the shaft and the horn hub stick up above the top of the body (the case has a raised round part, 5.5 tall, under the horn)
sv_flange_t    = 2.75;  // MEASURED: the thickness of the flange
sv_flange_hole_d = 2.0; // MEASURED: the diameter of the flange holes (only M2 fits)
// HC-SR04
us_pcb = [45, 20, 1.6]; us_can_d = 16; us_can_h = 12; us_can_cc = 26;
// The AS5600 angle sensor
as_board = 23.0;        // MEASURED: the size of the board
as_hole_sp = 15.5;      // MEASURED: the distance between its screw holes
as_gap = 2.0;           // the gap from the chip's face to the top of the hub. The M3 screw heads then clear the hub by 1.1, and the magnet is 2.1 from the chip
as_hole_d = 3.5;        // MEASURED: the diameter of the AS5600 board's holes. At 3.1 or more, M3 screws are used; otherwise M2
// The LD19 LiDAR
ld_body = 38.59; ld_front_sp = 46.80; ld_rear_dx = 31.92;
ld_optic_h  = 28.0;     // MEASURED: the height of the centre of the window above its base
ld_front_dx = 11.5;     // MEASURED: how far the front holes are ahead of the spin axis
ld_hole_d = 2.5;        // MEASURED: the diameter of the holes in the LD19's base (2.5 means M2.5 screws; too small for M3)
ld_base_t = 4.0;        // MEASURED: the thickness of the LD19's base at the holes (from where the screw head sits to the underside)
// The GY-521 turn sensor (IMU)
imu_pcb = [21.0, 15.5]; imu_hole_sp = 15.0; imu_hole_off = 5.6; // MEASURED (the hole offset is still assumed): the board size, the distance between its holes, and the offset of the holes
IMU_X = 7.0; IMU_PAD = 4.4;    // The GY-521 sits on two pads under the Pi, centred at (IMU_X, 0), with its long edge along Y. It uses M3 x 8 screws that cut their own thread, and the tip ends 1.0 above the clear plate
imu_hole_d = 3.0;               // MEASURED: the diameter of the GY-521's mounting holes (3.0 on the usual board), which takes M3
IMU_CHIP_H = 1.1;               // the tallest part on top of the board (the regulator) above the circuit board
// The L298N motor driver and the Pi
l298_sq = 43.5; l298_hole = 36.5; l298_hole_d = 3.0;   // MEASURED: the diameter of the holes (3.0 to 3.2 on the usual module), which takes M3
L298_X0 = 76; L298_Y0 = 29;     // the corner of the board; the board rests on 4 small raised pads on the deck, at deck_top
L298_HOLES = [for(i=[0,1]) for(j=[0,1]) [L298_X0+(l298_sq-l298_hole)/2+i*l298_hole, L298_Y0+(l298_sq-l298_hole)/2+j*l298_hole]];
pi_hole = [58, 49];             // from the Raspberry Pi 4's mechanical drawing: 58 along Y and 49 along X, with 2.7 holes, which take M2.5
PI_X0 = -29.5; PI_Y0 = -19;     // the first of the Pi's holes
PI_SO = 9.5;                    // the height of the posts under the Pi (the IMU pads are 4.4 tall for an M3 x 8, and the heads sit 0.8+0.3 under the Pi)
PI_PCB = 1.5;                   // MEASURED: the thickness of the Pi's circuit board
PI_HOLES = [for(i=[0,1]) for(j=[0,1]) [PI_X0+i*pi_hole[1], PI_Y0+j*pi_hole[0]]];
// The arena
paper_gap = 3.0;        // MEASURED: the real thickness of the paper, plus a little room
// More details of the HC-SR04
us_can_z   = 10.0;  // MEASURED: the height of the transducer "can" centre line above the board edge OPPOSITE the pins
us_back_h  = 3.9;   // MEASURED: the tallest part on the back above the board (5.5 measured from the front of the board, less the 1.6 board)
// The turning end of the slip ring
sr_boss_h  = 1.0;   // MEASURED: how far the round head (diameter sr_rot_d) sticks up above the flange
// The FS90R cross-shaped horn (from the servo's bag), with its arms trimmed to horn_span
horn_top_h = 10.0;  // MEASURED: the top of the horn above the top of the servo case, with the horn pressed fully on (the horn is 4.5 tall, on a raised part of the case 5.5 tall)
horn_arm_t = 2.0;   // MEASURED: the thickness of an arm
horn_arm_w = 7.0;   // MEASURED: the width of an arm at the hub (the widest point)
horn_span  = 19.0;  // trim the arms to this length from tip to tip
horn_hub_d = 7.0;   // MEASURED: the outside diameter of the hub
horn_screw_h = 1.0; // MEASURED: the height of the horn screw's head
sv_wire_z  = 5.5;   // MEASURED: the height of the servo cable's centre above the bottom of the body (it leaves the end away from the shaft)
// Power
bank = [68, 143, 15];           // MEASURED: the power bank's size: X (short side) x Y (long side, across the robot) x Z (height)
batt = [40, 75, 20];            // MEASURED: the holder for the two 18650 cells: X (the short side) x Y (the long side, across the robot) x Z (height)
// The Pi 4 runs from the USB-C power bank. The motors run from the holder for two 18650 cells (B0F3NV69L1), through its own on/off switch on the lead.
isw    = [20, 13, 7];           // MEASURED: the size of the on/off switch body: length (along the lead, X) x width x height
isw_c  = [-75, 82.65];             // the centre of the clip on the top of the deck, on the left side of the rear shelf (there is no clear plate below)
ISW_WALL = 1.1;  ISW_H = 6;     // the clip's side walls; one cable tie runs along X over the top of the switch
caster_r   = 28;                // MEASURED: the radius that the caster sweeps as it swivels around caster_x
// Bundles of wires (MEASURE), each laid flat like a ribbon: [width, thickness]
W_STATOR = [5.4, 0.9];   // the fixed side of the slip ring: 6 wires, 28 AWG
W_ROTOR  = [3.6, 0.9];   // the turning side of the slip ring, to the HC-SR04: 4 wires used
W_SERVO  = [3.9, 1.3];   // FS90R ribbon
W_BATT   = [3.6, 1.8];   // the lead from the 18650 holder: 2 wires, 22 AWG
W_CLR    = 1.5;          // the room that must be left around every bundle

// ================= TOLERANCES (TUNE THESE after you print the test piece, tol_coupon) =================
// A tolerance is the extra room that a joint needs so that two printed parts fit. Printers differ, so print two
// tol_coupon pieces first. If a fit is too tight or too loose, change the matching number below, and print the coupons again.
T_SLIDE  = 0.30;  // on each side: for parts that slide (the 18650 holder in its cage, the power bank in its wall)
T_SNUG   = 0.15;  // on each side: for a snug fit that holds position (pins, circuit-board channels, the horn, the magnet, nut traps)
T_PRESS  = 0.10;  // on each side: for a press fit (the slip-ring boss, the lid)
T_DT     = 0.25;  // on each side: for the slanted sides of the sliding joint (the "dovetail")
T_DT_PRE = 0.50;  // how far the spring strip presses in beyond T_DT
T_BEAR   = 0.30;  // on each side: for the turning head's bore on its stub (the "journal")
GEAR_BL  = 0.20;  // the total play between the gear teeth, measured round the pitch circle and shared between both gears
GEAR_CL  = 0.25;  // the room at the tooth tips, in "modules" (a unit of tooth size)
GEAR_PA  = 20;    // the pressure angle (the slant of the tooth faces)
// Hole sizes: there is ONE value for each type, and every hole of that type uses it
H_M2 = 2.4; H_M25 = 2.9; H_M3 = 3.4;   // holes the screw passes through freely
P_M2 = 1.7; P_M25 = 2.1; P_M3 = 2.5;   // small holes in PLA, for screws that cut their own thread
NUT_M3_AF = 5.5; NUT_M3_T = 2.5;        // MEASURED: the M3 nut (standard DIN 934): the width across its flats, and its thickness
NT_M3 = NUT_M3_AF + 2*T_SNUG;           // the width of the pocket that holds an M3 nut, across its flats (5.8)
NUT_TRAP_D = 2.6;                       // the depth of the M3 nut pocket
// The screw kit: HanTof, 900 pieces (row 17 of the parts list, B0FF4T2HMJ). It has Phillips pan-head screws only, 25 of each length, and 100 nuts of each size.
KIT = [["M2",[6,8,10,12]],["M2.5",[6,8,12,16]],["M3",[8,12,16,20]]];
KIT_PER_LEN = 25; KIT_NUTS = 100;
SUPPLIED = ["US_HORN"];                 // screws that come with a part you buy (they do not have to be in the screw kit)
PAN_M3_K = 2.4;  PAN_M3_DK = 5.6;       // the pan heads in the kit: height and diameter
PAN_M25_K = 2.0; PAN_M25_DK = 5.0;
PAN_M2_K = 1.6;  PAN_M2_DK = 4.0;
CB_ADD_D = 0.6; CB_ADD_H = 0.3;         // a counterbore (a recess for a screw head) is the head diameter + 0.6 wide, and the head height + 0.3 deep
CB_M3_D = PAN_M3_DK + CB_ADD_D;   CB_M3_H = PAN_M3_K + CB_ADD_H;     // 6.2 x 2.7
CB_M25_D = PAN_M25_DK + CB_ADD_D; CB_M25_H = PAN_M25_K + CB_ADD_H;   // 5.6 x 2.3
CB_M2_D = PAN_M2_DK + CB_ADD_D;   CB_M2_H = PAN_M2_K + CB_ADD_H;     // 4.6 x 1.9
SLIDE_AIR = 1.0;                        // the gap between a screw head and any face that moves past it
DRV_D = 7.0;                            // a Phillips #1 screwdriver: 7 across the shaft, 5 across the tip
FIL_D = 1.75; FIL_H = FIL_D + 2*T_PRESS; // holes for the short pieces of filament that act as retaining pins (press fit)
EPS = 1e-6;   // a tiny allowance for rounding, in checks that need an exact match
function kit_min(sz, need) = let(c=[for(k=KIT) if(k[0]==sz) for(x=k[1]) if(x>=need-EPS) x]) len(c)>0 ? min(c) : undef;
assert(NUT_TRAP_D >= 2.5 && NUT_TRAP_D >= NUT_M3_T + 0.1, "M3 nut trap < 2.5 deep");
assert(imu_hole_d >= 3.0, "GY-521 holes < 3.0: M3 won't pass, switch IMU to M2.5");
assert(l298_hole_d >= 3.0, "L298N holes < 3.0: M3 won't pass");

// ================= fixed design reference points ("datums") =================
ZS = 3.0;   // The upper part of the module is raised by this much, so that the servo (23 tall, with a 10 tall horn stack) clears the clear plate by 2.5
Z_PLANE = 95.0 + ZS;   AXIS_X = 88.0;   ORBIT_R = 42.1;
deck_t  = 3.0;
// The parts of the kit that stick up from the top of the acrylic plate (about 3.5 tall: the clear tabs; about 3 tall: the screw heads). ESTIMATED from photos: confirm by laying the printed deck on the plate.
KIT_TAB_X0 = 4;  KIT_TAB_X1 = 31;  KIT_TAB_Y0 = 18;  KIT_TAB_Y1 = 38;   // the window over each motor clamp (one each side, mirrored)
KIT_CAS_X = [96.2, 123.4];  KIT_CAS_Y = [-14.2, 14.2];  KIT_CAS_D = 9;  // the four caster screw heads
deck_top = plate_top + deck_t;
Z_MS    = 59.0;             // the underside of a module, which is also the flat top of the rail (the height reference for both modules)
RAIL_T  = 3.0;
Z_RAIL0 = Z_MS - RAIL_T;    // 56.0
shim_h  = Z_RAIL0 - deck_top;   // the height of the shim. It is the ONLY part that changes with plate_top
assert(plate_top >= 40 && plate_top <= 52.0, "plate_top outside 40–52: servo/L298N lose 3 mm air (see sheet)");
assert(shim_h >= 1.0, "shim too thin");
// the outline of a module
MX0 = 26; MX1 = 105; MY0 = -24; MY1 = 22; MP_T = 3.0;
// The sliding joint, a "dovetail" (the male tongue is on the rail, and the female groove, closed at one end, is in the module)
DT_W0 = 12; DT_H = 4; DT_ANG = 60; DT_CLR = T_DT;
// The module slides on, moving in the +Y direction (from -Y). The groove is OPEN at the module's +Y (front) face and
// closed at -Y. The closed end sits against the end of the tongue at -Y (a hard stop) at DT_Y0.
DT_Y0 = MY0 + 3.0;
assert(DT_Y0 - MY0 >= 2.5, "groove end wall < 2.5");
DT_W1 = DT_W0 + 2*DT_H/tan(DT_ANG);  // 16.62
// The latch (a springy arm cut into the rail)
LT_X0 = 69.5; LT_X1 = 78.5; LT_ROOT_Y = 0; LT_TIP_Y = -32; LT_T = 2.0;
LT_HOOK_Y = -19.5; LT_HOOK_H = 1.4; LT_PLAY = 0.15; LT_RAMP = 45;
// The hook is 19.5 from the root of the arm. It bends 1.4, which stretches the plastic by 1.10 %. It holds with 10 N on the
// hook, and it takes about 19 N to push the module on (at 45 degrees, with friction 0.3).
// To release it, press the tab tip down 3.8 mm (6 N). The room under the tab is Z_RAIL0 - plate_top (the deck is cut away there).
// The servo and the gears
GEAR_M = 1; Z_ROTOR = 34; Z_PINION = 28;
CD = GEAR_M*(Z_ROTOR+Z_PINION)/2;        // 31
SV_X = AXIS_X - CD;                      // 57 (behind the head)
HC_FLOOR = 0.8;
Z_HCB    = Z_PLANE - us_can_z;           // 85.0, the bottom edge of the HC-SR04 (its cans are centred on z 95)
Z_HEAD0  = Z_HCB - HC_FLOOR;             // 84.2, the lowest point of the turning head as it sweeps round
Z_PIN1   = 82.0 + ZS;                       // the top of the small gear (the "pinion")
Z_PIN0   = Z_PIN1 - 3.5;                 // 78.5: 1.0 above the servo case. The small gear hangs on the tops of the horn arms
SV_TOP   = Z_PIN1 - 0.5 - horn_top_h;    // 77.5 (the top of the horn is 0.5 below the top of the small gear)
SV_BOT   = SV_TOP - sv_h;                // 55.0
SV_FL_Z  = SV_BOT + sv_flange_z;         // 71.0
Z_THRUST = 75.0 + ZS;                       // the head's disc sits on the collar here (with a graphite face)
Z_GEAR0  = 76.5 + ZS;  Z_GEAR1 = Z_PIN1;      // the gear face is 5.5 tall
Z_COLTOP = 96.0 + ZS;                    // the top of the journal, where the slip ring's flange sits
Z_SRTOP  = Z_COLTOP + sr_flange_t + sr_boss_h;   // the top of the turning head of the slip ring
Z_HUBTOP = 118.5 + ZS; MAG_D = 6; MAG_T = 2.5;
Z_CHIP   = Z_HUBTOP + as_gap;            // 120.0, the height of the chip
Z_ASB0   = Z_CHIP + 1.5;                 // 121.5, the underside of the board
Z_ARM0   = 124.0 + ZS; Z_ARM1 = 138.0 + ZS;        // the arm is 14 deep (the deeper it is, the stiffer)
POST_X0  = 26; POST_X1 = 39;             // 49 to 62 from the spin axis, behind it
NECK_W   = 5.0; NECK_Z0 = 80 + ZS; NECK_Z1 = 110 + ZS; // the neck covers the 90 to 100 band, with 10 to spare each side
Y_BED    = -NECK_W/2;                    // the gantry is printed lying flat on this plane
GT_W0    = 15;                           // the width of the lower post (below the 90 to 100 band)
GT_SCR   = [[31.5,9.5],[35.5,1.5]];      // the gantry screws: M3 pan-head screws go up through the module plate into small holes in the post
GT_CB    = PAN_M3_K + SLIDE_AIR;         // 3.4 deep counterbore from below, so the head stays 1.0 clear of the sliding underside
GT_L     = 12;  GT_PIL_Z1 = Z_MS+GT_CB+GT_L+1.0;   // the top of the small hole is 75.4, and the post is solid up to 80
// The wiring plug ("harness"): 2 columns (in Y) by 6 rows (in Z) of jumper-wire housings (Dupont), lying along X, with the pins pointing in +X
dp_len = 14.0;          // MEASURED: the length of a jumper-wire housing
dp_pin = 6.0;           // MEASURED: how far the male pin sticks out past the housing (the part that plugs in is dp_pin - 1.6)
CELL_Y = 2*2.54 + 0.4;  CELL_Z = 6*2.54 + 0.4;
DK_WALL = 1.6; DK_FLOOR = CB_M3_H + 1.2; DK_REAR = 1.2; DK_FRONT = 0.8;  // the floor is 3.9 thick: the plug has a slot over the head of screw CR1
DK_HW = CELL_Y/2 + DK_WALL;           // 4.34
DK_H  = DK_FLOOR + CELL_Z + 3.0;      // 19.84, with an open top and retaining pins of 1.75 filament
// The socket ("dock") sits on the deck beside the Pi's +Y end (where the SD card is), behind the turret. Its pins point in +X.
// With the plug in, it covers X 18 to 39 and Y 45.06 to 58.74. That keeps it clear of the path the module slides along (Y up to 22),
// the Pi's collar (Y up to 44.5, with 0.56 to spare), the cable-tie slot (x up to 6.7) and the tyre (Y from 62, with 3.26 to spare).
DK_X0 = 40.0; DK_X1 = DK_X0 + DK_REAR + dp_len + DK_FRONT;   // 40..56
DK_Y  = 51.2;
// The holes for the retaining pins. The dock's pins stay at least 1.0 behind the plug's skirt (which starts at DK_X1-5) and over the housings
DK_PIN_X = [DK_X0+DK_REAR+FIL_H/2+1.0, DK_X1-5-1.0-FIL_H/2];   // 10.175, 16.025
PL_PIN_X = [DK_X1+5, DK_X1+11];                                 // 28, 34
PLUG_X1 = DK_X1 + DK_FRONT + dp_len + DK_REAR;              // 39
PLUG_Y0 = DK_Y - DK_HW - 1.8;  PLUG_Y1 = DK_Y + DK_HW + 3.2; // the wall on the key side is 1.8 thick
assert(PLUG_X1 <= 129, "harness plug past the deck front");
assert(PLUG_Y0 >= 44.5 + 0.5, "harness plug within 0.5 of the Pi collar");
for(x=DK_PIN_X){ assert(x + FIL_H/2 <= DK_X1 - 5 - 1.0 + EPS, "dock pin hole under the plug skirt");
  assert(x - FIL_H/2 >= DK_X0 + DK_REAR - EPS && x + FIL_H/2 <= DK_X1 - DK_FRONT + EPS, "dock pin not over the housings"); }
for(x=PL_PIN_X){ assert(x - FIL_H/2 >= DK_X1 + DK_FRONT && x + FIL_H/2 <= PLUG_X1 - DK_REAR, "plug pin not over the housings");
  assert(x - FIL_H/2 >= DK_X1 + 1.0, "plug pin hole covered by the dock nose"); }
assert(PLUG_Y0 >= MY1 + 2, "harness plug in the module slide path");
assert(PLUG_Y1 <= DECK_HW_FRONT - 1.5, "harness plug past the deck edge");
DECK_PIN_H = 0.9;       // the pins that locate the shim on the deck (shim_h must be at least 1.0)
PIN_H = 2.0;            // the pins that locate the rail on the shim
assert(deck_top + DK_H < Z_HEAD0 - 3, "harness dock reaches the head orbit");
assert(deck_top + IMU_PAD + 1.6 + max(PAN_M3_K, IMU_CHIP_H) <= deck_top + PI_SO - 0.8 + EPS, "IMU M3 heads within 0.8 of the Pi underside");
assert(Z_HEAD0 - Z_PIN1 >= 2.0, "rotor sweep within 2 mm of the pinion");
assert(Z_MS + DT_H + 0.4 - O + (DT_W1/2 + DT_CLR - 4) + 5.2 <= Z_THRUST - 1.5, "stator wire exit breaks the thrust ring");
assert(SV_TOP + horn_top_h + horn_screw_h <= Z_HEAD0 - 1.0, "horn screw head within 1.0 of the rotor sweep");
assert(Z_PIN1 - (SV_TOP + horn_top_h) >= 0.5, "pinion roof over the horn arms < 0.5");
assert(SV_TOP + horn_top_h - horn_arm_t >= Z_PIN0 + 0.5, "horn arms below the pinion's open pocket");
assert(horn_span/2 + T_SNUG <= GEAR_M*Z_PINION/2 - (1+GEAR_CL)*GEAR_M - 2.5, "horn arms too long for the pinion");
assert(Z_PIN0 >= SV_TOP + 1.0 - EPS, "pinion within 1.0 of the servo case");
assert(SV_BOT - plate_top >= 2.5, "servo within 2.5 of the acrylic");
assert(SV_BOT + sv_wire_z <= Z_MS + MP_T, "servo cable above the module plate");
assert(SV_BOT + sv_wire_z - W_SERVO[1]/2 - W_CLR >= plate_top, "servo cable would touch the clear plate");
// ================= worked out from the above: screws, holes and clearances =================
IMU_HX = IMU_X - imu_pcb[1]/2 + imu_hole_off;      // 4.8
IMU_PAD_D = 7.0;                                    // the pad around the small M3 hole
// The turret screws, with their pan heads on the flat top of the rail. TU1 sits at (56.5, 15), where the module plate has a
// channel over its head. (The rail is 3.0 thick, with the weight pockets above it, so the head cannot be sunk into it.)
TU_POS = [[56.5,15],[109,-18],[109,16]];
TU_CH = PAN_M3_DK + 2*SLIDE_AIR; TU_CH_H = PAN_M3_K + SLIDE_AIR;   // 7.6 x 3.4: the channel in the underside of the module
L_TUR = kit_min("M3", Z_MS - (plate_top + NUT_TRAP_D - NUT_M3_T));   // 16 @ plate_top 45
SV_Y = -(sv_l/2 - sv_shaft_end);                    // the centre of the servo body
SVP_Y0 = SV_Y - sv_l/2 - 0.5;  SVP_Y1 = SV_Y + sv_l/2 + 0.5;   // the ends of the pocket for the servo (0.5 of room)
SVC_HW = W_SERVO[0]/2 + W_CLR;                      // 3.45, half the width of the servo cable slot
ST_BORE = ceil(20*(norm([W_STATOR[0]/2, W_STATOR[1]/2]) + W_CLR))/10;  // 8.6, the bore for the wires on the slip ring's fixed side
ST_EX_W = W_STATOR[0] + 2*W_CLR; ST_EX_H = 4.0;     // 8.4 x 4.0, the exit for those wires
RW_HW = W_ROTOR[0]/2 + W_CLR;                       // 6.6, half the width of the exit for the wires on the turning side (the height is set below, after HC_TOP)
ISW_LEAD = W_BATT[0] + 2*W_CLR;                     // 6.6, the notch for the battery lead
SRC_D = sr_flange_d + 2*1.0;                        // 26, the counterbore in the turning head around the fixed flange
SRC_Z1 = Z_COLTOP + sr_flange_t + PAN_M3_K + 1.0;   // 1.0 above the heads of the flange screws
SR_HR = sr_flange_d/2 - sr_flange_edge - sr_flange_hole_d/2;   // 8.9, how far the centres of the 3 flange holes are from the middle
SRW_D = sr_d + 0.5;                                 // the bore in the journal that the body of the slip ring hangs in
RW_CH_D = 8;                                        // the chamber for the turning wires, above the drive tube
RN_Z = SRC_Z1 + 1.4;                                       // the top of the 30-across neck of the turning head (a 45-degree cone leads up to 22 across above it)
AS_M3 = as_hole_d >= 3.1;
AS_SIZE = AS_M3 ? "M3" : "M2";  AS_PILOT = AS_M3 ? P_M3 : P_M2;
AS_K = AS_M3 ? PAN_M3_K : PAN_M2_K;  AS_L = AS_M3 ? 8 : 6;
CW_TRIM_L = 20; CW_NMAX = 5;    // the balancing: 1 to 5 M3 nuts per bolt, in six-sided wells. The bolt threads up through them from below
LN_L = 8; IMU_L = 8; HCL_L = 8; HCT_L = 16; CW_L = 16;
assert(L_TUR != undef, "no kit M3 long enough for the turret");
assert(Z_MS - L_TUR >= plate_top - plate_t + 0.5, "turret screw exits the acrylic");

// ================= building blocks =================
// The corner radius r is limited, so that a radius over half the width cannot collapse the square (and lose walls)
module rr(x0,x1,y0,y1,r=3){ rc = max(0.01, min(r, (x1-x0)/2-0.01, (y1-y0)/2-0.01));
  translate([x0+rc,y0+rc]) offset(r=rc) square([x1-x0-2*rc, y1-y0-2*rc]); }
// Pulls a flat shape up into a solid, with a stepped 45-degree chamfer on top (5 steps of ch/5, to match 0.2 mm layers).
// ch = 0 gives a plain solid (with no zero-height layers, which would leave paper-thin slivers)
module chx(h, ch=1.0){
  if (ch <= 0) linear_extrude(h) children();
  else {
    linear_extrude(h-ch) children();
    for(i=[0:4]) translate([0,0,h-ch+i*ch/5]) linear_extrude(ch/5+E) offset(delta=-(i+1)*ch/5) children();
  }
}
module slab(x0,x1,y0,y1,z0,z1,r=3,ch=1.0){ translate([0,0,z0]) chx(z1-z0,ch) rr(x0,x1,y0,y1,r); }
module box(x0,x1,y0,y1,z0,z1){ translate([x0,y0,z0]) cube([x1-x0,y1-y0,z1-z0]); }
module cyl(x,y,z0,z1,d,fn=$fn){ translate([x,y,z0]) cylinder(d=d,h=z1-z0,$fn=fn); }
module hole(x,y,z0,z1,d){ cyl(x,y,z0-E,z1+E,d,32); }
module m3nut(x,y,z0,h=NUT_TRAP_D){ translate([x,y,z0]) cylinder(d=NT_M3/cos(30),h=h,$fn=6); } // the flats face ±Y
// A straight-toothed gear with the standard tooth curve (involute) at pressure angle GEAR_PA. Each tooth is thinned by GEAR_BL/2. The bore must be a real hole (2 or more)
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
// The cross-section of the sliding joint (dovetail) in the XZ plane, at the origin (centred in x, starting at z = 0)
module dt2d(w0,w1,h){ polygon([[-w0/2,0],[w0/2,0],[w1/2,h],[-w1/2,h]]); }
module dt_along_y(y0,y1,w0,w1,h,z0){ translate([AXIS_X,y1,z0]) rotate([90,0,0]) linear_extrude(y1-y0) dt2d(w0,w1,h); }

// ================= THE DECK =================
// The deck is narrow (as wide as the clear plate) between the tyres, and wider in front and behind, where there are no tyres.
// The wide rear part is a shelf that carries the power bank. Part of it sticks out past the plate, so it has ribs on top.
DECK_X0 = -112;  DECK_X1 = 121;          // the rear and front edges of the deck
DECK_STEP_R = -37;  DECK_STEP_F = 37;    // where the deck narrows to pass the tyres (a tyre covers X from -35 to 35)
DECK_HW_SHELF = 92;  DECK_HW_MID = 49;  DECK_HW_FRONT = 75;   // half the width of each part
module deck_outline(){ union(){
  polygon([[DECK_X0,-DECK_HW_SHELF],[DECK_STEP_R,-DECK_HW_SHELF],[DECK_STEP_R,-DECK_HW_MID],[DECK_STEP_F,-DECK_HW_MID],
           [DECK_STEP_F,-DECK_HW_FRONT],[DECK_X1,-DECK_HW_FRONT],[DECK_X1,DECK_HW_FRONT],[DECK_STEP_F,DECK_HW_FRONT],
           [DECK_STEP_F,DECK_HW_MID],[DECK_STEP_R,DECK_HW_MID],[DECK_STEP_R,DECK_HW_SHELF],[DECK_X0,DECK_HW_SHELF]]); } }
// The power bank lies across the robot on top of the rear shelf, on ribs, inside a low wall. Cable ties go over it and through slots in the shelf.
BK_X1 = -40;  BK_X0 = BK_X1 - bank[0] - 2*T_SLIDE;  BK_CX = (BK_X0+BK_X1)/2;
BK_HY = bank[1]/2 + T_SLIDE;                       // half the length of the bank's space
BK_RIB_H = 5;  BK_RIB_T = 2.4;  BK_WALL_T = 2;  BK_WALL_H = 8;
BK_TIE_X = [BK_CX-16, BK_CX+16];  BK_TIE_Y = BK_HY + BK_WALL_T + 2.5;   // the slots for the cable ties
BANK_Z = bank[2];  BATT_Z = batt[2];
BK_OPEN = 20;                                       // the side walls stop this far from the middle, so the cable can leave at either end
module bank_shelf(){
  // ribs along X and across Y, to stiffen the part of the shelf that has no plate under it
  for(y=[-BK_HY+2,-48,-24,0,24,48,BK_HY-2]) box(BK_X0,BK_X1,y-BK_RIB_T/2,y+BK_RIB_T/2,deck_top-E,deck_top+BK_RIB_H);
  for(x=[BK_X0+2,BK_CX,BK_X1-2]) box(x-BK_RIB_T/2,x+BK_RIB_T/2,-BK_HY,BK_HY,deck_top-E,deck_top+BK_RIB_H);
  // the walls round the bank
  box(BK_X0-BK_WALL_T,BK_X0,-BK_HY-BK_WALL_T,BK_HY+BK_WALL_T,deck_top-E,deck_top+BK_RIB_H+BK_WALL_H);
  box(BK_X1,BK_X1+BK_WALL_T,-BK_HY-BK_WALL_T,BK_HY+BK_WALL_T,deck_top-E,deck_top+BK_RIB_H+BK_WALL_H);
  for(s=[1,-1]) for(sx=[1,-1]) box(sx>0?BK_CX+BK_OPEN:BK_X0,sx>0?BK_X1:BK_CX-BK_OPEN,s>0?BK_HY:-BK_HY-BK_WALL_T,s>0?BK_HY+BK_WALL_T:-BK_HY,deck_top-E,deck_top+BK_RIB_H+BK_WALL_H);
}
module deck(){
  difference(){
    union(){
      translate([0,0,plate_top]) chx(deck_t,0.8) offset(r=3) offset(delta=-3) deck_outline();
      for(p=PI_HOLES) { cyl(p[0],p[1],deck_top-E,deck_top+PI_SO,6.5); // Pi bosses
        translate([p[0],p[1],deck_top-E]) cylinder(d1=8.5,d2=6.5,h=1+E); }                          // a 1 mm rounded base
      bank_shelf();
      for(y=[-imu_hole_sp/2,imu_hole_sp/2]) cyl(IMU_HX,y,deck_top-E,deck_top+IMU_PAD,IMU_PAD_D); // the IMU pads, with a small M3 hole
      for(s=[1,-1]) box(IMU_X-imu_pcb[1]/2,IMU_X+imu_pcb[1]/2,s>0?imu_pcb[0]/2+T_SNUG:-(imu_pcb[0]/2+T_SNUG+1.2),s>0?imu_pcb[0]/2+T_SNUG+1.2:-(imu_pcb[0]/2+T_SNUG),deck_top-E,deck_top+IMU_PAD+1.0); // edge fences OUTSIDE the board, to line it up
      translate([0,0,deck_top-E]) linear_extrude(0.8) difference(){ rr(-35,25,-44.5,44.5,3); rr(-33.6,23.6,-43.1,43.1,2); }
      for(y=[-10,10]) cyl(30,y,deck_top-E,deck_top+DECK_PIN_H,3.6);  // the pins that locate the shim
      harness_dock_body();
      isw_clip();
    }
    for(p=PI_HOLES) hole(p[0],p[1],deck_top-2,deck_top+PI_SO+1,P_M25);
    isw_cuts();
    // Windows cut right through the deck, over the parts of the kit that stick up from the acrylic plate (estimated from photos, so each is about 3 mm oversize)
    for(s=[1,-1]) box(KIT_TAB_X0,KIT_TAB_X1,s>0?KIT_TAB_Y0:-KIT_TAB_Y1,s>0?KIT_TAB_Y1:-KIT_TAB_Y0,plate_top-O,deck_top+O);   // the motor clamps: a clear tab and a screw beside each motor
    for(x=KIT_CAS_X) for(y=KIT_CAS_Y) cyl(x,y,plate_top-O,deck_top+O,KIT_CAS_D);                                       // the four caster screws
    for(p=TU_POS){ hole(p[0],p[1],plate_top-O,deck_top+1,H_M3); m3nut(p[0],p[1],plate_top-O,NUT_TRAP_D+O); }  // nuts for the turret screws
    box(48.4,65.6,-70-O,8.4,plate_top-O,deck_top+10);             // the channel the servo slides through
    box(LT_X0-1.5,LT_X1+1.5,LT_TIP_Y-1,LT_ROOT_Y,plate_top-O,deck_top+O); // room for the latch, cut right through (so it can move to release)
    difference(){ box(L298_X0,L298_X0+l298_sq,L298_Y0,L298_Y0+l298_sq,plate_top-O,deck_top+O);   // the window for the L298N, leaving 4 small raised pads
      for(p=L298_HOLES) cyl(p[0],p[1],plate_top-1,deck_top+1,9); }
    for(p=L298_HOLES){ hole(p[0],p[1],plate_top-O,deck_top+1,H_M3); if (p[1] <= plate_hw_mid) m3nut(p[0],p[1],plate_top-O,NUT_TRAP_D+O); } // M3 x 8 pan-head screws go into nuts held in pockets. The two outer holes are past the edge of the plate, so their nuts just go on the screw under the deck
    box(30,44,26,37,plate_top-O,deck_top+2);
    for(s=[1,-1]) box(-30,-12,s>0?43.5:-48,s>0?48:-43.5,plate_top-O,deck_top+5);   // a pass-through for the motor leads on each side, 18 x 4.5
    for(y=[-imu_hole_sp/2,imu_hole_sp/2]) hole(IMU_HX,y,plate_top-O,deck_top+IMU_PAD,P_M3);   // M3 x 8 screws that cut their own thread, going right through
    // The deck, the plate and the battery cage clamp together in one stack: M3 pan-head screws go from the top of the deck into nuts held in pockets below
    for(s=[1,-1]) for(x=BC_X) hole(x,s*BC_Y,plate_top-O,deck_top+O,H_M3);   // the screws for the battery cage
    for(s=[1,-1]) hole(BT_PX,s*BT_PY,plate_top-O,deck_top+O,H_M3);          // the screws for the front ballast tray
    for(x=BK_TIE_X) for(s=[1,-1]) box(x-2.2,x+2.2,s*BK_TIE_Y-0.8,s*BK_TIE_Y+0.8,plate_top-O,deck_top+O);   // the slots for the cable ties over the bank
  }
}
// The clip for the on/off switch: an open U-shaped channel along X. The cable tie runs along its length: down through the
// notch for the rear lead, under the part of the deck that overhangs (there is no clear plate there, and the top of the wheel-sensor
// circuit board is 41 against 45 for the underside of the deck), and up through the front slot.
ISW_HW = isw[1]/2 + T_SNUG;
ISW_TS = 4.0;   // the front slot for the tie: from 0.5 to 4.0 past the end of the switch
module isw_clip(){
  for(s=[1,-1]) box(isw_c[0]-isw[0]/2,isw_c[0]+isw[0]/2,s>0?isw_c[1]+ISW_HW:isw_c[1]-ISW_HW-ISW_WALL,s>0?isw_c[1]+ISW_HW+ISW_WALL:isw_c[1]-ISW_HW,deck_top-E,deck_top+ISW_H);
}
module isw_cuts(){
  box(DECK_X0-O,isw_c[0]-isw[0]/2-1,isw_c[1]-ISW_LEAD/2,isw_c[1]+ISW_LEAD/2,plate_top-O,deck_top+O); // the battery lead, and the pass for the rear tie
  box(isw_c[0]+isw[0]/2+0.5,isw_c[0]+isw[0]/2+ISW_TS,isw_c[1]-2.5,isw_c[1]+2.5,plate_top-O,deck_top+O); // the front slot for the tie
}
assert(isw_c[0]-isw[0]/2-1 - DECK_X0 >= 4, "switch clip leaves < 4 mm lead notch");
assert(isw_c[1]-ISW_HW-ISW_WALL >= BK_HY + BK_WALL_T + 1, "switch clip hits the bank wall");
assert(isw_c[1]+ISW_HW+ISW_WALL <= DECK_HW_SHELF - 1.5, "switch clip past the deck edge");
assert(isw_c[1]-ISW_LEAD/2 >= BK_HY + BK_WALL_T + 1 && isw_c[1]+ISW_LEAD/2 <= DECK_HW_SHELF - 1.5, "switch tie slot / notch past the clip band");
assert(isw_c[1]-ISW_HW-ISW_WALL >= plate_hw_mid + 1, "switch clip over the acrylic (it needs the tie to pass under the deck)");
// The socket on the robot, with a key so the plug fits only one way: the male jumper-wire housings drop in from the open top, with their pins out of the +X face
module harness_dock_body(){
  z0 = deck_top;
  difference(){
    union(){
      box(DK_X0,DK_X1,DK_Y-DK_HW,DK_Y+DK_HW,z0-E,z0+DK_H);
      box(DK_X1-5,DK_X1,DK_Y+DK_HW-E,DK_Y+DK_HW+1.0,z0-E,z0+DK_H);       // the key rib, on the +Y side only
    }
    box(DK_X0+DK_REAR,DK_X1-DK_FRONT,DK_Y-CELL_Y/2,DK_Y+CELL_Y/2,z0+DK_FLOOR,z0+DK_H+O);
    box(DK_X0-O,DK_X1+O,DK_Y-1.99,DK_Y+1.99,z0+DK_FLOOR+0.75,z0+DK_H+O); // windows in the end walls (for the pins and wires)
    for(x=DK_PIN_X) translate([x,DK_Y-DK_HW-O,z0+DK_FLOOR+CELL_Z+1.0]) rotate([-90,0,0]) cylinder(d=FIL_H,h=2*DK_HW+2*O,$fn=20);
  }
}
// The plug on the module: a loose tail on the module's wiring. A skirt on three sides plus a key groove means it fits only one way
module harness_plug(){
  z0 = deck_top; xb = DK_X1+DK_FRONT+dp_len+DK_REAR;
  difference(){
    box(DK_X1-5,xb,DK_Y-DK_HW-1.8,DK_Y+DK_HW+3.2,z0,z0+DK_H);
    box(DK_X1-5-O,DK_X1,DK_Y-DK_HW-T_SLIDE,DK_Y+DK_HW+T_SLIDE,z0-O,z0+DK_H+O);  // the skirt that goes over the nose of the dock
    box(DK_X1-5-O,DK_X1,DK_Y+DK_HW,DK_Y+DK_HW+1.0+T_SLIDE,z0-O,z0+DK_H+O);      // the key groove
    box(DK_X1+DK_FRONT,xb-DK_REAR,DK_Y-CELL_Y/2,DK_Y+CELL_Y/2,z0+DK_FLOOR,z0+DK_H+O);
    box(DK_X1-O,xb+O,DK_Y-1.99,DK_Y+1.99,z0+DK_FLOOR+0.75,z0+DK_H+O);
    for(x=PL_PIN_X) translate([x,DK_Y-DK_HW-1.8-O,z0+DK_FLOOR+CELL_Z+1.0]) rotate([-90,0,0]) cylinder(d=FIL_H,h=2*DK_HW+5.0+2*O,$fn=20); // it stops 0.6 short of the +Y face
  }
}

// ================= THE TURRET (the fixed rail, and the shim that sets its height) =================
module rail_outline(){ difference(){ rr(MX0,MX1,MY0,MY1,3); translate([48.4,MY0-1]) square([65.6-48.4, 8.4-MY0+1]); } }
FX0 = AXIS_X + DT_W0/2 - 1.5;   // 92.5, the -X face of the bendy arm that presses the module
LT_BT = Z_RAIL0 + LT_T;          // the top of the latch arm (its bottom is level with the bottom of the rail, so it prints flat)
module turret_rail(){ // printed lying flat on its underside
  difference(){
    union(){
      translate([0,0,Z_RAIL0]) linear_extrude(RAIL_T) rail_outline();
      for(y=[-18,16]) slab(MX1-2,113,y-5,y+5,Z_RAIL0,Z_MS,2,0.4);  // the front ears
      dt_along_y(DT_Y0,MY1,DT_W0,DT_W1,DT_H,Z_MS-E);              // the male sliding joint (dovetail); its end face at -Y is the hard stop
      // the spring strip, standing 0.95 proud (0.35 of clearance plus 0.6 of press), with a 4 mm sloped start at -Y
      intersection(){
        hull(){ translate([T_DT+T_DT_PRE,0,0]) dt_along_y(DT_Y0+5,0,DT_W0,DT_W1,DT_H,Z_MS-E);
                dt_along_y(DT_Y0+1,DT_Y0+1.1,DT_W0,DT_W1,DT_H,Z_MS-E); }
        box(FX0,AXIS_X+20,DT_Y0,0,Z_MS-1,Z_MS+DT_H+1);
      }
    }
    // The bendy arm: a slit and a window cut through the rail plate free the +X side as a 24 mm springy arm, fixed at y = 0
    box(FX0-1.0,FX0,MY0-O,0,Z_RAIL0-O,Z_MS+DT_H+1);
    box(FX0+1.8,AXIS_X+DT_W1/2+1.5,MY0-O,0,Z_RAIL0-O,Z_MS+O);
    // A U-shaped cut that frees the latch arm (a 1.5 gap, with rounded corners of radius 2 at the root)
    translate([0,0,Z_RAIL0-O]) linear_extrude(RAIL_T+2) difference(){
      translate([LT_X0-1.5, LT_TIP_Y-2]) offset(r=2) offset(delta=-2) square([LT_X1-LT_X0+3, LT_ROOT_Y-LT_TIP_Y+2]);
      translate([LT_X0, LT_TIP_Y-3]) square([LT_X1-LT_X0, LT_ROOT_Y-LT_TIP_Y+3+E]);
    }
    box(LT_X0-O,LT_X1+O,LT_TIP_Y-3,LT_ROOT_Y,LT_BT,Z_MS+O);      // the arm is thinned from the top to 2.4
    for(p=TU_POS) hole(p[0],p[1],Z_RAIL0-O,Z_MS+O,H_M3);        // the pan heads sit on the flat top (TU1) and on the ears (TU2 and TU3)
    for(y=[-18,18]) cyl(30,y,Z_RAIL0-O,Z_RAIL0+PIN_H+0.3,3.6+2*T_SNUG);   // blind holes (not going right through) for the shim's pins
  }
  difference(){ box(LT_X0,LT_X1,LT_TIP_Y,MY0+1,Z_RAIL0,LT_BT);   // the arm beyond the edge of the rail
    for(y=[LT_TIP_Y+1:1.6:LT_TIP_Y+6]) box(LT_X0+1,LT_X1-1,y,y+0.8,LT_BT-0.6,LT_BT+O); }  // grooves for grip (the old ribs stood 0.6 into the path that the module slides along)
  hull(){ box(LT_X0,LT_X1,LT_HOOK_Y-(Z_MS+LT_HOOK_H-LT_BT)/tan(LT_RAMP),LT_HOOK_Y,LT_BT-E,LT_BT);  // the ramp
          box(LT_X0,LT_X1,LT_HOOK_Y-0.3,LT_HOOK_Y,LT_BT-E,Z_MS+LT_HOOK_H); }                 // the upright face
}
module turret_shim(){ // printed lying flat on its underside; the only part that changes with plate_top
  difference(){
    union(){
      translate([0,0,deck_top]) linear_extrude(shim_h) rail_outline();
      for(y=[-18,16]) slab(MX1-2,113,y-5,y+5,deck_top,Z_RAIL0,2,0);
      for(y=[-18,18]) cyl(30,y,Z_RAIL0-E,Z_RAIL0+PIN_H,3.6);      // pins that go up into the rail
    }
    for(y=[-10,10]) cyl(30,y,deck_top-O,Z_RAIL0+O,3.6+2*T_SNUG); // over the deck's pins
    for(p=TU_POS) hole(p[0],p[1],deck_top-O,Z_RAIL0+O,H_M3);
    box(LT_X0-1.5,LT_X1+1.5,LT_TIP_Y-1,LT_ROOT_Y,deck_top-O,Z_RAIL0+O); // room for the latch, cut right through
    for(x=[34,90]) box(x,x+12,-16,12,deck_top-O,Z_RAIL0+O);      // windows cut right through
  }
}

// ================= THE MODULE PLATE (shared by both modules) =================
// This part holds only the solid shapes. us_base and lidar_base cut away module_plate_cuts() AFTER all their solids are added,
// so that nothing added later (the collar, the pedestal) can fill the groove again.
Z_ROOF = Z_MS + DT_H + 0.4 - O + (DT_W1/2 + DT_CLR - 4);   // 67.9, the top of the peak of the groove's roof
module module_plate(){
  slab(MX0,MX1,MY0,MY1,Z_MS,Z_MS+MP_T,4,0.8);
  slab(76,100,MY0,MY1,Z_MS,70,3,0.8);                      // a spine over the groove
  slab(LT_X0-2,LT_X1+2,MY0,LT_HOOK_Y+3,Z_MS+MP_T-E,Z_MS+MP_T+2,1,0); // a pad: it makes the roof of the notch 2.8 thick instead of 0.8
  box(TU_POS[0][0]-TU_CH/2-1.2,TU_POS[0][0]+TU_CH/2+1.2,TU_POS[0][1]-TU_CH/2-1.2,MY1,Z_MS,Z_MS+TU_CH_H+1.2); // a rib: it makes a roof 1.2 thick over the TU1 channel
}
module module_plate_cuts(){
  union(){
    // The female sliding joint (dovetail): open at the +Y front face and closed at -Y (it sits against the end of the tongue at DT_Y0)
    dt_along_y(DT_Y0,MY1+1,DT_W0+2*DT_CLR,DT_W1+2*DT_CLR,DT_H+0.4,Z_MS-E);
    // A 45-degree pitched roof above the slanted sides leaves an 8 mm span, which prints without supports
    translate([AXIS_X,MY1+1,Z_MS+DT_H+0.4-E-O]) rotate([90,0,0]) linear_extrude(MY1+1-DT_Y0)
      polygon([[-(DT_W1/2+DT_CLR),0],[DT_W1/2+DT_CLR,0],[4,DT_W1/2+DT_CLR-4],[-4,DT_W1/2+DT_CLR-4]]);
    // The notch for the latch (the hook's face is at LT_HOOK_Y, with 0.15 of play on purpose)
    box(LT_X0-0.5,LT_X1+0.5,LT_HOOK_Y-(Z_MS+LT_HOOK_H-LT_BT)/tan(LT_RAMP)-0.5,LT_HOOK_Y+LT_PLAY,Z_MS-E,Z_MS+LT_HOOK_H+0.4); // it covers the whole ramp
    // A mark to show it is seated: a 0.6 x 0.6 groove on the -Y face. It lines up with the end of the rail when the module is fully on
    box(MX0+6,MX1-6,MY0-O,MY0+0.6,Z_MS+1.2,Z_MS+1.8);
    // The channel for the head of screw TU1: open at the +Y front face, with 1.0 of room round the head all along the slide
    box(TU_POS[0][0]-TU_CH/2,TU_POS[0][0]+TU_CH/2,TU_POS[0][1]-TU_CH/2,MY1+O,Z_MS-O,Z_MS+TU_CH_H);
  }
}
// ================= THE ULTRASONIC MODULE =================
module us_base(){
  difference(){
    union(){
      module_plate();
      cyl(AXIS_X,0,Z_MS+MP_T-E,Z_THRUST,40);                     // the collar; its top is the thrust ring (with a graphite face)
      cyl(AXIS_X,0,Z_THRUST-E,Z_COLTOP,24.4);                    // the journal (the stub the head turns on)
      for(y=[[-24,SVP_Y0+E],[SVP_Y1-E,13.5]]) slab(51,63,y[0],y[1],Z_MS+MP_T-E,SV_FL_Z,1.5,0);  // the towers for the servo (out to the edge of the pocket)
      slab(POST_X0,POST_X1+4,-6,13.5,Z_MS+MP_T-E,Z_MS+MP_T+6,2,0.6);                     // the foot of the gantry
      slab(40,46,14,20,Z_MS+MP_T-E,Z_MS+MP_T+6,1,0);              // a lug for the wiring's cable tie, at the rear left (towards the dock)
    }
    module_plate_cuts();
    translate([0,30,0]) rotate([90,0,0]) linear_extrude(60) polygon([[MX1-O,Z_MS+MP_T-O],[MX1+10,Z_MS+MP_T-O],[MX1+10,Z_MS+MP_T+10]]); // a 45-degree slope under the part of the collar that overhangs the plate: 1.8 over the head of TU2 while sliding
    box(40-O,46+O,15.5,18,Z_MS+MP_T+2,Z_MS+MP_T+4);               // the slot for the tie
    hole(AXIS_X,0,Z_ROOF+1.2,Z_COLTOP+1,ST_BORE);                 // the bore for the wires on the fixed side, with a floor 1.2 thick over the groove's roof
    box(AXIS_X-ST_EX_W/2,AXIS_X+ST_EX_W/2,0,22,Z_ROOF+1.2,Z_ROOF+1.2+ST_EX_H); // a flat exit for the wires towards +Y (the top is 73.1, and the top of the collar is 75)
    hole(AXIS_X,0,Z_COLTOP-sr_len-1.0,Z_COLTOP+1,SRW_D);          // the bore that the body of the slip ring hangs in
    for(k=[0:2]) hole(AXIS_X+SR_HR*cos(90+120*k),SR_HR*sin(90+120*k),Z_COLTOP-8,Z_COLTOP+1,P_M3); // small M3 holes for the 3 flange screws
    box(50.4,63.6,SVP_Y0,SVP_Y1,Z_MS-1,SV_FL_Z+1);                   // the pocket for the servo body (it hangs down to 55.0)
    for(s=[-1,1]) hole(SV_X,SV_Y+s*sv_hole_sp/2,SV_FL_Z-8,SV_FL_Z+1,P_M2);
    box(SV_X-SVC_HW,SV_X+SVC_HW,MY0-O,SVP_Y0+O,Z_MS-O,Z_MS+MP_T+O); // a slot for the servo cable under the tower, going out of the -Y face
    for(p=GT_SCR){ hole(p[0],p[1],Z_MS-O,Z_MS+MP_T+6+O,H_M3); cyl(p[0],p[1],Z_MS-O,Z_MS+GT_CB,CB_M3_D,32); } // the gantry's M3 x 12 pan-head screws, from below
  }
}
module us_gantry(){ // printed lying flat on its Y = -2.5 face
  difference(){
    union(){
      box(POST_X0,POST_X1,Y_BED,Y_BED+GT_W0,Z_MS+MP_T+6,NECK_Z0);
      hull(){ box(POST_X0,POST_X1,Y_BED,Y_BED+GT_W0,NECK_Z0-E,NECK_Z0); box(POST_X0,POST_X1,Y_BED,Y_BED+NECK_W,NECK_Z0+4,NECK_Z0+4+E); }
      box(POST_X0,POST_X1,Y_BED,Y_BED+NECK_W,NECK_Z0,NECK_Z1);   // a 5.0 neck: it blocks 2.92 degrees to each side, seen from 49 away
      hull(){ box(POST_X0,POST_X1,Y_BED,Y_BED+NECK_W,NECK_Z1-4,NECK_Z1-4+E); box(POST_X0,POST_X1,Y_BED,Y_BED+9,NECK_Z1,NECK_Z1+E); }
      box(POST_X0,POST_X1,Y_BED,Y_BED+9,NECK_Z1,Z_ARM1);
      box(POST_X0,AXIS_X+13,Y_BED,Y_BED+9,Z_ARM0,Z_ARM1);        // the arm, 14 deep
      hull(){ box(POST_X1-E,POST_X1,Y_BED,Y_BED+9,Z_ARM0-8,Z_ARM0); box(POST_X1,POST_X1+8,Y_BED,Y_BED+9,Z_ARM0-E,Z_ARM0); } // a 45-degree support at the root of the arm
      box(AXIS_X-11.5,AXIS_X+11.5,Y_BED,Y_BED+9,Z_ASB0+1.6,Z_ARM0+E); // the pad for the AS5600
    }
    for(x=[AXIS_X-as_hole_sp/2,AXIS_X+as_hole_sp/2]) hole(x,0,Z_ASB0,Z_ARM0+7,AS_PILOT);
    for(p=GT_SCR) hole(p[0],p[1],Z_MS+MP_T+6-O,GT_PIL_Z1,P_M3);   // small M3 holes for the screws that come from below
    box(POST_X0-E,POST_X0+2.2,-1.6,1.6,Z_MS+10,Z_ARM1-2);         // a groove for the AS5600 cable, on the rear face
    for(x=[44:11:66]) box(x,x+8,Y_BED-1,Y_BED+10,Z_ARM0+3,Z_ARM1-3); // windows in the arm to save plastic (the old one from 72 to 80 cut into the AS5600's small hole)
  }
}
RB = 24.4 + 2*T_BEAR;   // the bore of the turning head, on the 24.4-across journal
module us_rotor(){ // printed upright, with the thrust face on the print bed
  union(){
    difference(){
      union(){
        cyl(0,0,Z_THRUST,Z_GEAR0,40);                               // the thrust disc
        translate([0,0,Z_GEAR0-E]) linear_extrude(Z_GEAR1-Z_GEAR0) gear2d(Z_ROTOR,GEAR_M,20);
        cyl(0,0,Z_GEAR1-E,RN_Z,30);
        translate([0,0,RN_Z-E]) cylinder(d1=30,d2=22,h=4+2*E);      // a 45-degree neck: the wall is 3.4 thick over the bore cone
        cyl(0,0,RN_Z+4,Z_HUBTOP,22);
        for(s=[1,-1]) hull(){ box(s>0?10:-22.4,s>0?HC_X0:-10,-6,6,92+ZS,98+ZS); box(s>0?10:-15,s>0?15:-10,-6,6,84.8+ZS,85+ZS); } // the yokes, with 45-degree undersides
        hull(){ box(8,HC_X0,-9.5,9.5,110.5+ZS,116.5+ZS); box(10,11,-9.5,9.5,103.6+ZS,104+ZS); }  // the top bridge (from x 8, which is 1.35 behind the HCT small holes)
      }
      hole(0,0,Z_THRUST-1,Z_COLTOP,RB);
      hole(0,0,Z_COLTOP-E,SRC_Z1,SRC_D);                            // 1.0 of room round the fixed flange and the heads of its 3 screws
      hole(0,0,SRC_Z1-O,RW_Z1,RW_CH_D);                             // the chamber for the turning wires, above the drive tube
      box(0,23,-RW_HW,RW_HW,RW_Z0,RW_Z1);                           // a flat exit for the wires to the head
      hole(0,0,Z_HUBTOP-MAG_T-0.1,Z_HUBTOP+1,MAG_D+2*T_SNUG);       // the pocket for the magnet (plus super glue)
      for(y=[-3.5,3.5]) { translate([HCL_TIP-0.5,y,94.5+ZS]) rotate([0,90,0]) cylinder(d=P_M3,h=HC_X0-HCL_TIP+0.5+O,$fn=24); // for the carrier, lower
                          translate([-26,y,94.5+ZS]) rotate([0,90,0]) cylinder(d=P_M3,h=12,$fn=24); }                          // for the counterweight
      for(y=[-7,7]) translate([HCT_TIP-1.0,y,113.5+ZS]) rotate([0,90,0]) cylinder(d=P_M3,h=HC_X0-HCT_TIP+1.0+O,$fn=24);   // for the carrier, top
    }
    // The drive tube: it hangs from the ceiling of the counterbore down to the top of the slip ring's turning head. You glue it there with
    // super glue. The turning wires come out of the top of the head and pass up through the tube.
    difference(){ cyl(0,0,Z_SRTOP,SRC_Z1+E,sr_rot_d); hole(0,0,Z_SRTOP-O,SRC_Z1+2*E,sr_rot_d-4); }
  }
}
// The HC-SR04 carrier. The board drops in from the top between two side channels, and rests on a floor. Its back face is 2.4 away
// from the back plate (to clear the small chips). It is held by two pins of 1.75 filament over its top corners.
HC_X0 = 20.3; HC_BK = 3.9;   // the back plate is 3.9 thick: a 2.7 counterbore plus a 1.2 floor
HCL_TIP = HC_X0 + HC_BK - CB_M3_H - HCL_L;  // 13.5, in the turning head's own x
HC_PB = HC_X0 + HC_BK + us_back_h + 0.4;   // 26.6, the back face of the board
HC_PF = HC_PB + us_pcb[2];                 // 28.2, the front face of the board
HC_LIP = HC_PF + T_SNUG + 1.2;             // 29.55, the front of the side posts
HC_HW = us_pcb[0]/2 + T_SNUG;              // 22.65, half the width of the channel
HC_W  = HC_HW + 1.85;                      // 24.5
HC_IN = us_can_cc/2 + us_can_d/2 + 0.5;    // 21.5, the inner face of the posts, clear of the cans
HC_TOP = Z_HCB + us_pcb[1];                // 105.0, the edge with the pins
RW_Z0 = max(SRC_Z1 + 0.5, HC_TOP + 0.5);       // the exit for the turning wires: above the top edge of the HC-SR04, and above the ceiling of the counterbore
RW_Z1 = RW_Z0 + W_ROTOR[1] + 2*W_CLR;       // 3.9 tall
HC_CAP = HC_PB - T_SNUG - 0.1;             // 26.35, the front of the rear cap
HCT_TIP = HC_CAP - HCT_L;                  // 10.35
assert(HC_HW - HC_IN >= 0.8, "side posts overlap the board edge by < 0.8");
assert(norm([HC_PF+us_can_h, us_can_cc/2+us_can_d/2]) <= 47.5, "head sweep beyond R 47.5");
module us_head_carrier(){ // printed lying on its back (x = HC_X0)
  difference(){
    union(){
      box(HC_X0,HC_X0+HC_BK,-HC_W,HC_W,Z_HEAD0,HC_TOP+3);                              // the back plate
      for(s=[1,-1]) box(HC_X0,HC_LIP,s>0?HC_IN:-HC_W,s>0?HC_W:-HC_IN,Z_HEAD0,HC_TOP+3); // the side posts (3.0 thick)
      box(HC_X0,HC_LIP,-HC_W,HC_W,Z_HEAD0,Z_HCB);                                      // the floor
      for(s=[1,-1]) box(HC_PF,HC_LIP,s>0?8:-HC_W,s>0?HC_W:-8,Z_HCB-E,Z_HCB+1.5);       // lips at the bottom front (the centre is left free)
      box(HC_X0,HC_CAP,-9.5,9.5,HC_TOP-E,120+ZS);                                         // the rear cap: for the top screws and the wire exit
    }
    box(HC_PB-T_SNUG,HC_PF+T_SNUG,-HC_HW,HC_HW,Z_HCB,HC_TOP+3+O);                    // the channel for the board, open at the top
    for(s=[1,-1]) translate([HC_X0-O,s*(HC_HW-0.75),HC_TOP+1.25]) rotate([0,90,0]) cylinder(d=FIL_H,h=HC_LIP-HC_X0+2*O,$fn=20); // the retaining pins
    for(y=[-3.5,3.5]) { translate([HC_X0-O,y,94.5+ZS]) rotate([0,90,0]) cylinder(d=H_M3,h=HC_BK+2*O,$fn=32);
                        translate([HC_X0+HC_BK-CB_M3_H,y,94.5+ZS]) rotate([0,90,0]) cylinder(d=CB_M3_D,h=CB_M3_H+O,$fn=32); } // M3 x 8 pan-head screws, with the head 0.3 below the face
    for(y=[-7,7]) translate([HC_X0-O,y,113.5+ZS]) rotate([0,90,0]) cylinder(d=H_M3,h=HC_CAP-HC_X0+2*O,$fn=32);       // M3 x 16 pan-head screws
    box(HC_X0-O,HC_CAP+O,-RW_HW,RW_HW,RW_Z0,RW_Z1);                                  // the wire exit
  }
}
CW_X0 = -40; CW_X1 = -22.4; CW_HW = 15; CW_TOP = 106 + ZS;     // CW_HW is 15 so the balancing wells stay 1.0 clear of the screwdriver slot
CW_TY = 11.1; CW_CB = DRV_D + 2*0.2; CW_CB_X = -31;       // the line of balancing bolts, the width of the screwdriver slot, and where the head sits
CW_TX = [-35.5,-27.5];
CW_WELL_Z = CW_TOP - CW_NMAX*NUT_M3_T;                     // 94.0, the floor of the six-sided wells
module us_counterweight(){ // printed upright. Two M3 x 16 pan-head screws go into the yoke, driven through the 7.4 slot from the outer face.
                           // Four M3 x 20 pan-head screws come from below (in a 2.7 counterbore) and thread up through 1 to 5 nuts that you drop into six-sided wells
  difference(){
    box(CW_X0,CW_X1,-CW_HW,CW_HW,Z_HEAD0,CW_TOP);
    for(x=CW_TX) for(y=[-CW_TY,CW_TY]) { hole(x,y,Z_HEAD0-1,CW_WELL_Z+O,H_M3); cyl(x,y,Z_HEAD0-O,Z_HEAD0+CB_M3_H,CB_M3_D,32);
      m3nut(x,y,CW_WELL_Z,CW_TOP-CW_WELL_Z+O); }
    for(y=[-3.5,3.5]) translate([CW_X0-O,y,94.5+ZS]) rotate([0,90,0]) cylinder(d=H_M3,h=CW_X1-CW_X0+2*O,$fn=32);
    hull() for(y=[-3.5,3.5]) translate([CW_X0-O,y,94.5+ZS]) rotate([0,90,0]) cylinder(d=CW_CB,h=CW_CB_X-CW_X0+O,$fn=32); // the head, and a 7 mm slot for the screwdriver, out to x -31
  }
}
module us_pinion(){ // the cross-shaped pocket opens DOWNWARDS: the small gear drops over the horn once it is fitted, and hangs on the tops of the arms (with a 0.5 roof).
                    // The pocket opens downwards so the small gear hangs on the horn arms, clear of the servo case.
  hz = SV_TOP + horn_top_h;
  difference(){
    translate([SV_X,0,Z_PIN0]) linear_extrude(Z_PIN1-Z_PIN0) gear2d(Z_PINION,GEAR_M,2.4);
    hole(SV_X,0,Z_PIN0-O,Z_PIN1+O,horn_hub_d+2*T_SNUG);
    for(a=[0,90]) translate([SV_X,0,Z_PIN0-O]) rotate([0,0,a])
      translate([-(horn_span/2+T_SNUG),-(horn_arm_w/2+T_SNUG),0]) cube([horn_span+2*T_SNUG,horn_arm_w+2*T_SNUG,hz-Z_PIN0+O]);
  }
}

// ================= THE LIDAR MODULE =================
Z_LD0 = Z_PLANE - ld_optic_h;   // 71.0, the height of the LD19's base
// The weights: standard (DIN 934) M3 nuts, stacked flat in six-sided pockets behind the LD19, under a press-fit lid
NUT_AF = 5.5; NUT_T = 2.5;      // MEASURED
NUT_G  = 0.37;                  // MEASURED: the weight of one nut in grams (weigh 10 nuts and divide by 10)
BAL_COLS = 3; BAL_ROWS = 5; BAL_N = 10;      // 3 columns, 5 rows, 10 nuts in each: 150 nuts, which hold 55 g
// How the weights are filled, from the kit (about 30 g): spare M3 nuts plus M2.5 nuts (both fit the M3 six-sided pockets)
BAL_M3 = 60; BAL_M25 = 40;
NUT25_G = 0.20; NUT25_T = 2.0;  // MEASURED: the weight and thickness of an M2.5 nut
BAL_AF = NUT_AF + 0.3; BAL_AC = BAL_AF/cos(30); BAL_WEB = 1.2; BAL_WALL = 1.6;
BAL_PX = BAL_AF + BAL_WEB; BAL_PY = BAL_AC + BAL_WEB;
BAL_XM = 0.3;   // the flat sides of the pockets stay clear of the wall of the lid's recess
BX0 = MX0 + 0.4;   // 26.4
BX1 = BX0 + 2*BAL_WALL + 2*BAL_XM + (BAL_COLS-1)*BAL_PX + BAL_AF;   // it is still 50
BAL_YM = 0.6;   // the points of the pockets stay clear of the wall of the lid's recess
BY0 = -1 - (2*BAL_WALL + 2*BAL_YM + (BAL_ROWS-1)*BAL_PY + BAL_AC)/2;   // -22.35
BY1 = -2 - BY0;                                                   // 20.35
BZ0 = Z_MS + 1.2;                                                 // the floor is 1.2 thick
BAL_PT = BZ0 + BAL_N*NUT_T + 0.3;                                 // 84.5, the rim, which is also the underside of the lid
BAL_LID_T = 2.0; BAL_TOP = BAL_PT + BAL_LID_T;                    // 86.5
LP_X0 = BX1 + 2.5; LP_X1 = LP_X0 + 8;                             // the cable post, from 52.5 to 60.5
assert(BAL_COLS*BAL_ROWS*BAL_N*NUT_G >= 50, "ballast capacity < 50 g");
assert(BAL_TOP <= Z_PLANE - 8, "ballast box too close to the scan plane");
assert(BY0 >= MY0 + 1.5 && BY1 <= MY1 - 1.5, "ballast box past the module edge");
assert(LP_X1 <= 62 - 1.5, "no tie gap between cable post and pedestal");
module bal_inner(c=0){ rr(BX0+BAL_WALL+c,BX1-BAL_WALL-c,BY0+BAL_WALL+c,BY1-BAL_WALL-c,1); }
module lidar_base(){
  difference(){
    union(){
      module_plate();
      slab(62,104,-20,20,Z_MS+MP_T-E,Z_LD0,4,0.8);               // a solid pedestal; the LD19 sits on its top
      // ears for the front holes, with 45-degree undersides below the part that overhangs the edge of the plate
      hull(){ box(92,104,-23,-16,Z_MS+MP_T-E,Z_MS+MP_T); box(92,104,-27,-16,Z_MS+MP_T+4,Z_LD0); }
      hull(){ box(92,104, 16, 23,Z_MS+MP_T-E,Z_MS+MP_T); box(92,104, 16, 27,Z_MS+MP_T+4,Z_LD0); }  // tall enough for a small hole 7 mm deep
      slab(BX0,BX1,BY0,BY1,Z_MS+MP_T-E,BAL_TOP,2,0);              // the box for the weights
      slab(LP_X0,LP_X1,-7,7,Z_MS+MP_T-E,Z_LD0+8,2,0.6);           // a post that takes the strain off the cable
    }
    module_plate_cuts();
    for(s=[1,-1]) hole(AXIS_X+ld_front_dx,s*ld_front_sp/2,Z_LD0-9,Z_LD0+1,P_M25);
    hole(AXIS_X+ld_front_dx-ld_rear_dx,0,Z_LD0-9,Z_LD0+1,P_M25);  // M2.5 x 12 screws that cut their own thread
    for(i=[0:BAL_COLS-1]) for(j=[0:BAL_ROWS-1])
      translate([BX0+BAL_WALL+BAL_XM+BAL_AF/2+i*BAL_PX, BY0+BAL_WALL+BAL_YM+BAL_AC/2+j*BAL_PY, BZ0])
        rotate([0,0,30]) cylinder(d=BAL_AC,h=BAL_PT-BZ0+O,$fn=6);  // the flat sides face ±X
    translate([0,0,BAL_PT]) linear_extrude(BAL_LID_T+O) bal_inner();  // the recess for the lid
    box(BX0-O,BX0+BAL_WALL+O,-3,1,BAL_TOP-1.2,BAL_TOP+O);         // a notch for prying the lid off, in the rear wall
    box(LP_X0+2.5,LP_X1-2.5,-7-O,7+O,Z_LD0+5,Z_LD0+8+O);          // an open groove for the cable, along Y
    box(LP_X0-O,LP_X1+O,-1.25,1.25,Z_LD0+1.5,Z_LD0+3.5);          // a tunnel for a cable tie, along X
  }
}
module lidar_ballast_lid(){ // printed flat. It has 0.1 of clearance, and 4 ribs of 0.25 that crush, giving a 0.15 press fit
  x0 = BX0+BAL_WALL+T_PRESS; x1 = BX1-BAL_WALL-T_PRESS;
  translate([0,0,BAL_PT]) linear_extrude(BAL_LID_T) union(){
    bal_inner(T_PRESS);
    for(y=[BY0+10, BY1-10]){ translate([x0-0.25,y-0.5]) square([0.25+E,1]); translate([x1-E,y-0.5]) square([0.25+E,1]); }
  }
}

// ================= THE BATTERY CAGE (under the rear of the clear plate, behind the motors) =================
// It holds the holder for the two 18650 cells. The holder slides in from the rear and stops against the front wall. A strap
// (velcro or a cable tie) goes through the two windows in the side walls and across the open rear, to keep it in.
// Four M3 screws go down from the top of the deck, through the plate, into nuts in the four corner posts.
CG_CX = -52;                                              // the middle of the cage in X: behind the motors, under the rear of the plate
CG_IX = batt[0]/2 + T_SLIDE;  CG_IY = batt[1]/2 + T_SLIDE; // half the inside size
CG_W = 2;                                                 // the wall thickness
CG_FLOOR = 2;
PB = plate_top - plate_t;                                 // the underside of the clear plate
Z_CAGE = PB - batt[2] - 1.0 - CG_FLOOR;                   // the underside of the cage floor (the holder has 1.0 of room above it)
BC_X = [CG_CX-14, CG_CX+5];  BC_Y = CG_IY + CG_W + 4;    // the four screws
CG_X0 = CG_CX - CG_IX - CG_W;  CG_X1 = CG_CX + CG_IX + CG_W;
module battery_cage(){ // printed with the floor down
  difference(){
    union(){
      box(CG_X0,CG_X1,-CG_IY-CG_W,CG_IY+CG_W,Z_CAGE,Z_CAGE+CG_FLOOR);                                    // the floor
      box(CG_CX+CG_IX,CG_X1,-CG_IY-CG_W,CG_IY+CG_W,Z_CAGE,PB);                                           // the front wall
      for(s=[1,-1]) box(CG_X0,CG_X1,s>0?CG_IY:-CG_IY-CG_W,s>0?CG_IY+CG_W:-CG_IY,Z_CAGE,PB);             // the two end walls
      for(s=[1,-1]) for(x=BC_X) box(x-4,x+4,s*BC_Y-4,s*BC_Y+4,Z_CAGE,PB);                                 // the corner posts, with the nuts
    }
    for(s=[1,-1]) for(x=BC_X) { m3nut(x,s*BC_Y,Z_CAGE-O,(PB-3)-(Z_CAGE-O)); hole(x,s*BC_Y,PB-3-O,PB+O,H_M3); }   // a nut pocket open at the bottom, and the hole above it
    for(s=[1,-1]) box(CG_X0+4,CG_X0+8,s>0?CG_IY-O:-CG_IY-CG_W-O,s>0?CG_IY+CG_W+O:-CG_IY+O,Z_CAGE+4,Z_CAGE+14);   // the windows for the strap
    box(CG_CX+CG_IX-O,CG_X1+O,-6,6,Z_CAGE+CG_FLOOR,Z_CAGE+CG_FLOOR+8);                                    // the notch for the holder's leads
  }
}

// ================= THE FRONT BALLAST TRAY (under the front of the clear plate, between the motors and the caster) =================
// A closed box for loose nuts and bolts, to balance the robot. Fill it through the lid, which is on the underside:
// take out the two lid screws, tip nuts and bolts in or out, and screw the lid back on. The plate closes the top.
// Two M3 x 16 screws go down from the top of the deck, through the plate, into the two posts. Two M3 x 8 screws hold the lid.
BT_X0 = 67;  BT_X1 = 83;  BT_HY = 44.5;                 // 2 mm clear of the motors (they end at 65) and of the caster's sweep (it starts at 85)
BT_W = 1.5;  BT_TOP_T = 2;  BT_LID_T = 4;
BT_Z0 = 12;                                              // the underside of the walls and of the lid
BT_PX = 72.5;  BT_PY = 40;                               // the two screws
module ballast_tray(){ // printed with its top face down
  difference(){
    union(){
      box(BT_X0,BT_X1,-BT_HY,BT_HY,PB-BT_TOP_T,PB);                                                  // the top, against the plate
      difference(){ box(BT_X0,BT_X1,-BT_HY,BT_HY,BT_Z0,PB-BT_TOP_T+E);
                    box(BT_X0+BT_W,BT_X1-BT_W,-BT_HY+BT_W,BT_HY-BT_W,BT_Z0-O,PB-BT_TOP_T+2*E+O); }   // the four walls
      for(s=[1,-1]) box(BT_PX-2.5,BT_PX+2.5,s*BT_PY-2.5,s*BT_PY+2.5,BT_Z0+BT_LID_T,PB-BT_TOP_T+E);   // the posts
    }
    hole(L298_HOLES[0][0],L298_HOLES[0][1],PB-BT_TOP_T-O,PB+O,H_M3);                                  // room for the tip of the motor-driver screw LN1, which comes through the plate
    for(s=[1,-1]) { hole(BT_PX,s*BT_PY,PB-BT_TOP_T-O,PB+O,H_M3);                                     // the hole through the top
                    cyl(BT_PX,s*BT_PY,PB-BT_TOP_T-10,PB-BT_TOP_T+O,P_M3);                           // a small hole in the post, for the screw from the deck
                    cyl(BT_PX,s*BT_PY,BT_Z0+BT_LID_T-O,BT_Z0+BT_LID_T+8,P_M3); }                    // a small hole in the post, for the lid screw
  }
}
module ballast_lid(){ // printed flat, with the recessed side down
  difference(){
    box(BT_X0+BT_W+T_SNUG,BT_X1-BT_W-T_SNUG,-BT_HY+BT_W+T_SNUG,BT_HY-BT_W-T_SNUG,BT_Z0,BT_Z0+BT_LID_T);
    for(s=[1,-1]) { hole(BT_PX,s*BT_PY,BT_Z0-O,BT_Z0+BT_LID_T+O,H_M3); cyl(BT_PX,s*BT_PY,BT_Z0-O,BT_Z0+CB_M3_H,CB_M3_D,32); }
  }
}
assert(BT_X0 - motor_x1 >= 2.0, "ballast tray within 2 mm of the motors");
assert(caster_x - caster_r - BT_X1 >= 1.5, "ballast tray within 1.5 mm of the caster sweep");
assert(BT_HY <= plate_hw_mid - 4.5, "ballast tray too wide: its edge would meet a cone before the plate does");
assert(BT_PX - 3 >= BT_X0 + BT_W + 0.5 - 1 && BT_PY + 3 <= BT_HY - BT_W, "ballast posts too close to the walls");
assert(BT_PX - CB_M3_D/2 >= BT_X0 + BT_W + T_SNUG, "lid screw recess breaks the lid edge");
assert(BT_PX + PAN_M3_DK/2 <= L298_X0 - 0.5, "tray screw head within 0.5 of the motor-driver window");
assert(PB - BT_TOP_T - 10 > BT_Z0 + BT_LID_T + 8 + 1.0, "tray: the two small holes in a post meet");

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

// ================= THE TOLERANCE TEST PIECE (tol_coupon) =================
// Print TWO. Slide the tongue (dovetail) of piece A into the groove of piece B (turn B over), and press A's peg into B's hole.
// Press an M3 nut into the nut pocket, and drive M2, M2.5 and M3 screws (which cut their own thread) into the three small holes.
// If any of these is too tight or too loose, change the matching T_ number near the top of this file, and print again.
module tol_coupon(){
  roof = [[-(DT_W1/2+T_DT),0],[DT_W1/2+T_DT,0],[4,DT_W1/2+T_DT-4],[-4,DT_W1/2+T_DT-4]];
  difference(){
    union(){
      linear_extrude(3) rr(0,48,0,31,2);
      translate([9,14,3-E]) rotate([90,0,0]) linear_extrude(12) dt2d(DT_W0,DT_W1,DT_H);     // the male tongue, as on turret_rail
      box(22,48,0,14,0,10);                                                                  // the female block, as on the module plate
      cyl(6,23,0,6,10);                                                                      // the boss that holds the nut pocket
      for(x=[17,26,35]) cyl(x,23,0,8,7);                                                     // the bosses for the small screw holes
      cyl(43,19,3-E,8,5);                                                                    // the press-fit peg
      cyl(43,26.5,0,5,9);                                                                    // the boss with the press-fit hole
    }
    translate([35,14+O,-O]) rotate([90,0,0]) linear_extrude(14+2*O) dt2d(DT_W0+2*T_DT,DT_W1+2*T_DT,DT_H+0.4+O);
    translate([35,14+O,DT_H+0.4-O]) rotate([90,0,0]) linear_extrude(14+2*O) polygon(roof);
    hole(6,23,-1,7,H_M3); m3nut(6,23,-O,NUT_TRAP_D+O);
    hole(17,23,1,9,P_M2); hole(26,23,1,9,P_M25); hole(35,23,1,9,P_M3);
    hole(43,26.5,-1,6,5+2*T_PRESS);
  }
}

// ================= THE SCREWS (in the robot's frame, assembled, with rot_a = 0) =================
// Each entry is [id, size, length, head, P, D, path]
//  Every screw is a Phillips pan-head screw from the HanTof kit (KIT). The ids in SUPPLIED come with a part you buy.
//  P is the point on the screw's axis at the underside of its head (where the head bears). D is a unit arrow pointing from the head to the tip.
//  path lists every part the shank passes through, in order, with its role. "nut" marks the part that holds the nut in a pocket.
//  Ids starting US_ exist only in the ultrasonic assembly (asm_us), and LD only in asm_lidar. Kit hardware with no printed part
//  on its path (the TT motor bolts, the caster bolts, the wheel hubs) is not listed, because those holes are only in the kit's clear plate.
FASTENERS = concat(
 [for(i=[0:3]) [str("PI",i+1),"M2.5",8,"pan",[PI_HOLES[i][0],PI_HOLES[i][1],deck_top+PI_SO+PI_PCB],[0,0,-1],
   [["RPi4","bought:Raspberry Pi 4 PCB"],["deck","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("IMU",i+1),"M3",IMU_L,"pan",[IMU_HX,s*imu_hole_sp/2,deck_top+IMU_PAD+1.6],[0,0,-1],
   [["GY521","bought:GY-521 PCB"],["deck","pilot"]]]],
 [for(i=[0:3]) let(x=BC_X[floor(i/2)], s=(i%2==0)?1:-1) [str("BC",i+1),"M3",12,"pan",[x,s*BC_Y,deck_top],[0,0,-1],
   [["deck","clearance"],["acrylic_plate","clearance"],["battery_cage","nut"]]]],
 [for(i=[0:1]) let(s=i==0?1:-1) [str("BT",i+1),"M3",16,"pan",[BT_PX,s*BT_PY,deck_top],[0,0,-1],
   [["deck","clearance"],["acrylic_plate","clearance"],["ballast_tray","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?1:-1) [str("BL",i+1),"M3",8,"pan",[BT_PX,s*BT_PY,BT_Z0+CB_M3_H],[0,0,1],
   [["ballast_lid","clearance"],["ballast_tray","pilot"]]]],
 [for(i=[0:2]) [str("TU",i+1),"M3",L_TUR,"pan",[TU_POS[i][0],TU_POS[i][1],Z_MS],[0,0,-1],
   [["turret_rail","clearance"],["turret_shim","clearance"],["deck","nut"],["acrylic_plate","clearance"]]]],
 [for(i=[0:3]) let(out = L298_HOLES[i][1] > plate_hw_mid) [str("LN",i+1),"M3",LN_L,"pan",[L298_HOLES[i][0],L298_HOLES[i][1],deck_top+1.6],[0,0,-1],
   out ? [["L298N","bought:L298N module PCB"],["deck","clearance"],["loose_nut","nut"]]
       : [["L298N","bought:L298N module PCB"],["deck","nut"],["acrylic_plate","clearance"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_SV",i+1),"M2",8,"pan",[SV_X,SV_Y+s*sv_hole_sp/2,SV_FL_Z+sv_flange_t],[0,0,-1],
   [["FS90R","bought:FS90R mounting flange"],["us_base","pilot"]]]],
 [["US_HORN","M2",4,"pan",[SV_X,0,SV_TOP+horn_top_h],[0,0,-1],
   [["servo_horn","bought:FS90R horn screw (supplied with the servo)"],["FS90R","bought:FS90R output spline (own thread)"]]]],
 [for(i=[0:2]) [str("US_SR",i+1),"M3",8,"pan",[AXIS_X+SR_HR*cos(90+120*i),SR_HR*sin(90+120*i),Z_COLTOP+sr_flange_t],[0,0,-1],
   [["slip_ring","bought:slip-ring flange"],["us_base","pilot"]]]],
 [for(i=[0:1]) [str("US_GT",i+1),"M3",GT_L,"pan",[GT_SCR[i][0],GT_SCR[i][1],Z_MS+GT_CB],[0,0,1],
   [["us_base","clearance"],["us_gantry","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_AS",i+1),AS_SIZE,AS_L,"pan",[AXIS_X+s*as_hole_sp/2,0,Z_ASB0],[0,0,1],
   [["AS5600","bought:AS5600 board"],["us_gantry","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_HCL",i+1),"M3",HCL_L,"pan",[AXIS_X+HC_X0+HC_BK-CB_M3_H,s*3.5,94.5+ZS],[-1,0,0],
   [["us_head_carrier","clearance"],["us_rotor","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_HCT",i+1),"M3",HCT_L,"pan",[AXIS_X+HC_CAP,s*7,113.5+ZS],[-1,0,0],
   [["us_head_carrier","clearance"],["us_rotor","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_CW",i+1),"M3",CW_L,"pan",[AXIS_X+CW_CB_X,s*3.5,94.5+ZS],[1,0,0],
   [["us_counterweight","clearance"],["us_rotor","pilot"]]]],
 [for(i=[0:3]) let(x=CW_TX[floor(i/2)], s=(i%2==0)?1:-1) [str("US_CWT",i+1),"M3",CW_TRIM_L,"pan",[AXIS_X+x,s*CW_TY,Z_HEAD0+CB_M3_H],[0,0,1],
   [["us_counterweight","clearance"],["trim_nuts","nut"]]]],
 [for(i=[0:2]) let(p=[[AXIS_X+ld_front_dx,ld_front_sp/2],[AXIS_X+ld_front_dx,-ld_front_sp/2],[AXIS_X+ld_front_dx-ld_rear_dx,0]][i])
   [str("LD",i+1),"M2.5",12,"pan",[p[0],p[1],Z_LD0+ld_base_t],[0,0,-1],[["LD19","bought:LD19 base"],["lidar_base","pilot"]]]]
);
// ---- Check against the kit: every screw is a kit pan-head screw of a kit length, and no length is used more than 25 times ----
function in_kit(sz,l) = len([for(k=KIT) if(k[0]==sz) for(x=k[1]) if(x==l) 1]) > 0;
function is_supplied(id) = len([for(q=SUPPLIED) if(q==id) 1]) > 0;
function fcount(sz) = len([for(f=FASTENERS) if(f[1]==sz) 1]);
function fcount_l(sz,l) = len([for(f=FASTENERS) if(f[1]==sz && f[2]==l && !is_supplied(f[0])) 1]);
for(f=FASTENERS){ assert(f[3]=="pan", str(f[0], " is not a pan head: the kit has pan heads only"));
  assert(is_supplied(f[0]) || in_kit(f[1],f[2]), str(f[0], ": ", f[1], " x ", f[2], " is not in the screw kit")); }
for(k=KIT) for(l=k[1]) assert(fcount_l(k[0],l) <= KIT_PER_LEN, str(k[0], " x ", l, ": more than ", KIT_PER_LEN, " used"));
echo(str("FASTENERS @ plate_top ", plate_top, ": ", len(FASTENERS), " (M3 ", fcount("M3"), ", M2.5 ", fcount("M2.5"), ", M2 ", fcount("M2"), "); ",
  [for(k=KIT) for(l=k[1]) if(fcount_l(k[0],l)>0) str(k[0], "x", l, " x", fcount_l(k[0],l))]));
// ---- Nuts: those in pockets, those for balancing, and those for the weights must be within 100 of each size ----
function n_nut(sz) = len([for(f=FASTENERS) if(f[1]==sz && len([for(p=f[6]) if(p[1]=="nut") 1])>0) 1]);
NUTS_M3  = n_nut("M3") + (CW_NMAX-1)*2*len(CW_TX) + BAL_M3;   // 15 in pockets + 20 for balancing + 60 for weights = 95
NUTS_M25 = n_nut("M2.5") + BAL_M25;                           // 40
NUTS_M2  = n_nut("M2");                                       // 0
echo(str("NUTS: M3 ", NUTS_M3, ", M2.5 ", NUTS_M25, ", M2 ", NUTS_M2, "; ballast ", BAL_M3*NUT_G + BAL_M25*NUT25_G, " g"));
assert(NUTS_M3 <= KIT_NUTS && NUTS_M25 <= KIT_NUTS && NUTS_M2 <= KIT_NUTS, "more nuts than the kit has");
assert(BAL_M3*NUT_G + BAL_M25*NUT25_G >= 30, "ballast fill < 30 g");
assert(ceil(BAL_M3/BAL_N) + ceil(BAL_M25/floor((BAL_PT-BZ0)/NUT25_T)) <= BAL_COLS*BAL_ROWS, "ballast fill needs more pockets");
// Use a size other than M3 only where the hole in the part you buy is too small for M3
assert(ld_hole_d < 3.0 && sv_flange_hole_d < 3.0 && sr_flange_hole_d >= 3.0, "a bought part now takes M3 (or no longer does): change its screws");

// ---- How much thread holds (the small hole must be at least 2 screw-diameters deep, or a full nut), and the tip must stay at least 1.0 clear of anything it could reach ----
function eng_ok(pilot_top, tip, d) = pilot_top - tip >= 2*d;
assert(eng_ok(deck_top+PI_SO, deck_top+PI_SO+PI_PCB-8, 2.5) && (deck_top+PI_SO+PI_PCB-8) - (deck_top-2) >= 1.0, "PI M2.5 x 8");
IMU_TIP = deck_top+IMU_PAD+1.6-IMU_L;            // 46.0
assert(eng_ok(deck_top+IMU_PAD, IMU_TIP, 3) && IMU_TIP >= plate_top + 1.0 - EPS, "IMU M3 x 8");
assert(deck_top-12 <= PB-3 - NUT_M3_T - 0.5, "BC M3 x 12");
assert(eng_ok(PB-BT_TOP_T, deck_top-16, 3) && (deck_top-16) - (PB-BT_TOP_T-10) >= 1.0, "BT M3 x 16");
assert((BT_Z0+CB_M3_H+8) - (BT_Z0+BT_LID_T) >= 6 && (BT_Z0+BT_LID_T+8) - (BT_Z0+CB_M3_H+8) >= 1.0, "BL M3 x 8");
assert(Z_MS-L_TUR <= plate_top+NUT_TRAP_D-NUT_M3_T, "TU nut not fully engaged");
LN_TIP = deck_top+1.6-LN_L;                       // 41.6
assert(LN_TIP <= plate_top+NUT_TRAP_D-NUT_M3_T, "LN M3 x 8");
assert(eng_ok(SV_FL_Z, SV_FL_Z+sv_flange_t-8, 2) && (SV_FL_Z+sv_flange_t-8) - (SV_FL_Z-8) >= 0.5, "US_SV M2 x 8");
assert(eng_ok(Z_COLTOP, Z_COLTOP+sr_flange_t-8, 3) && (Z_COLTOP+sr_flange_t-8) - (Z_COLTOP-8) >= 0.5, "US_SR M3 x 8");
assert(SR_HR - P_M3/2 - SRW_D/2 >= 1.0 && sr_flange_d/2 - SR_HR - P_M3/2 >= 1.0 - EPS, "flange screw holes too close to the bore or to the edge of the journal");
GT_TIP = Z_MS+GT_CB+GT_L;                         // 74.4
assert(GT_TIP - (Z_MS+MP_T+6) >= 6 && GT_PIL_Z1 - GT_TIP >= 1.0 - EPS && GT_PIL_Z1 <= NECK_Z0 - 2, "US_GT M3 x 12");
assert(GT_CB - PAN_M3_K >= SLIDE_AIR - EPS, "gantry heads within 1.0 of the rail while sliding");
assert((Z_ASB0+AS_L) - (Z_ASB0+1.6) >= 2*(AS_M3?3:2) && (Z_ARM0+7) - (Z_ASB0+AS_L) >= 1.0 - EPS, "US_AS");
assert(66+8 <= AXIS_X-as_hole_sp/2-AS_PILOT/2-1.2, "arm window breaks into the AS5600 pilot");
assert(as_gap + 0.1 >= 0.5 && as_gap + 0.1 <= 3.0, "magnet-to-chip gap outside 0.5-3.0");
assert(HC_X0 - HCL_TIP >= 6 && norm([HCL_TIP, 3.5+P_M3/2]) - RB/2 >= 1.0, "US_HCL M3 x 8");
assert(HC_BK - CB_M3_H >= 1.2 - EPS, "carrier plate under the HCL heads < 1.2");
assert(HC_PB - us_back_h - (HC_X0+HC_BK-CB_M3_H+PAN_M3_K) >= 0.5, "HCL heads within 0.5 of the HC-SR04 back parts");
assert(HC_X0 - HCT_TIP >= 6 && (HCT_TIP - 1.0) - 8 >= 1.0, "US_HCT M3 x 16");
assert((CW_CB_X+CW_L) >= CW_X1+6 && -14 - (CW_CB_X+CW_L) >= 0.5, "US_CW M3 x 16");
assert(CW_CB >= DRV_D + 0.4 - EPS, "US_CW driver slot < 7.4");
CWT_TIP = Z_HEAD0 + CB_M3_H + CW_TRIM_L;          // 106.9
assert(CWT_TIP >= CW_TOP - EPS && CW_TOP - CW_WELL_Z >= CW_NMAX*NUT_M3_T - EPS, "trim bolt doesn't pass the full nut stack");
assert(CWT_TIP <= Z_ARM0 - 1.0, "trim bolt tips within 1.0 of the gantry arm");
assert(CW_TY - NT_M3/2 - (3.5 + CW_CB/2) >= 1.0 - EPS && CW_HW - CW_TY - NT_M3/2 >= 1.0 - EPS, "trim wells: < 1.0 wall");
assert(Z_HEAD0 + CB_ADD_H - Z_PIN1 >= 1.0, "trim heads within 1.0 of the pinion");
assert(eng_ok(Z_LD0, Z_LD0+ld_base_t-12, 2.5) && (Z_LD0+ld_base_t-12) - (Z_LD0-9) >= 1.0, "LD M2.5 x 12");

// ---- Clearances: at least 0.5 for parts that do not move, at least 1.0 round moving parts, at least 2.0 to the tyre, at least 1.5 round wires ----
assert(track/2 - wheel_w/2 - DECK_HW_MID >= 2.0 && DECK_STEP_F - wheel_d/2 >= 2.0 && -DECK_STEP_R - wheel_d/2 >= 2.0, "deck within 2 mm of the tyre");
assert(DK_X0 - wheel_d/2 >= 2.0, "dock within 2 mm of the tyre");
assert(-(isw_c[0]+isw[0]/2) - wheel_d/2 >= 2.0, "switch clip within 2 mm of the tyre");
assert(motor_x0 - CG_X1 >= 2.0, "battery cage within 2 mm of the motor");
assert((AXIS_X - POST_X1) - 46 >= 1.0, "gantry within 1.0 of the head sweep");
assert(norm([CW_X0, CW_HW]) <= 46 - 1.0 + EPS, "counterweight corner outside the head sweep");
assert((SRC_D - sr_flange_d)/2 >= 1.0 - EPS, "rotor within 1.0 of the fixed slip ring flange");
assert(SR_HR - PAN_M3_DK/2 - sr_rot_d/2 >= 1.0 - EPS, "drive tube within 1.0 of the flange screw heads");
assert(SRC_Z1 - (Z_COLTOP + sr_flange_t + PAN_M3_K) >= 1.0 - EPS && SRC_D/2 - (SR_HR + PAN_M3_DK/2) >= 1.0 - EPS, "rotor within 1.0 of the flange screw heads");
assert(RN_Z - SRC_Z1 >= 1.0, "rotor neck cone breaks into the counterbore");
assert(Z_ASB0 - AS_K - Z_HUBTOP >= 1.0, "AS5600 screw heads within 1.0 of the rotor hub");
assert(Z_ASB0 - (120+ZS) >= 1.0, "carrier cap within 1.0 of the AS5600 board");
assert(Z_PIN0 - Z_GEAR0 >= 1.0, "pinion within 1.0 of the thrust disc");
assert(CD - (GEAR_M*Z_PINION/2 + GEAR_M) - 15 >= 1.0 - EPS, "pinion tip within 1.0 of the rotor d30 neck");
assert(Z_MS - LT_BT >= 1.0 - EPS, "latch beam within 1.0 of the sliding module");
assert(3*LT_T*LT_HOOK_H/(2*pow(LT_ROOT_Y-LT_HOOK_Y,2)) <= 0.015, "latch strain > 1.5 %");
LT_L = LT_ROOT_Y - LT_TIP_Y; LT_A = LT_ROOT_Y - LT_HOOK_Y;
assert((LT_HOOK_H + 0.3) / (LT_A*LT_A*(3*LT_L-LT_A)/(2*pow(LT_L,3))) <= Z_RAIL0 - plate_top - 0.1, "latch tab can't travel far enough to release");
assert((65.6-48.4 - sv_w)/2 >= 1.0 && 8.4 - (SV_Y + sv_l/2) >= 1.0, "servo within 1.0 of its slide channel");
assert(ST_EX_H >= W_STATOR[1] + 2*W_CLR - EPS && ST_EX_W >= W_STATOR[0] + 2*W_CLR - EPS, "stator wire exit < 1.5 air");
assert(Z_ROOF+1.2+ST_EX_H <= Z_THRUST - 1.5, "stator wire exit breaks the thrust ring");
assert(RW_Z1 - RW_Z0 >= W_ROTOR[1] + 2*W_CLR - EPS && 7 - 1.25 - RW_HW >= 1.0, "rotor wire exit");
assert(SVC_HW*2 >= W_SERVO[0] + 2*W_CLR - EPS && SVC_HW <= 6 - 1.2, "servo cable slot");
// pan heads that stand up above the surface
assert(TU_POS[1][0] - PAN_M3_DK/2 - MX1 >= SLIDE_AIR, "TU2-3 heads within 1.0 of the sliding module plate");
assert((Z_MS+MP_T + (TU_POS[1][0]-PAN_M3_DK/2-MX1)) - (Z_MS+PAN_M3_K) >= SLIDE_AIR, "TU2 head within 1.0 of the chamfered collar");
assert(TU_CH_H - PAN_M3_K >= SLIDE_AIR - EPS && TU_CH/2 - PAN_M3_DK/2 >= SLIDE_AIR - EPS, "TU1 channel < 1.0 round the head");
assert(TU_POS[0][1] - TU_CH/2 >= 6.4 + 1.2 && TU_POS[0][1] - PAN_M3_DK/2 - 8.4 >= 1.0, "TU1 channel / head vs the servo pocket");
assert(TU_POS[0][0] - TU_CH/2 - 1.2 >= BX1 + 1.0 && TU_POS[0][1] - TU_CH/2 - 1.2 >= 7 + 1.0, "TU1 channel rib vs ballast box / cable post");
assert(DK_FLOOR - CB_M3_H >= 1.2 - EPS, "dock floor under the plug < 1.2");
assert(deck_top + PAN_M3_K <= deck_top + PI_SO - 0.5, "BC heads within 0.5 of the Pi");
// the bands of height that the sensors scan
assert(BAL_TOP <= Z_PLANE - 5 - 0.5 && LP_X1 > 0 && Z_LD0 + 8 <= Z_PLANE - 5 - 0.5, "printed part in the LiDAR band");
assert(NECK_Z0 + 4 <= Z_PLANE - 10 && NECK_Z1 - 4 >= Z_PLANE + 10, "gantry taper in the ultrasonic band");
assert(atan((NECK_W/2)/(AXIS_X - POST_X1)) <= 2.93, "ultrasonic blind slice wider than 2.92 deg");

// THE ORDER OF ASSEMBLY (using the screw ids; use a Phillips #1 screwdriver, 5 across the tip and 7 across the shaft)
//  1 Put the nuts into the nut pockets under the deck (TU1-3, LN1-4) and in the battery cage (BC).
//  2 Put the deck on the clear plate, with the battery cage under it: BC1-4 (before the Pi).
//  3 The GY-521: IMU1-2 (screws that cut their own thread).  4 The Pi: PI1-4.  5 (the L298N waits until step 15).  6 The shim and rail: TU1-3 (before any module).
//  The ultrasonic module, built on the bench: 7 Put the servo in its pocket: US_SV1-2. 8 Put the horn on the splined shaft: US_HORN (the small gear waits until after the head).
//  9 Put the slip ring on the journal: US_SR1-2. 10 Build the turning head on the bench: the carrier US_HCL1-2 (before the board drops in),
//    US_HCT1-2; the counterweight US_CW1-2 through the slot; 1 to 5 nuts into each balancing well, then US_CWT1-4 from below
//    (they thread up through the nuts); then put the head onto the journal (the boss goes into the socket), turn it sideways (about 90 degrees), and drop the small gear over the horn, turning it until the teeth mesh (its flange would block the gear if the gear were fitted first).
//  11 Put the AS5600 on the gantry from below: US_AS1-2. 12 Put the gantry on the base from below: US_GT1-2.
//  The LiDAR module, built on the bench: the weights (60 M3 and 40 M2.5 nuts), the lid, LD1-3.
//  13 Slide the module on from -Y until the latch clicks (the head of TU1 runs in the channel on the underside). 14 Push the wiring plug onto the dock in the -X direction.  15 The L298N: LN1-4 (the plug passes through its space, so it goes last).

// ================= ASSEMBLIES, AND CHOOSING WHICH PART TO MAKE =================
module asm_common(){ color("Gainsboro") deck(); color("Gainsboro") battery_cage(); color("Gainsboro") ballast_tray(); color("Gainsboro") ballast_lid(); color("DimGray") harness_plug();
  color("Silver") turret_shim(); color("Silver") turret_rail(); }
module asm_us(){ asm_common(); color("Orange"){ us_base(); us_gantry();
  translate([SV_X,0,0]) rotate([0,0,180/Z_PINION - rot_a*Z_ROTOR/Z_PINION]) translate([-SV_X,0,0]) us_pinion();  // turned so that the gear teeth mesh
  translate([AXIS_X,0,0]) rotate([0,0,rot_a]) { us_rotor(); us_head_carrier(); us_counterweight(); } } }
module asm_lidar(){ asm_common(); color("Orange"){ lidar_base(); lidar_ballast_lid(); } }

// Turning each part into the way it prints (its bottom face at z = 0)
module on_bed(z0){ translate([0,0,-z0]) children(); }
if (part=="asm_us") asm_us();
else if (part=="asm_lidar") asm_lidar();
else if (part=="deck") on_bed(plate_top) deck();
else if (part=="turret_shim") on_bed(deck_top) turret_shim();
else if (part=="turret_rail") on_bed(Z_RAIL0) turret_rail();
else if (part=="harness_plug") on_bed(deck_top) harness_plug();
else if (part=="battery_cage") on_bed(Z_CAGE) battery_cage();
else if (part=="ballast_tray") rotate([180,0,0]) translate([0,0,-PB]) ballast_tray();   // with the top face down
else if (part=="ballast_lid") on_bed(BT_Z0) ballast_lid();
else if (part=="us_base") on_bed(Z_MS) us_base();
else if (part=="us_gantry") rotate([90,0,0]) translate([0,-Y_BED,0]) us_gantry();
else if (part=="us_rotor") on_bed(Z_THRUST) us_rotor();
else if (part=="us_head_carrier") rotate([0,-90,0]) translate([-HC_X0,0,0]) us_head_carrier();
else if (part=="us_counterweight") on_bed(Z_HEAD0) us_counterweight();
else if (part=="us_pinion") on_bed(Z_PIN0) us_pinion();
else if (part=="lidar_base") on_bed(Z_MS) lidar_base();
else if (part=="lidar_ballast_lid") on_bed(BAL_PT) lidar_ballast_lid();
else if (part=="tol_coupon") tol_coupon();
else if (part=="cone") cone();
else if (part=="wall_corner") wall_corner();
