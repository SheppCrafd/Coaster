// sensorbot.scad — parametric source for every printed part
// Frame: mm, +X forward, +Y left, +Z up, origin = rear-axle midpoint on the floor.
// Render one part in PRINT orientation (bed face at z=0):
//   openscad -D 'part="deck"' -o stl/deck.stl sensorbot.scad
// Assemblies in the robot frame:  part="asm_us"  or  part="asm_lidar"
// hardware/build_stl.py renders every part and both assemblies. PLA only.

part = "asm_us";
rot_a = 0;  // assemblies only: rotor angle in degrees (the pinion follows at -rot_a*34/28)
$fn = 64;
E = 0.01;   // union overlap
O = 0.1;    // cutter overrun past every face it cuts through

// ================= (MEASURE) kit & component parameters =================
plate_top      = 45.0;  // MEASURE acrylic plate top above floor. Valid 40.0–52.0 (asserted)
plate_t        = 3.0;   // MEASURE
plate_x0       = -62;   // MEASURE rear edge (listing ~212 x 152)
plate_x1       = 150;   // MEASURE front edge
plate_hw_front = 76;    // MEASURE half-width ahead of wheels
plate_hw_mid   = 58;    // MEASURE half-width between wheel cut-outs
track          = 150;   // MEASURE wheel centre-to-centre
wheel_d        = 66;    // MEASURE
wheel_w        = 26;    // MEASURE
caster_x       = 130;   // MEASURE
motor_x0       = -69;   // MEASURE TT+encoder rear end
motor_x1       = 11;    // MEASURE TT gearbox front end
motor_in_y     = 34;    // MEASURE inboard face of motor, |Y|
// slip ring (listing B07KNTXYHP: OD 12.5, length 15, flange 24)
sr_d           = 12.5;  // MEASURE body OD
sr_len         = 15.0;  // MEASURE flange underside -> rotating end top
sr_flange_d    = 24.0;  // MEASURE
sr_flange_t    = 1.5;   // MEASURE
sr_flange_hole = 18.0;  // MEASURE flange hole spacing (2x M2)
sr_rot_d       = 8.0;   // MEASURE rotating-end drive boss dia
sr_flange_hole_d = 2.2; // MEASURE flange hole dia (M2 only)
// servo FS90R
sv_l = 22.8; sv_w = 12.2; sv_h = 22.5;          // DATASHEET body
sv_flange_span = 32.2; sv_hole_sp = 27.8;         // DATASHEET
sv_flange_z    = 16.0;  // flange underside above body bottom
sv_shaft_end   = 5.9;   // MEASURE shaft centre from body end
sv_spline_h    = 4.0;   // MEASURE spline+horn hub above body top
sv_flange_t    = 2.5;   // MEASURE flange thickness
sv_flange_hole_d = 2.0; // MEASURE flange hole dia (M2 only)
// HC-SR04
us_pcb = [45, 20, 1.6]; us_can_d = 16; us_can_h = 12; us_can_cc = 26;
// AS5600
as_board = 23.0;        // MEASURE
as_hole_sp = 18.0;      // MEASURE
as_gap = 2.0;           // chip face to hub top, so the M3 pan heads clear the hub by 1.1; magnet 2.1 from the chip
as_hole_d = 3.2;        // MEASURE AS5600 board hole dia. >= 3.1 -> M3 pan, else M2 pan
// LD19
ld_body = 38.59; ld_front_sp = 46.80; ld_rear_dx = 31.92;
ld_optic_h  = 24.0;     // MEASURE window centre above base
ld_front_dx = 10.64;    // MEASURE front holes ahead of spin axis
ld_hole_d = 2.5;        // MEASURE LD19 base hole dia (2.5 -> M2.5, too small for M3)
ld_base_t = 3.0;        // MEASURE LD19 base thickness at the holes (screw head seat to underside)
// IMU GY-521
imu_pcb = [21.2, 15.6]; imu_hole_sp = 15.2; imu_hole_off = 5.6; // MEASURE
IMU_X = 7.0; IMU_PAD = 4.4;    // GY-521 on two pads under the Pi, centred (IMU_X, 0), long edge along Y; M3 x 8 self-tap, tip 1.0 above the acrylic
imu_hole_d = 3.0;               // MEASURE GY-521 mounting hole dia (common board 3.0) -> takes M3
IMU_CHIP_H = 1.1;               // tallest top-side part (regulator) above the PCB
// L298N / Pi
l298_sq = 43; l298_hole = 37.5; l298_hole_d = 3.0;   // MEASURE hole dia (common module 3.0-3.2) -> M3
L298_X0 = 48; L298_Y0 = 25;     // board corner; the board rests on 4 deck islands at deck_top
L298_HOLES = [for(i=[0,1]) for(j=[0,1]) [L298_X0+(l298_sq-l298_hole)/2+i*l298_hole, L298_Y0+(l298_sq-l298_hole)/2+j*l298_hole]];
pi_hole = [58, 49];             // RPi 4 mechanical drawing: 58 along Y, 49 along X, holes 2.7 -> M2.5
PI_X0 = -29.5; PI_Y0 = -19;     // first Pi hole
PI_SO = 9.5;                    // standoff height (IMU pads 4.4 for an M3 x 8, heads 0.8+0.3 under the Pi)
PI_PCB = 1.4;                   // MEASURE Pi PCB thickness
PI_HOLES = [for(i=[0,1]) for(j=[0,1]) [PI_X0+i*pi_hole[1], PI_Y0+j*pi_hole[0]]];
// arena
paper_gap = 3.0;        // MEASURE real paper thickness + clearance
// HC-SR04 details
us_can_z   = 10.0;  // MEASURE can axis above the board edge OPPOSITE the header
us_back_h  = 2.0;   // MEASURE tallest part on the back (SMD ICs, trimmed can leads)
// slip ring rotating end
sr_boss_h  = 2.5;   // MEASURE drive boss (dia sr_rot_d) height above the body
// FS90R cross horn (from the servo bag), arms trimmed to horn_span
horn_top_h = 4.0;   // MEASURE horn top above servo case top, horn pressed fully on
horn_arm_t = 1.6;   // MEASURE arm thickness
horn_arm_w = 5.5;   // MEASURE arm width at the hub (widest point)
horn_span  = 19.0;  // trim the arms to this tip-to-tip length
horn_hub_d = 7.0;   // MEASURE hub OD
horn_screw_h = 1.4; // MEASURE horn screw head height
sv_wire_z  = 4.5;   // MEASURE servo cable centre above the body bottom (exits the end away from the shaft)
// power
bank = [59, 91, 22];            // MEASURE power bank X (short) x Y (long, ports on a +/-Y end) x Z
// Pi 4 runs from the USB-C bank; motors from the 2x18650 holder (B0F3NV69L1) via its own inline lead switch
isw    = [24, 11, 9];           // MEASURE inline switch body: length (along the lead, X) x width x height
isw_c  = [-80, 48.75];          // clip centre on the deck top, rear-left corner (no acrylic below)
ISW_WALL = 1.6;  ISW_H = 6;     // clip side walls; one zip tie runs along X over the switch top
caster_r   = 16;                // MEASURE caster swivel sweep radius about caster_x
// wire bundles (MEASURE), each laid flat as a ribbon: [width, thickness]
W_STATOR = [5.4, 0.9];   // slip-ring stator side, 6 x 28 AWG
W_ROTOR  = [3.6, 0.9];   // slip-ring rotor side -> HC-SR04, 4 used
W_SERVO  = [3.9, 1.3];   // FS90R ribbon
W_BATT   = [3.6, 1.8];   // 18650 holder lead, 2 x 22 AWG
W_CLR    = 1.5;          // required air round every bundle

// ================= TOLERANCES (TUNE after printing tol_coupon) =================
T_SLIDE  = 0.30;  // per side: sliding fits (tray in grooves, bank in cradle)
T_SNUG   = 0.15;  // per side: snug / locating (pins, PCB channels, horn, magnet, nut traps)
T_PRESS  = 0.10;  // per side: press fits (slip-ring boss, lid)
T_DT     = 0.25;  // per side: dovetail flanks
T_DT_PRE = 0.50;  // preload strip interference beyond T_DT
T_BEAR   = 0.30;  // per side: rotor bore on the journal
GEAR_BL  = 0.20;  // total circular backlash at the pitch circle, split between both gears
GEAR_CL  = 0.25;  // tip clearance, in modules
GEAR_PA  = 20;    // pressure angle
// hole sizes: ONE value per type; every hole of that type uses the parameter
H_M2 = 2.4; H_M25 = 2.9; H_M3 = 3.4;   // clearance holes
P_M2 = 1.7; P_M25 = 2.1; P_M3 = 2.5;   // self-tap pilots in PLA
NUT_M3_AF = 5.5; NUT_M3_T = 2.4;        // MEASURE DIN 934 M3
NT_M3 = NUT_M3_AF + 2*T_SNUG;           // M3 nut trap across flats (5.8)
NUT_TRAP_D = 2.6;                       // M3 nut trap depth
// screw kit: HanTof 900 pcs (BOM 17, B0FF4T2HMJ). Phillips PAN head only, 25 per length, 100 nuts per size.
KIT = [["M2",[6,8,10,12]],["M2.5",[6,8,12,16]],["M3",[8,12,16,20]]];
KIT_PER_LEN = 25; KIT_NUTS = 100;
SUPPLIED = ["US_HORN"];                 // screws that come with a bought part (exempt from KIT)
PAN_M3_K = 2.4;  PAN_M3_DK = 5.6;       // pan heads in the kit
PAN_M25_K = 2.0; PAN_M25_DK = 5.0;
PAN_M2_K = 1.6;  PAN_M2_DK = 4.0;
CB_ADD_D = 0.6; CB_ADD_H = 0.3;         // counterbore = head dia + 0.6, depth = head height + 0.3
CB_M3_D = PAN_M3_DK + CB_ADD_D;   CB_M3_H = PAN_M3_K + CB_ADD_H;     // 6.2 x 2.7
CB_M25_D = PAN_M25_DK + CB_ADD_D; CB_M25_H = PAN_M25_K + CB_ADD_H;   // 5.6 x 2.3
CB_M2_D = PAN_M2_DK + CB_ADD_D;   CB_M2_H = PAN_M2_K + CB_ADD_H;     // 4.6 x 1.9
SLIDE_AIR = 1.0;                        // head to any face that moves past it
DRV_D = 7.0;                            // Phillips #1: 7 shaft, 5 tip
FIL_D = 1.75; FIL_H = FIL_D + 2*T_PRESS; // filament retaining-pin holes (press)
EPS = 1e-6;   // float slack for asserts that hold with exact equality
function kit_min(sz, need) = let(c=[for(k=KIT) if(k[0]==sz) for(x=k[1]) if(x>=need-EPS) x]) len(c)>0 ? min(c) : undef;
assert(NUT_TRAP_D >= 2.5 && NUT_TRAP_D >= NUT_M3_T + 0.1, "M3 nut trap < 2.5 deep");
assert(imu_hole_d >= 3.0, "GY-521 holes < 3.0: M3 won't pass, switch IMU to M2.5");
assert(l298_hole_d >= 3.0, "L298N holes < 3.0: M3 won't pass");

// ================= locks & design datums =================
Z_PLANE = 95.0;   AXIS_X = 88.0;   ORBIT_R = 40.0;
deck_t  = 3.0;
deck_top = plate_top + deck_t;
Z_MS    = 59.0;             // module underside = rail land (Z datum of both modules)
RAIL_T  = 3.0;
Z_RAIL0 = Z_MS - RAIL_T;    // 56.0
shim_h  = Z_RAIL0 - deck_top;   // the ONLY part that changes with plate_top
assert(plate_top >= 40 && plate_top <= 52.0, "plate_top outside 40–52: servo/L298N lose 3 mm air (see sheet)");
assert(shim_h >= 1.0, "shim too thin");
// module footprint
MX0 = 26; MX1 = 105; MY0 = -24; MY1 = 22; MP_T = 3.0;
// dovetail (male on rail, blind female groove in module)
DT_W0 = 12; DT_H = 4; DT_ANG = 60; DT_CLR = T_DT;
// The module slides in moving +Y (from -Y). The groove is OPEN at the module's +Y (leading) face and
// closed at -Y; the closed end seats on the tongue's -Y end face (hard stop) at DT_Y0.
DT_Y0 = MY0 + 3.0;
assert(DT_Y0 - MY0 >= 2.5, "groove end wall < 2.5");
DT_W1 = DT_W0 + 2*DT_H/tan(DT_ANG);  // 16.62
// latch (cantilever in rail)
LT_X0 = 69.5; LT_X1 = 78.5; LT_ROOT_Y = 0; LT_TIP_Y = -32; LT_T = 2.0;
LT_HOOK_Y = -19.5; LT_HOOK_H = 1.4; LT_PLAY = 0.15; LT_RAMP = 45;
// hook 19.5 from the root: 1.4 deflection = 1.10 % strain, 10 N on the hook, ~19 N push (45 deg, mu 0.3).
// release: 3.8 mm at the tab tip (6 N), room under the tab = Z_RAIL0 - plate_top (deck relief is through).
// servo & gears
GEAR_M = 1; Z_ROTOR = 34; Z_PINION = 28;
CD = GEAR_M*(Z_ROTOR+Z_PINION)/2;        // 31
SV_X = AXIS_X - CD;                      // 57 (astern)
HC_FLOOR = 0.8;
Z_HCB    = Z_PLANE - us_can_z;           // 85.0 HC-SR04 bottom edge (cans on z 95)
Z_HEAD0  = Z_HCB - HC_FLOOR;             // 84.2 rotor lowest point in the sweep
Z_PIN1   = 82.0;                         // pinion top
Z_PIN0   = Z_PIN1 - 3.5;                 // 78.5: 1.0 over the servo case; the pinion hangs on the horn arm tops
SV_TOP   = Z_PIN1 - 0.5 - horn_top_h;    // 77.5 (horn top 0.5 below the pinion top)
SV_BOT   = SV_TOP - sv_h;                // 55.0
SV_FL_Z  = SV_BOT + sv_flange_z;         // 71.0
Z_THRUST = 75.0;                         // rotor disc on collar (graphite)
Z_GEAR0  = 76.5;  Z_GEAR1 = Z_PIN1;      // 5.5 face
Z_COLTOP = 96.0;                         // slip-ring flange seat
Z_SRTOP  = Z_COLTOP + sr_len;            // 111.0 rotating end
Z_HUBTOP = 118.5; MAG_D = 6; MAG_T = 2.5;
Z_CHIP   = Z_HUBTOP + as_gap;            // 120.0
Z_ASB0   = Z_CHIP + 1.5;                 // board underside 121.5
Z_ARM0   = 124.0; Z_ARM1 = 138.0;        // arm: 14 deep (stiffness by depth)
POST_X0  = 26; POST_X1 = 39;             // r 49..62 astern
NECK_W   = 5.0; NECK_Z0 = 80; NECK_Z1 = 110; // 90–100 band ±10
Y_BED    = -NECK_W/2;                    // gantry printed flat on this plane
GT_W0    = 15;                           // lower post width (below the 90-100 band)
GT_SCR   = [[31.5,9.5],[35.5,1.5]];      // gantry screws: M3 pan up through the module plate into post pilots
GT_CB    = PAN_M3_K + SLIDE_AIR;         // 3.4 counterbore from below: head 1.0 above the sliding underside
GT_L     = 12;  GT_PIL_Z1 = Z_MS+GT_CB+GT_L+1.0;   // pilot top 75.4, post solid to 80
// harness: 2 cols (Y) x 6 rows (Z) of Dupont housings, lying along X, pins pointing +X
dp_len = 14.0;          // MEASURE Dupont housing length
dp_pin = 6.0;           // MEASURE male pin length past housing (engagement = dp_pin - 1.6)
CELL_Y = 2*2.54 + 0.4;  CELL_Z = 6*2.54 + 0.4;
DK_WALL = 1.6; DK_FLOOR = CB_M3_H + 1.2; DK_REAR = 1.2; DK_FRONT = 0.8;  // floor 3.9: plug slot over the CR1 head
DK_HW = CELL_Y/2 + DK_WALL;           // 4.34
DK_H  = DK_FLOOR + CELL_Z + 3.0;      // 19.84, open top, 1.75 filament retaining pins
// dock sits on the deck beside the Pi's +Y (SD-card) end, behind the turret; pins point +X.
// Plug inserted spans X 18..39, Y 45.06..58.74: clear of the module slide path (Y <= 22),
// the Pi collar (Y <= 44.5, 0.56 air), the tie slot (x <= 6.7) and the tyre (Y >= 62, 3.26 air).
DK_X0 = 7.0; DK_X1 = DK_X0 + DK_REAR + dp_len + DK_FRONT;   // 7..23
DK_Y  = 51.2;
// retaining-pin holes: dock pins stay >= 1.0 behind the plug skirt (starts DK_X1-5) and over the housings
DK_PIN_X = [DK_X0+DK_REAR+FIL_H/2+1.0, DK_X1-5-1.0-FIL_H/2];   // 10.175, 16.025
PL_PIN_X = [DK_X1+5, DK_X1+11];                                 // 28, 34
PLUG_X1 = DK_X1 + DK_FRONT + dp_len + DK_REAR;              // 39
PLUG_Y0 = DK_Y - DK_HW - 1.8;  PLUG_Y1 = DK_Y + DK_HW + 3.2; // key-side wall 1.8
assert(PLUG_X1 <= 129, "harness plug past the deck front");
assert(PLUG_Y0 >= 44.5 + 0.5, "harness plug within 0.5 of the Pi collar");
for(x=DK_PIN_X){ assert(x + FIL_H/2 <= DK_X1 - 5 - 1.0 + EPS, "dock pin hole under the plug skirt");
  assert(x - FIL_H/2 >= DK_X0 + DK_REAR - EPS && x + FIL_H/2 <= DK_X1 - DK_FRONT + EPS, "dock pin not over the housings"); }
for(x=PL_PIN_X){ assert(x - FIL_H/2 >= DK_X1 + DK_FRONT && x + FIL_H/2 <= PLUG_X1 - DK_REAR, "plug pin not over the housings");
  assert(x - FIL_H/2 >= DK_X1 + 1.0, "plug pin hole covered by the dock nose"); }
assert(PLUG_Y0 >= MY1 + 2, "harness plug in the module slide path");
assert(PLUG_Y1 <= track/2 - wheel_w/2 - 3, "harness plug within 3 mm of the tyre");
assert(DK_X0 >= 6.7 + 0.3, "dock covers the deck tie slot");
DECK_PIN_H = 0.9;       // deck -> shim locating pins (shim_h >= 1.0)
PIN_H = 2.0;            // shim -> rail locating pins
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
assert(SV_BOT + sv_wire_z >= Z_MS && SV_BOT + sv_wire_z <= Z_MS + MP_T, "servo cable not at the plate slot");
// ================= derived: fasteners, holes and clearances =================
IMU_HX = IMU_X - imu_pcb[1]/2 + imu_hole_off;      // 4.8
IMU_PAD_D = 7.0;                                    // pad round the M3 pilot
// turret screws, pan heads on the rail land. TU1 sits at (56.5,15), where the module plate carries a
// channel over its head (the rail is 3.0 thick, with the ballast pockets above, so it can't be recessed).
TU_POS = [[56.5,15],[109,-18],[109,16]];
TU_CH = PAN_M3_DK + 2*SLIDE_AIR; TU_CH_H = PAN_M3_K + SLIDE_AIR;   // 7.6 x 3.4 module-underside channel
L_TUR = kit_min("M3", Z_MS - (plate_top + NUT_TRAP_D - NUT_M3_T));   // 16 @ plate_top 45
SV_Y = -(sv_l/2 - sv_shaft_end);                    // -5.5 servo body centre
SVC_HW = W_SERVO[0]/2 + W_CLR;                      // 3.45 servo cable slot half-width
ST_BORE = ceil(20*(norm([W_STATOR[0]/2, W_STATOR[1]/2]) + W_CLR))/10;  // 8.6 stator wire bore
ST_EX_W = W_STATOR[0] + 2*W_CLR; ST_EX_H = 4.0;     // 8.4 x 4.0 stator exit
RW_HW = W_ROTOR[0]/2 + W_CLR; RW_Z0 = Z_SRTOP + 0.2; RW_Z1 = RW_Z0 + W_ROTOR[1] + 2*W_CLR; // 6.6 x 3.9 rotor exit
ISW_LEAD = W_BATT[0] + 2*W_CLR;                     // 6.6 battery-lead notch
SRC_D = sr_flange_d + 2*1.0;                        // 26: rotor counterbore round the static flange
SRC_Z1 = Z_COLTOP + sr_flange_t + PAN_M2_K + 1.0;   // 100.1: 1.0 over the flange-screw heads
SRB_D = sr_d + 2*1.0;                               // 14.5: rotor bore round the static slip-ring body
RN_Z = 101.5;                                       // rotor d30 neck top (45 deg cone to d22 above)
AS_M3 = as_hole_d >= 3.1;
AS_SIZE = AS_M3 ? "M3" : "M2";  AS_PILOT = AS_M3 ? P_M3 : P_M2;
AS_K = AS_M3 ? PAN_M3_K : PAN_M2_K;  AS_L = AS_M3 ? 8 : 6;
CW_TRIM_L = 20; CW_NMAX = 5;    // trim: 1..5 M3 nuts per bolt in hex wells; the bolt threads up through them from below
LN_L = 8; IMU_L = 8; HCL_L = 8; HCT_L = 16; CW_L = 16;
assert(L_TUR != undef, "no kit M3 long enough for the turret");
assert(Z_MS - L_TUR >= plate_top - plate_t + 0.5, "turret screw exits the acrylic");

// ================= helpers =================
// r is clamped, so a radius over half the width can't collapse the square (and lose walls)
module rr(x0,x1,y0,y1,r=3){ rc = max(0.01, min(r, (x1-x0)/2-0.01, (y1-y0)/2-0.01));
  translate([x0+rc,y0+rc]) offset(r=rc) square([x1-x0-2*rc, y1-y0-2*rc]); }
// extrude a 2D child with a stepped 45° top chamfer (5 steps of ch/5, matches 0.2 layers)
// ch = 0 is a plain extrude (no zero-height layers, which would leave zero-thickness slivers)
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
module m3nut(x,y,z0,h=NUT_TRAP_D){ translate([x,y,z0]) cylinder(d=NT_M3/cos(30),h=h,$fn=6); } // flats on ±Y
// involute spur gear, GEAR_PA, teeth thinned by GEAR_BL/2 each; bore must be a real hole (>= 2)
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
// dovetail profile in XZ at origin (x centred, z from 0)
module dt2d(w0,w1,h){ polygon([[-w0/2,0],[w0/2,0],[w1/2,h],[-w1/2,h]]); }
module dt_along_y(y0,y1,w0,w1,h,z0){ translate([AXIS_X,y1,z0]) rotate([90,0,0]) linear_extrude(y1-y0) dt2d(w0,w1,h); }

// ================= DECK =================
module deck_outline(){ union(){
  polygon([[-98,-58],[37,-58],[37,-69],[115,-69],[115,69],[37,69],[37,58],[-98,58]]); } }
module deck(){
  difference(){
    union(){
      translate([0,0,plate_top]) chx(deck_t,0.8) offset(r=3) offset(delta=-3) deck_outline();
      for(p=PI_HOLES) { cyl(p[0],p[1],deck_top-E,deck_top+PI_SO,6.5); // Pi bosses
        translate([p[0],p[1],deck_top-E]) cylinder(d1=8.5,d2=6.5,h=1+E); }                          // 1 mm root fillet
      for(x=[-60,-10]) box(x,x+6,-57,-51,deck_top-E,deck_top+4);   // tie bridges (right channel)
      for(x=[-60,-10]) box(x,x+6, 51, 57,deck_top-E,deck_top+4);   // tie bridges (left channel)
      for(y=[-imu_hole_sp/2,imu_hole_sp/2]) cyl(IMU_HX,y,deck_top-E,deck_top+IMU_PAD,IMU_PAD_D); // IMU pads, M3 pilot
      for(s=[1,-1]) box(IMU_X-imu_pcb[1]/2,IMU_X+imu_pcb[1]/2,s>0?imu_pcb[0]/2+T_SNUG:-(imu_pcb[0]/2+T_SNUG+1.2),s>0?imu_pcb[0]/2+T_SNUG+1.2:-(imu_pcb[0]/2+T_SNUG),deck_top-E,deck_top+IMU_PAD+1.0); // edge fences OUTSIDE the PCB: yaw alignment
      translate([0,0,deck_top-E]) linear_extrude(0.8) difference(){ rr(-35,25,-44.5,44.5,3); rr(-33.6,23.6,-43.1,43.1,2); }
      for(y=[-10,10]) cyl(30,y,deck_top-E,deck_top+DECK_PIN_H,3.6);  // shim locating pins
      harness_dock_body();
      isw_clip();
    }
    for(p=PI_HOLES) hole(p[0],p[1],deck_top-2,deck_top+PI_SO+1,P_M25);
    isw_cuts();
    for(p=TU_POS){ hole(p[0],p[1],plate_top-O,deck_top+1,H_M3); m3nut(p[0],p[1],plate_top-O,NUT_TRAP_D+O); }  // turret screw nuts
    box(48.4,65.6,-70-O,8.4,plate_top-O,deck_top+10);             // servo slide channel
    box(LT_X0-1.5,LT_X1+1.5,LT_TIP_Y-1,LT_ROOT_Y,plate_top-O,deck_top+O); // latch relief, through (release travel)
    difference(){ box(L298_X0,L298_X0+l298_sq,L298_Y0,L298_Y0+l298_sq,plate_top-O,deck_top+O);   // L298N window + 4 islands
      for(p=L298_HOLES) cyl(p[0],p[1],plate_top-1,deck_top+1,9); }
    for(p=L298_HOLES){ hole(p[0],p[1],plate_top-O,deck_top+1,H_M3); m3nut(p[0],p[1],plate_top-O,NUT_TRAP_D+O); } // M3 x 8 pan into captive nuts
    box(30,44,26,37,plate_top-O,deck_top+2);
    box(-30,-12,-55,-47,plate_top-O,deck_top+5);                  // motor-lead pass 18 x 8
    for(y=[-imu_hole_sp/2,imu_hole_sp/2]) hole(IMU_HX,y,plate_top-O,deck_top+IMU_PAD,P_M3);   // M3 x 8 self-tap, through
    // lightening pockets from the top, 1.2 floor; rows skip |y| 22..34 (belly screws) and the switch
    for(x=[-92,-70]) for(y=[[-50,-34],[-22,-2],[2,22],[34,50]]) if(!(y[0]==34)) box(x,x+18,y[0],y[1],deck_top-1.8,deck_top+O); // +Y rear row left solid under the switch clip
    // deck, plate and frames clamp in one stack: M3 pan heads on the deck top into captive nuts below
    for(s=[1,-1]){ for(x=BF_X) hole(x,s*28,plate_top-O,deck_top+O,H_M3); for(x=CR_EAR_X) hole(x,s*CR_EAR_Y,plate_top-O,deck_top+O,H_M3); }
  }
}
// inline-switch clip: open U channel along X. The tie runs lengthwise: down the rear lead notch,
// under the deck overhang (no acrylic, encoder PCB top 41 vs deck underside 45), up the front slot.
ISW_HW = isw[1]/2 + T_SLIDE;
ISW_TS = 4.0;   // front tie slot: 0.5 .. 4.0 past the switch end
module isw_clip(){
  for(s=[1,-1]) box(isw_c[0]-isw[0]/2,isw_c[0]+isw[0]/2,s>0?isw_c[1]+ISW_HW:isw_c[1]-ISW_HW-ISW_WALL,s>0?isw_c[1]+ISW_HW+ISW_WALL:isw_c[1]-ISW_HW,deck_top-E,deck_top+ISW_H);
}
module isw_cuts(){
  box(-98-O,isw_c[0]-isw[0]/2-1,isw_c[1]-ISW_LEAD/2,isw_c[1]+ISW_LEAD/2,plate_top-O,deck_top+O); // battery lead + rear tie pass
  box(isw_c[0]+isw[0]/2+0.5,isw_c[0]+isw[0]/2+ISW_TS,isw_c[1]-2.5,isw_c[1]+2.5,plate_top-O,deck_top+O); // front tie slot
}
assert(isw_c[0]-isw[0]/2-1 - (-98) >= 4, "switch clip leaves < 4 mm lead notch");
assert(isw_c[1]-ISW_HW-ISW_WALL >= 40 + 1, "switch clip hits the breadboard");
assert(isw_c[1]+ISW_HW+ISW_WALL <= 58 - 1.5, "switch clip past the deck edge");
assert(isw_c[1]-ISW_LEAD/2 >= 40 + 1 && isw_c[1]+ISW_LEAD/2 <= 58 - 1.5, "switch tie slot / notch past the clip band");
assert(isw_c[0]+isw[0]/2+ISW_TS <= plate_x0 - 1, "switch clip front tie slot over the acrylic");
// robot-side keyed dock: male Dupont housings drop in from the open top, pins out the +X face
module harness_dock_body(){
  z0 = deck_top;
  difference(){
    union(){
      box(DK_X0,DK_X1,DK_Y-DK_HW,DK_Y+DK_HW,z0-E,z0+DK_H);
      box(DK_X1-5,DK_X1,DK_Y+DK_HW-E,DK_Y+DK_HW+1.0,z0-E,z0+DK_H);       // key rib, +Y side only
    }
    box(DK_X0+DK_REAR,DK_X1-DK_FRONT,DK_Y-CELL_Y/2,DK_Y+CELL_Y/2,z0+DK_FLOOR,z0+DK_H+O);
    box(DK_X0-O,DK_X1+O,DK_Y-1.99,DK_Y+1.99,z0+DK_FLOOR+0.75,z0+DK_H+O); // end-wall windows (pins / wires)
    for(x=DK_PIN_X) translate([x,DK_Y-DK_HW-O,z0+DK_FLOOR+CELL_Z+1.0]) rotate([-90,0,0]) cylinder(d=FIL_H,h=2*DK_HW+2*O,$fn=20);
  }
}
// module-side plug: free pigtail on the module harness; 3-sided skirt + key groove = one way only
module harness_plug(){
  z0 = deck_top; xb = DK_X1+DK_FRONT+dp_len+DK_REAR;
  difference(){
    box(DK_X1-5,xb,DK_Y-DK_HW-1.8,DK_Y+DK_HW+3.2,z0,z0+DK_H);
    box(DK_X1-5-O,DK_X1,DK_Y-DK_HW-T_SLIDE,DK_Y+DK_HW+T_SLIDE,z0-O,z0+DK_H+O);  // skirt over the dock nose
    box(DK_X1-5-O,DK_X1,DK_Y+DK_HW,DK_Y+DK_HW+1.0+T_SLIDE,z0-O,z0+DK_H+O);      // key groove
    box(DK_X1+DK_FRONT,xb-DK_REAR,DK_Y-CELL_Y/2,DK_Y+CELL_Y/2,z0+DK_FLOOR,z0+DK_H+O);
    box(DK_X1-O,xb+O,DK_Y-1.99,DK_Y+1.99,z0+DK_FLOOR+0.75,z0+DK_H+O);
    for(x=PL_PIN_X) translate([x,DK_Y-DK_HW-1.8-O,z0+DK_FLOOR+CELL_Z+1.0]) rotate([-90,0,0]) cylinder(d=FIL_H,h=2*DK_HW+5.0+2*O,$fn=20); // stopped 0.6 short of the +Y face
    box(DK_X1-5-O,xb+O,CR_EAR_Y-CB_M3_D/2,CR_EAR_Y+CB_M3_D/2,z0-O,z0+CB_M3_H);  // slot over the CR1 pan head, open both ends (plug slides -X over it)
  }
}

// ================= TURRET (fixed rail + height shim) =================
module rail_outline(){ difference(){ rr(MX0,MX1,MY0,MY1,3); translate([48.4,MY0-1]) square([65.6-48.4, 8.4-MY0+1]); } }
FX0 = AXIS_X + DT_W0/2 - 1.5;   // 92.5, -X face of the preload flexure
LT_BT = Z_RAIL0 + LT_T;          // latch beam top (beam bottom = rail bottom, prints flat)
module turret_rail(){ // printed flat on its underside
  difference(){
    union(){
      translate([0,0,Z_RAIL0]) linear_extrude(RAIL_T) rail_outline();
      for(y=[-18,16]) slab(MX1-2,113,y-5,y+5,Z_RAIL0,Z_MS,2,0.4);  // front ears
      dt_along_y(DT_Y0,MY1,DT_W0,DT_W1,DT_H,Z_MS-E);              // male dovetail; -Y end face = hard stop
      // preload strip, 0.95 proud (= 0.35 clearance + 0.6 preload), 4 mm lead-in at -Y
      intersection(){
        hull(){ translate([T_DT+T_DT_PRE,0,0]) dt_along_y(DT_Y0+5,0,DT_W0,DT_W1,DT_H,Z_MS-E);
                dt_along_y(DT_Y0+1,DT_Y0+1.1,DT_W0,DT_W1,DT_H,Z_MS-E); }
        box(FX0,AXIS_X+20,DT_Y0,0,Z_MS-1,Z_MS+DT_H+1);
      }
    }
    // flexure: slit + window through the rail plate free the +X flank as a 24 mm cantilever, root at y = 0
    box(FX0-1.0,FX0,MY0-O,0,Z_RAIL0-O,Z_MS+DT_H+1);
    box(FX0+1.8,AXIS_X+DT_W1/2+1.5,MY0-O,0,Z_RAIL0-O,Z_MS+O);
    // U-cut freeing the latch beam (1.5 gap, R2 root corners)
    translate([0,0,Z_RAIL0-O]) linear_extrude(RAIL_T+2) difference(){
      translate([LT_X0-1.5, LT_TIP_Y-2]) offset(r=2) offset(delta=-2) square([LT_X1-LT_X0+3, LT_ROOT_Y-LT_TIP_Y+2]);
      translate([LT_X0, LT_TIP_Y-3]) square([LT_X1-LT_X0, LT_ROOT_Y-LT_TIP_Y+3+E]);
    }
    box(LT_X0-O,LT_X1+O,LT_TIP_Y-3,LT_ROOT_Y,LT_BT,Z_MS+O);      // beam thinned from the top to 2.4
    for(p=TU_POS) hole(p[0],p[1],Z_RAIL0-O,Z_MS+O,H_M3);        // pan heads on the land (TU1) and the ears (TU2-3)
    for(y=[-18,18]) cyl(30,y,Z_RAIL0-O,Z_RAIL0+PIN_H+0.3,3.6+2*T_SNUG);   // blind holes for the shim pins
  }
  difference(){ box(LT_X0,LT_X1,LT_TIP_Y,MY0+1,Z_RAIL0,LT_BT);   // beam beyond the rail edge
    for(y=[LT_TIP_Y+1:1.6:LT_TIP_Y+6]) box(LT_X0+1,LT_X1-1,y,y+0.8,LT_BT-0.6,LT_BT+O); }  // grip grooves (the old ribs stood 0.6 into the slide path)
  hull(){ box(LT_X0,LT_X1,LT_HOOK_Y-(Z_MS+LT_HOOK_H-LT_BT)/tan(LT_RAMP),LT_HOOK_Y,LT_BT-E,LT_BT);  // ramp
          box(LT_X0,LT_X1,LT_HOOK_Y-0.3,LT_HOOK_Y,LT_BT-E,Z_MS+LT_HOOK_H); }                 // vertical face
}
module turret_shim(){ // printed flat on its underside; the only part that changes with plate_top
  difference(){
    union(){
      translate([0,0,deck_top]) linear_extrude(shim_h) rail_outline();
      for(y=[-18,16]) slab(MX1-2,113,y-5,y+5,deck_top,Z_RAIL0,2,0);
      for(y=[-18,18]) cyl(30,y,Z_RAIL0-E,Z_RAIL0+PIN_H,3.6);      // pins up into the rail
    }
    for(y=[-10,10]) cyl(30,y,deck_top-O,Z_RAIL0+O,3.6+2*T_SNUG); // over the deck pins
    for(p=TU_POS) hole(p[0],p[1],deck_top-O,Z_RAIL0+O,H_M3);
    box(LT_X0-1.5,LT_X1+1.5,LT_TIP_Y-1,LT_ROOT_Y,deck_top-O,Z_RAIL0+O); // latch relief, through
    for(x=[34,90]) box(x,x+12,-16,12,deck_top-O,Z_RAIL0+O);      // through windows
  }
}

// ================= MODULE PLATE (shared by both modules) =================
// solids only. us_base / lidar_base subtract module_plate_cuts() AFTER all their solids,
// so nothing unioned later (collar, pedestal) can refill the groove.
Z_ROOF = Z_MS + DT_H + 0.4 - O + (DT_W1/2 + DT_CLR - 4);   // 67.9 groove roof peak
module module_plate(){
  slab(MX0,MX1,MY0,MY1,Z_MS,Z_MS+MP_T,4,0.8);
  slab(76,100,MY0,MY1,Z_MS,70,3,0.8);                      // spine over the groove
  slab(LT_X0-2,LT_X1+2,MY0,LT_HOOK_Y+3,Z_MS+MP_T-E,Z_MS+MP_T+2,1,0); // pad: notch roof 0.8 -> 2.8
  box(TU_POS[0][0]-TU_CH/2-1.2,TU_POS[0][0]+TU_CH/2+1.2,TU_POS[0][1]-TU_CH/2-1.2,MY1,Z_MS,Z_MS+TU_CH_H+1.2); // rib: 1.2 roof over the TU1 channel
}
module module_plate_cuts(){
  union(){
    // female dovetail: open at the +Y leading face, closed at -Y (seats on the tongue end at DT_Y0)
    dt_along_y(DT_Y0,MY1+1,DT_W0+2*DT_CLR,DT_W1+2*DT_CLR,DT_H+0.4,Z_MS-E);
    // 45° gable roof above the flanks leaves an 8 mm bridge (support-free)
    translate([AXIS_X,MY1+1,Z_MS+DT_H+0.4-E-O]) rotate([90,0,0]) linear_extrude(MY1+1-DT_Y0)
      polygon([[-(DT_W1/2+DT_CLR),0],[DT_W1/2+DT_CLR,0],[4,DT_W1/2+DT_CLR-4],[-4,DT_W1/2+DT_CLR-4]]);
    // latch notch (hook face at LT_HOOK_Y, 0.15 designed play)
    box(LT_X0-0.5,LT_X1+0.5,LT_HOOK_Y-(Z_MS+LT_HOOK_H-LT_BT)/tan(LT_RAMP)-0.5,LT_HOOK_Y+LT_PLAY,Z_MS-E,Z_MS+LT_HOOK_H+0.4); // covers the whole ramp
    // seated witness: 0.6 x 0.6 groove on the -Y face; lines up with the rail end when home
    box(MX0+6,MX1-6,MY0-O,MY0+0.6,Z_MS+1.2,Z_MS+1.8);
    // TU1 head channel: open at the +Y leading face, 1.0 air round the head over the whole slide
    box(TU_POS[0][0]-TU_CH/2,TU_POS[0][0]+TU_CH/2,TU_POS[0][1]-TU_CH/2,MY1+O,Z_MS-O,Z_MS+TU_CH_H);
  }
}
// ================= ULTRASONIC MODULE =================
module us_base(){
  difference(){
    union(){
      module_plate();
      cyl(AXIS_X,0,Z_MS+MP_T-E,Z_THRUST,40);                     // collar; top = thrust ring (graphite)
      cyl(AXIS_X,0,Z_THRUST-E,Z_COLTOP,24.4);                    // journal
      for(y=[[-24,-17.4+E],[6.4-E,13.5]]) slab(51,63,y[0],y[1],Z_MS+MP_T-E,SV_FL_Z,1.5,0);  // servo towers (to the pocket edge)
      slab(POST_X0,POST_X1+4,-6,13.5,Z_MS+MP_T-E,Z_MS+MP_T+6,2,0.6);                     // gantry foot
      slab(40,46,14,20,Z_MS+MP_T-E,Z_MS+MP_T+6,1,0);              // harness zip-tie lug, rear-left (toward the dock)
    }
    module_plate_cuts();
    translate([0,30,0]) rotate([90,0,0]) linear_extrude(60) polygon([[MX1-O,Z_MS+MP_T-O],[MX1+10,Z_MS+MP_T-O],[MX1+10,Z_MS+MP_T+10]]); // 45° under the collar overhang past the plate: 1.8 over the TU2 head while sliding
    box(40-O,46+O,15.5,18,Z_MS+MP_T+2,Z_MS+MP_T+4);               // tie slot
    hole(AXIS_X,0,Z_ROOF+1.2,Z_COLTOP+1,ST_BORE);                 // stator wire bore, 1.2 floor over the groove roof
    box(AXIS_X-ST_EX_W/2,AXIS_X+ST_EX_W/2,0,22,Z_ROOF+1.2,Z_ROOF+1.2+ST_EX_H); // flat wire exit +Y (top 73.1, collar top 75)
    for(s=[-1,1]) hole(AXIS_X+s*sr_flange_hole/2,0,Z_COLTOP-6,Z_COLTOP+1,P_M2); // flange M2
    box(50.4,63.6,-17.4,6.4,Z_MS-1,SV_FL_Z+1);                   // servo body pocket (hangs to 55.0)
    for(s=[-1,1]) hole(SV_X,SV_Y+s*sv_hole_sp/2,SV_FL_Z-8,SV_FL_Z+1,P_M2);
    box(SV_X-SVC_HW,SV_X+SVC_HW,MY0-O,-17.4+O,Z_MS-O,Z_MS+MP_T+O); // servo cable slot under the tower, out the -Y face
    for(p=GT_SCR){ hole(p[0],p[1],Z_MS-O,Z_MS+MP_T+6+O,H_M3); cyl(p[0],p[1],Z_MS-O,Z_MS+GT_CB,CB_M3_D,32); } // gantry M3 x 12 pan from below
  }
}
module us_gantry(){ // printed flat on the Y = -2.5 face
  difference(){
    union(){
      box(POST_X0,POST_X1,Y_BED,Y_BED+GT_W0,Z_MS+MP_T+6,NECK_Z0);
      hull(){ box(POST_X0,POST_X1,Y_BED,Y_BED+GT_W0,NECK_Z0-E,NECK_Z0); box(POST_X0,POST_X1,Y_BED,Y_BED+NECK_W,NECK_Z0+4,NECK_Z0+4+E); }
      box(POST_X0,POST_X1,Y_BED,Y_BED+NECK_W,NECK_Z0,NECK_Z1);   // 5.0 neck: 2.92° half-angle at r 49
      hull(){ box(POST_X0,POST_X1,Y_BED,Y_BED+NECK_W,NECK_Z1-4,NECK_Z1-4+E); box(POST_X0,POST_X1,Y_BED,Y_BED+9,NECK_Z1,NECK_Z1+E); }
      box(POST_X0,POST_X1,Y_BED,Y_BED+9,NECK_Z1,Z_ARM1);
      box(POST_X0,AXIS_X+13,Y_BED,Y_BED+9,Z_ARM0,Z_ARM1);        // arm 14 deep
      hull(){ box(POST_X1-E,POST_X1,Y_BED,Y_BED+9,Z_ARM0-8,Z_ARM0); box(POST_X1,POST_X1+8,Y_BED,Y_BED+9,Z_ARM0-E,Z_ARM0); } // 45° gusset at the arm root
      box(AXIS_X-11.5,AXIS_X+11.5,Y_BED,Y_BED+9,Z_ASB0+1.6,Z_ARM0+E); // AS5600 pad
    }
    for(x=[AXIS_X-as_hole_sp/2,AXIS_X+as_hole_sp/2]) hole(x,0,Z_ASB0,Z_ARM0+7,AS_PILOT);
    for(p=GT_SCR) hole(p[0],p[1],Z_MS+MP_T+6-O,GT_PIL_Z1,P_M3);   // M3 pilots for the screws from below
    box(POST_X0-E,POST_X0+2.2,-1.6,1.6,Z_MS+10,Z_ARM1-2);         // AS5600 cable groove, rear face
    for(x=[44:11:66]) box(x,x+8,Y_BED-1,Y_BED+10,Z_ARM0+3,Z_ARM1-3); // arm lightening windows (old 72..80 one cut the AS5600 pilot)
  }
}
RB = 24.4 + 2*T_BEAR;   // rotor bore on the dia 24.4 journal
module us_rotor(){ // printed upright; thrust face on the bed
  zb = Z_SRTOP - sr_boss_h;   // slip-ring body top = drive boss base
  difference(){
    union(){
      cyl(0,0,Z_THRUST,Z_GEAR0,40);                               // thrust disc
      translate([0,0,Z_GEAR0-E]) linear_extrude(Z_GEAR1-Z_GEAR0) gear2d(Z_ROTOR,GEAR_M,20);
      cyl(0,0,Z_GEAR1-E,RN_Z,30);
      translate([0,0,RN_Z-E]) cylinder(d1=30,d2=22,h=4+2*E);      // 45° neck: 3.4 wall over the bore cone
      cyl(0,0,RN_Z+4,Z_HUBTOP,22);
      for(s=[1,-1]) hull(){ box(s>0?10:-22.4,s>0?HC_X0:-10,-6,6,92,98); box(s>0?10:-15,s>0?15:-10,-6,6,84.8,85); } // yokes, 45° undersides
      hull(){ box(8,HC_X0,-9.5,9.5,110.5,116.5); box(10,11,-9.5,9.5,103.6,104); }  // top bridge (from x 8: 1.35 behind the HCT pilots)
    }
    hole(0,0,Z_THRUST-1,Z_COLTOP,RB);
    hole(0,0,Z_COLTOP-E,SRC_Z1,SRC_D);                            // 1.0 air round the static flange + M2 heads
    translate([0,0,SRC_Z1-E]) cylinder(d1=SRC_D,d2=SRB_D,h=(SRC_D-SRB_D)/2+2*E);  // 45° transition
    hole(0,0,SRC_Z1+(SRC_D-SRB_D)/2,zb+0.3,SRB_D);               // 1.0 air round the static slip-ring body
    hole(0,0,zb+0.3-E,Z_SRTOP+0.2,sr_rot_d-2*T_PRESS);            // grip socket on the drive boss
    for(a=[0,90]) rotate([0,0,a]) box(-(sr_rot_d/2+1.6),sr_rot_d/2+1.6,-0.4,0.4,zb+0.3,Z_SRTOP); // compliance slits
    translate([0,0,Z_SRTOP-E]) cylinder(d1=14,d2=6,h=4);          // wire chamber, 45° roof
    box(0,23,-RW_HW,RW_HW,RW_Z0,RW_Z1);                           // flat wire exit to the head
    hole(0,0,Z_HUBTOP-MAG_T-0.1,Z_HUBTOP+1,MAG_D+2*T_SNUG);       // magnet pocket (+ CA glue)
    for(y=[-3.5,3.5]) { translate([HCL_TIP-0.5,y,94.5]) rotate([0,90,0]) cylinder(d=P_M3,h=HC_X0-HCL_TIP+0.5+O,$fn=24); // carrier, lower
                        translate([-26,y,94.5]) rotate([0,90,0]) cylinder(d=P_M3,h=12,$fn=24); }                          // counterweight
    for(y=[-7,7]) translate([HCT_TIP-1.0,y,113.5]) rotate([0,90,0]) cylinder(d=P_M3,h=HC_X0-HCT_TIP+1.0+O,$fn=24);   // carrier, top
  }
}
// HC-SR04 carrier: board drops in from the top between two side channels, rests on a floor,
// back face 2.4 off the back plate (SMD clearance), retained by two 1.75 filament pins over its top corners.
HC_X0 = 20.3; HC_BK = 3.9;   // back plate 3.9: 2.7 counterbore + 1.2 floor
HCL_TIP = HC_X0 + HC_BK - CB_M3_H - HCL_L;  // 13.5 rotor-local x
HC_PB = HC_X0 + HC_BK + us_back_h + 0.4;   // 26.6 board back face
HC_PF = HC_PB + us_pcb[2];                 // 28.2 board front face
HC_LIP = HC_PF + T_SNUG + 1.2;             // 29.55 front of the side posts
HC_HW = us_pcb[0]/2 + T_SNUG;              // 22.65 channel half-width
HC_W  = HC_HW + 1.85;                      // 24.5
HC_IN = us_can_cc/2 + us_can_d/2 + 0.5;    // 21.5 post inner face, clear of the cans
HC_TOP = Z_HCB + us_pcb[1];                // 105.0 header edge
HC_CAP = HC_PB - T_SNUG - 0.1;             // 26.35 front of the rear cap
HCT_TIP = HC_CAP - HCT_L;                  // 10.35
assert(HC_HW - HC_IN >= 0.8, "side posts overlap the board edge by < 0.8");
assert(norm([HC_PF+us_can_h, us_can_cc/2+us_can_d/2]) <= 46.0, "head sweep beyond R 46");
module us_head_carrier(){ // printed on its back (x = HC_X0)
  difference(){
    union(){
      box(HC_X0,HC_X0+HC_BK,-HC_W,HC_W,Z_HEAD0,HC_TOP+3);                              // back plate
      for(s=[1,-1]) box(HC_X0,HC_LIP,s>0?HC_IN:-HC_W,s>0?HC_W:-HC_IN,Z_HEAD0,HC_TOP+3); // side posts (3.0)
      box(HC_X0,HC_LIP,-HC_W,HC_W,Z_HEAD0,Z_HCB);                                      // floor
      for(s=[1,-1]) box(HC_PF,HC_LIP,s>0?8:-HC_W,s>0?HC_W:-8,Z_HCB-E,Z_HCB+1.5);       // bottom front lips (centre left free)
      box(HC_X0,HC_CAP,-9.5,9.5,HC_TOP-E,120);                                         // rear cap: top screws + wire exit
    }
    box(HC_PB-T_SNUG,HC_PF+T_SNUG,-HC_HW,HC_HW,Z_HCB,HC_TOP+3+O);                    // board channel, open top
    for(s=[1,-1]) translate([HC_X0-O,s*(HC_HW-0.75),HC_TOP+1.25]) rotate([0,90,0]) cylinder(d=FIL_H,h=HC_LIP-HC_X0+2*O,$fn=20); // retaining pins
    for(y=[-3.5,3.5]) { translate([HC_X0-O,y,94.5]) rotate([0,90,0]) cylinder(d=H_M3,h=HC_BK+2*O,$fn=32);
                        translate([HC_X0+HC_BK-CB_M3_H,y,94.5]) rotate([0,90,0]) cylinder(d=CB_M3_D,h=CB_M3_H+O,$fn=32); } // M3 x 8 pan, head 0.3 below the face
    for(y=[-7,7]) translate([HC_X0-O,y,113.5]) rotate([0,90,0]) cylinder(d=H_M3,h=HC_CAP-HC_X0+2*O,$fn=32);       // M3 x 16 pan
    box(HC_X0-O,HC_CAP+O,-RW_HW,RW_HW,RW_Z0,RW_Z1);                                  // wire exit
  }
}
CW_X0 = -40; CW_X1 = -22.4; CW_HW = 15; CW_TOP = 106;     // CW_HW 15: trim wells 1.0 clear of the driver slot
CW_TY = 11.1; CW_CB = DRV_D + 2*0.2; CW_CB_X = -31;       // trim-bolt line, driver slot dia, head seat
CW_TX = [-35.5,-27.5];
CW_WELL_Z = CW_TOP - CW_NMAX*NUT_M3_T;                     // 94.0 hex-well floor
module us_counterweight(){ // printed upright. 2x M3 x 16 pan into the yoke, driven through the 7.4 slot from the outer face;
                           // 4x M3 x 20 pan from below (2.7 counterbore), threaded up through 1..5 trim nuts dropped into hex wells
  difference(){
    box(CW_X0,CW_X1,-CW_HW,CW_HW,Z_HEAD0,CW_TOP);
    for(x=CW_TX) for(y=[-CW_TY,CW_TY]) { hole(x,y,Z_HEAD0-1,CW_WELL_Z+O,H_M3); cyl(x,y,Z_HEAD0-O,Z_HEAD0+CB_M3_H,CB_M3_D,32);
      m3nut(x,y,CW_WELL_Z,CW_TOP-CW_WELL_Z+O); }
    for(y=[-3.5,3.5]) translate([CW_X0-O,y,94.5]) rotate([0,90,0]) cylinder(d=H_M3,h=CW_X1-CW_X0+2*O,$fn=32);
    hull() for(y=[-3.5,3.5]) translate([CW_X0-O,y,94.5]) rotate([0,90,0]) cylinder(d=CW_CB,h=CW_CB_X-CW_X0+O,$fn=32); // head + 7 mm driver slot to x -31
  }
}
module us_pinion(){ // cross pocket opens DOWN: the pinion drops over the seated horn and hangs on the arm tops (0.5 roof).
                    // The pocket opens downward so the pinion hangs on the horn arms, clear of the servo case.
  hz = SV_TOP + horn_top_h;
  difference(){
    translate([SV_X,0,Z_PIN0]) linear_extrude(Z_PIN1-Z_PIN0) gear2d(Z_PINION,GEAR_M,2.4);
    hole(SV_X,0,Z_PIN0-O,Z_PIN1+O,horn_hub_d+2*T_SNUG);
    for(a=[0,90]) translate([SV_X,0,Z_PIN0-O]) rotate([0,0,a])
      translate([-(horn_span/2+T_SNUG),-(horn_arm_w/2+T_SNUG),0]) cube([horn_span+2*T_SNUG,horn_arm_w+2*T_SNUG,hz-Z_PIN0+O]);
  }
}

// ================= LIDAR MODULE =================
Z_LD0 = Z_PLANE - ld_optic_h;   // 71.0
// ballast: DIN 934 M3 nuts stacked flat in hex pockets behind the LD19, press-fit lid
NUT_AF = 5.5; NUT_T = 2.4;      // MEASURE
NUT_G  = 0.37;                  // MEASURE: weigh 10 nuts, divide by 10
BAL_COLS = 3; BAL_ROWS = 5; BAL_N = 10;      // 150 nuts = 55 g capacity
// ballast fill from the kit (about 30 g): spare M3 nuts + M2.5 nuts (both fit the M3 hex pockets)
BAL_M3 = 60; BAL_M25 = 40;
NUT25_G = 0.20; NUT25_T = 2.0;  // MEASURE M2.5 nut mass and thickness
BAL_AF = NUT_AF + 0.3; BAL_AC = BAL_AF/cos(30); BAL_WEB = 1.2; BAL_WALL = 1.6;
BAL_PX = BAL_AF + BAL_WEB; BAL_PY = BAL_AC + BAL_WEB;
BAL_XM = 0.3;   // pocket flats stay off the lid-recess wall
BX0 = MX0 + 0.4;   // 26.4
BX1 = BX0 + 2*BAL_WALL + 2*BAL_XM + (BAL_COLS-1)*BAL_PX + BAL_AF;   // still 50
BAL_YM = 0.6;   // pocket tips stay off the lid-recess wall
BY0 = -1 - (2*BAL_WALL + 2*BAL_YM + (BAL_ROWS-1)*BAL_PY + BAL_AC)/2;   // -22.35
BY1 = -2 - BY0;                                                   // 20.35
BZ0 = Z_MS + 1.2;                                                 // 1.2 floor
BAL_PT = BZ0 + BAL_N*NUT_T + 0.3;                                 // 84.5 rim = lid underside
BAL_LID_T = 2.0; BAL_TOP = BAL_PT + BAL_LID_T;                    // 86.5
LP_X0 = BX1 + 2.5; LP_X1 = LP_X0 + 8;                             // cable post 52.5..60.5
assert(BAL_COLS*BAL_ROWS*BAL_N*NUT_G >= 50, "ballast capacity < 50 g");
assert(BAL_TOP <= Z_PLANE - 8, "ballast box too close to the scan plane");
assert(BY0 >= MY0 + 1.5 && BY1 <= MY1 - 1.5, "ballast box past the module edge");
assert(LP_X1 <= 62 - 1.5, "no tie gap between cable post and pedestal");
module bal_inner(c=0){ rr(BX0+BAL_WALL+c,BX1-BAL_WALL-c,BY0+BAL_WALL+c,BY1-BAL_WALL-c,1); }
module lidar_base(){
  difference(){
    union(){
      module_plate();
      slab(62,104,-20,20,Z_MS+MP_T-E,Z_LD0,4,0.8);               // solid pedestal; LD19 seats on its top
      // front-hole ears, 45° under the part that overhangs the plate edge
      hull(){ box(92,104,-23,-16,Z_MS+MP_T-E,Z_MS+MP_T); box(92,104,-27,-16,Z_MS+MP_T+4,Z_LD0); }
      hull(){ box(92,104, 16, 23,Z_MS+MP_T-E,Z_MS+MP_T); box(92,104, 16, 27,Z_MS+MP_T+4,Z_LD0); }  // tall enough for a 7 mm deep pilot
      slab(BX0,BX1,BY0,BY1,Z_MS+MP_T-E,BAL_TOP,2,0);              // ballast box
      slab(LP_X0,LP_X1,-7,7,Z_MS+MP_T-E,Z_LD0+8,2,0.6);           // cable strain-relief post
    }
    module_plate_cuts();
    for(s=[1,-1]) hole(AXIS_X+ld_front_dx,s*ld_front_sp/2,Z_LD0-7,Z_LD0+1,P_M25);
    hole(AXIS_X+ld_front_dx-ld_rear_dx,0,Z_LD0-8,Z_LD0+1,P_M25);  // M2.5 x 8 self-tap
    for(i=[0:BAL_COLS-1]) for(j=[0:BAL_ROWS-1])
      translate([BX0+BAL_WALL+BAL_XM+BAL_AF/2+i*BAL_PX, BY0+BAL_WALL+BAL_YM+BAL_AC/2+j*BAL_PY, BZ0])
        rotate([0,0,30]) cylinder(d=BAL_AC,h=BAL_PT-BZ0+O,$fn=6);  // flats face ±X
    translate([0,0,BAL_PT]) linear_extrude(BAL_LID_T+O) bal_inner();  // lid recess
    box(BX0-O,BX0+BAL_WALL+O,-3,1,BAL_TOP-1.2,BAL_TOP+O);         // pry notch, rear wall
    box(LP_X0+2.5,LP_X1-2.5,-7-O,7+O,Z_LD0+5,Z_LD0+8+O);          // open cable groove along Y
    box(LP_X0-O,LP_X1+O,-1.25,1.25,Z_LD0+1.5,Z_LD0+3.5);          // zip-tie tunnel along X
  }
}
module lidar_ballast_lid(){ // printed flat; 0.1 clearance + 4 crush ribs 0.25 = 0.15 interference
  x0 = BX0+BAL_WALL+T_PRESS; x1 = BX1-BAL_WALL-T_PRESS;
  translate([0,0,BAL_PT]) linear_extrude(BAL_LID_T) union(){
    bal_inner(T_PRESS);
    for(y=[BY0+10, BY1-10]){ translate([x0-0.25,y-0.5]) square([0.25+E,1]); translate([x1-E,y-0.5]) square([0.25+E,1]); }
  }
}

// ================= BELLY FRAME + BATTERY TRAY + BANK CRADLE =================
Z_BELLY = 15.0;
BW_IN = 21; BW_OUT = 25; BF_OUT = 31;   // side wall |y| and flange
BF_T = 5;                               // flange thickness (captive nuts)
BF_X = [10, -50];                       // belly fixings, |y| 28; both under the acrylic (plate_x0 -62)
TR_HW = 22.2;                           // tray half-width (runs in 1.5-deep grooves)
assert(min(BF_X) - 6 > plate_x0, "belly fixing off the acrylic");
module belly_frame(){ // printed plate face down
  pb = plate_top - plate_t;
  difference(){
    union(){
      for(s=[1,-1]) box(-84,38,s>0?BW_IN:-BW_OUT,s>0?BW_OUT:-BW_IN,Z_BELLY,pb);          // side walls
      for(s=[1,-1]) box(-84,36,s>0?BW_OUT-E:-BF_OUT,s>0?BF_OUT:-BW_OUT+E,pb-BF_T,pb);   // flanges
      for(s=[1,-1]) translate([-84,s*BW_OUT,pb-BF_T+E]) rotate([0,90,0]) linear_extrude(120) polygon(s>0?[[0,0],[1.5,0],[0,1.5]]:[[0,0],[1.5,0],[0,-1.5]]); // 1.5 root fillet
      box(34,38,-BW_OUT,BW_OUT,Z_BELLY,pb);                                               // front bulkhead
    }
    for(s=[1,-1]) box(-84-O,-3.7,s>0?BW_IN-O:-(TR_HW+T_SLIDE),s>0?TR_HW+T_SLIDE:-(BW_IN-O),18-T_SLIDE,20+T_SLIDE); // tray grooves
    for(s=[1,-1]) translate([0,0,17.75]) linear_extrude(2.5) polygon([[-41,s*(TR_HW+0.2)],[-37,s*(TR_HW+1.2)],[-33,s*(TR_HW+0.2)]]); // detent notches
    for(s=[1,-1]) for(x=BF_X) { hole(x,s*28,pb-BF_T-O,pb+O,H_M3); m3nut(x,s*28,Z_BELLY-O,(pb-BF_T+NUT_TRAP_D)-(Z_BELLY-O)); }
    for(s=[1,-1]) for(x=[-70,-30]) box(x,x+4,s>0?BW_IN-O:-BW_OUT-O,s>0?BW_OUT+O:-BW_IN+O,30,34); // cable-tie windows
  }
}
module battery_tray(){ // printed flat; slides in from the rear, detent at home
  z0 = Z_BELLY + 3;
  difference(){
    union(){
      translate([0,0,z0]) linear_extrude(2) rr(-86,-4,-TR_HW,TR_HW,1.5);
      box(-90,-84,-12,12,z0,30);                                   // pull handle
      hull(){ box(-84-E,-84,-12,12,z0,z0+5); box(-84,-81,-12,12,z0,z0+2); }  // handle root fillet
      box(-6,-4,-16,16,z0+2-E,z0+6);                               // front lip
      for(s=[1,-1]) translate([0,0,z0]) linear_extrude(2) polygon([[-40.5,s*(TR_HW-E)],[-37,s*(TR_HW+0.7)],[-33.5,s*(TR_HW-E)]]); // bumps
    }
    // 2.4 x 25 in-plane cantilevers along each edge, root at x -16 (0.25 % strain at 0.4 deflection), 1.2 root relief
    for(s=[1,-1]) translate([0,0,z0-O]) linear_extrude(2+2*O) union(){
      translate([-41,s>0?TR_HW-3.4:-(TR_HW-2.4)]) square([25,1.0]);
      translate([-42,s>0?TR_HW-3.4:-(TR_HW+1)]) square([1.0,4.4]);
      translate([-16,s*(TR_HW-2.9)]) circle(d=1.2,$fn=16);
    }
  }
}
// bank cradle: the bank slides out +/-Y over 1.5 lips (posts sit outside the bank's X span)
CR_IN0 = 42; CR_IN1 = CR_IN0 + bank[0] + 2*T_SLIDE;   // 101.6
CR_X0 = CR_IN0 - 2; CR_X1 = CR_IN1 + 2;               // end walls 40..42, 101.6..103.6
CR_YI = bank[1]/2 + T_SLIDE;                          // 45.8
CR_HW = CR_YI + 4;                                    // 49.8
CR_PW = 8;                                            // post length in X
CR_EAR_X = [CR_X0 - CR_PW/2, CR_X1 + CR_PW/2];        // 36, 107.6
CR_EAR_Y = CR_HW + 4;                                 // 53.8
assert(plate_top - plate_t - (Z_BELLY+2) - bank[2] >= 2.0, "bank cannot lift over the 1.5 lip");
assert(CR_X1 + CR_PW + 2 <= caster_x - caster_r, "cradle post within 2 mm of the caster sweep");
module bank_cradle(){ // printed floor down; hangs on four 45°-gusseted ears
  pb = plate_top - plate_t;
  difference(){
    union(){
      translate([0,0,Z_BELLY]) linear_extrude(2) rr(CR_X0,CR_X1,-CR_HW,CR_HW,3);
      for(x=[CR_X0,CR_X1-2]) box(x-O,x+2+O,-CR_YI,CR_YI,Z_BELLY,30);                 // end walls, 0.1 past the floor edge
      for(m=[0,1]) mirror([0,m,0]) {
        box(CR_IN0+1,CR_IN1-1,CR_YI-O,CR_YI+1.5,Z_BELLY+2-E,Z_BELLY+3.5);            // retaining lip
        for(xs=[[CR_X0-CR_PW, CR_X0+O], [CR_X1-O, CR_X1+CR_PW]]) {   // 0.1 into the floor / end wall
          xa = xs[0]; xb = xs[1];
          box(xa,xb,CR_HW-10,CR_HW,Z_BELLY,Z_BELLY+2);                               // floor tab
          box(xa,xb,CR_HW-4,CR_HW,Z_BELLY,pb);                                       // corner post
          hull(){ box(xa,xb,CR_HW-4,CR_HW,Z_BELLY+2,Z_BELLY+4); box(xa,xb,CR_HW-6,CR_HW,Z_BELLY+2-E,Z_BELLY+2); } // post root fillet
          hull(){ box(xa,xb,CR_HW-E,CR_HW,pb-11,pb); box(xa,xb,CR_HW,CR_HW+8,pb-3,pb); } // ear
        }
      }
    }
    for(x=CR_EAR_X) for(s=[1,-1]) { hole(x,s*CR_EAR_Y,pb-12,pb+O,H_M3); m3nut(x,s*CR_EAR_Y,Z_BELLY-O,(pb-3)-(Z_BELLY-O)); }
    for(x=[48:12:88]) for(y=[-38:14:24]) box(x,x+9,y,y+10,Z_BELLY-O,Z_BELLY+2+O);  // floor windows
  }
}

// ================= COURSE PROPS =================
cone_h = 228.6; cone_r0 = 101.6/2; cone_r1 = 30/2; cone_wall = 0.6; cone_floor = 0.6;
cone_rib_t = 1.2; cone_rib_d0 = 3.0; cone_rib_d1 = 1.5; cone_rib_z1 = 200;
function cone_r(z) = cone_r0 - (cone_r0-cone_r1)*z/cone_h;
module cone(){
  wh = cone_wall/cos(atan((cone_r0-cone_r1)/cone_h));
  difference(){ cylinder(r1=cone_r0, r2=cone_r1, h=cone_h, $fn=160);
    translate([0,0,cone_floor]) cylinder(r1=cone_r(cone_floor)-wh, r2=cone_r1-wh, h=cone_h-cone_floor+E, $fn=160); }
  for(i=[0:5]) rotate([0,0,i*60]) hull(){           // internal ribs only; outside stays a clean frustum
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
      // pinch bumps (0.4 into the gap) on the inner wall, every 20 mm, both legs
      for(i=[1:3]) { translate([i*20+10,paper_gap/2-0.4,wc_base]) cube([6,0.4+E,wc_h-wc_base-4]);
                     translate([paper_gap/2-0.4,i*20+10,wc_base]) cube([0.4+E,6,wc_h-wc_base-4]); }
    }
    // lead-in chamfer at the slot mouth
    translate([0,0,wc_h-1.2]) linear_extrude(1.2+E) wc_path(paper_gap+1.2);
  }
}

// ================= TOLERANCE TEST COUPON =================
// Print TWO. Slide A's dovetail into B's groove (flip B over), press A's peg into B's hole,
// press an M3 nut into the trap, drive M2 / M2.5 / M3 self-tappers into the three pilots.
module tol_coupon(){
  roof = [[-(DT_W1/2+T_DT),0],[DT_W1/2+T_DT,0],[4,DT_W1/2+T_DT-4],[-4,DT_W1/2+T_DT-4]];
  difference(){
    union(){
      linear_extrude(3) rr(0,48,0,31,2);
      translate([9,14,3-E]) rotate([90,0,0]) linear_extrude(12) dt2d(DT_W0,DT_W1,DT_H);     // male, as turret_rail
      box(22,48,0,14,0,10);                                                                  // female block, as module plate
      cyl(6,23,0,6,10);                                                                      // nut-trap boss
      for(x=[17,26,35]) cyl(x,23,0,8,7);                                                     // pilot bosses
      cyl(43,19,3-E,8,5);                                                                    // press peg
      cyl(43,26.5,0,5,9);                                                                    // press-hole boss
    }
    translate([35,14+O,-O]) rotate([90,0,0]) linear_extrude(14+2*O) dt2d(DT_W0+2*T_DT,DT_W1+2*T_DT,DT_H+0.4+O);
    translate([35,14+O,DT_H+0.4-O]) rotate([90,0,0]) linear_extrude(14+2*O) polygon(roof);
    hole(6,23,-1,7,H_M3); m3nut(6,23,-O,NUT_TRAP_D+O);
    hole(17,23,1,9,P_M2); hole(26,23,1,9,P_M25); hole(35,23,1,9,P_M3);
    hole(43,26.5,-1,6,5+2*T_PRESS);
  }
}

// ================= FASTENERS (robot frame, assembled, rot_a = 0) =================
// [id, size, length, head, P, D, path]
//  Every screw is a Phillips pan head from the HanTof kit (KIT); SUPPLIED ids come with a bought part.
//  P = point on the screw axis at the head's underside (bearing face). D = unit vector head -> tip.
//  path = every part the shank passes, in order, with its role. "nut" = the part holding the captive nut.
//  US_* ids exist only in asm_us, LD* only in asm_lidar. Kit hardware with no printed part on its path
//  (TT motor bolts, caster bolts, wheel hubs) is not listed: those holes are in the kit acrylic only.
FASTENERS = concat(
 [for(i=[0:3]) [str("PI",i+1),"M2.5",8,"pan",[PI_HOLES[i][0],PI_HOLES[i][1],deck_top+PI_SO+PI_PCB],[0,0,-1],
   [["RPi4","bought:Raspberry Pi 4 PCB"],["deck","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("IMU",i+1),"M3",IMU_L,"pan",[IMU_HX,s*imu_hole_sp/2,deck_top+IMU_PAD+1.6],[0,0,-1],
   [["GY521","bought:GY-521 PCB"],["deck","pilot"]]]],
 [for(i=[0:3]) let(x=BF_X[floor(i/2)], s=(i%2==0)?1:-1) [str("BF",i+1),"M3",12,"pan",[x,s*28,deck_top],[0,0,-1],
   [["deck","clearance"],["acrylic_plate","clearance"],["belly_frame","nut"]]]],
 [for(i=[0:3]) let(x=CR_EAR_X[floor(i/2)], s=(i%2==0)?1:-1) [str("CR",i+1),"M3",12,"pan",[x,s*CR_EAR_Y,deck_top],[0,0,-1],
   [["deck","clearance"],["acrylic_plate","clearance"],["bank_cradle","nut"]]]],
 [for(i=[0:2]) [str("TU",i+1),"M3",L_TUR,"pan",[TU_POS[i][0],TU_POS[i][1],Z_MS],[0,0,-1],
   [["turret_rail","clearance"],["turret_shim","clearance"],["deck","nut"],["acrylic_plate","clearance"]]]],
 [for(i=[0:3]) [str("LN",i+1),"M3",LN_L,"pan",[L298_HOLES[i][0],L298_HOLES[i][1],deck_top+1.6],[0,0,-1],
   [["L298N","bought:L298N module PCB"],["deck","nut"],["acrylic_plate","clearance"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_SV",i+1),"M2",8,"pan",[SV_X,SV_Y+s*sv_hole_sp/2,SV_FL_Z+sv_flange_t],[0,0,-1],
   [["FS90R","bought:FS90R mounting flange"],["us_base","pilot"]]]],
 [["US_HORN","M2",4,"pan",[SV_X,0,SV_TOP+horn_top_h],[0,0,-1],
   [["servo_horn","bought:FS90R horn screw (supplied with the servo)"],["FS90R","bought:FS90R output spline (own thread)"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_SR",i+1),"M2",6,"pan",[AXIS_X+s*sr_flange_hole/2,0,Z_COLTOP+sr_flange_t],[0,0,-1],
   [["slip_ring","bought:slip-ring stator flange"],["us_base","pilot"]]]],
 [for(i=[0:1]) [str("US_GT",i+1),"M3",GT_L,"pan",[GT_SCR[i][0],GT_SCR[i][1],Z_MS+GT_CB],[0,0,1],
   [["us_base","clearance"],["us_gantry","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_AS",i+1),AS_SIZE,AS_L,"pan",[AXIS_X+s*as_hole_sp/2,0,Z_ASB0],[0,0,1],
   [["AS5600","bought:AS5600 board"],["us_gantry","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_HCL",i+1),"M3",HCL_L,"pan",[AXIS_X+HC_X0+HC_BK-CB_M3_H,s*3.5,94.5],[-1,0,0],
   [["us_head_carrier","clearance"],["us_rotor","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_HCT",i+1),"M3",HCT_L,"pan",[AXIS_X+HC_CAP,s*7,113.5],[-1,0,0],
   [["us_head_carrier","clearance"],["us_rotor","pilot"]]]],
 [for(i=[0:1]) let(s=i==0?-1:1) [str("US_CW",i+1),"M3",CW_L,"pan",[AXIS_X+CW_CB_X,s*3.5,94.5],[1,0,0],
   [["us_counterweight","clearance"],["us_rotor","pilot"]]]],
 [for(i=[0:3]) let(x=CW_TX[floor(i/2)], s=(i%2==0)?1:-1) [str("US_CWT",i+1),"M3",CW_TRIM_L,"pan",[AXIS_X+x,s*CW_TY,Z_HEAD0+CB_M3_H],[0,0,1],
   [["us_counterweight","clearance"],["trim_nuts","nut"]]]],
 [for(i=[0:2]) let(p=[[AXIS_X+ld_front_dx,ld_front_sp/2],[AXIS_X+ld_front_dx,-ld_front_sp/2],[AXIS_X+ld_front_dx-ld_rear_dx,0]][i])
   [str("LD",i+1),"M2.5",8,"pan",[p[0],p[1],Z_LD0+ld_base_t],[0,0,-1],[["LD19","bought:LD19 base"],["lidar_base","pilot"]]]]
);
// ---- kit check: every screw is a kit pan head in a kit length, no length used more than 25 times ----
function in_kit(sz,l) = len([for(k=KIT) if(k[0]==sz) for(x=k[1]) if(x==l) 1]) > 0;
function is_supplied(id) = len([for(q=SUPPLIED) if(q==id) 1]) > 0;
function fcount(sz) = len([for(f=FASTENERS) if(f[1]==sz) 1]);
function fcount_l(sz,l) = len([for(f=FASTENERS) if(f[1]==sz && f[2]==l && !is_supplied(f[0])) 1]);
for(f=FASTENERS){ assert(f[3]=="pan", str(f[0], " is not a pan head: the kit has pan heads only"));
  assert(is_supplied(f[0]) || in_kit(f[1],f[2]), str(f[0], ": ", f[1], " x ", f[2], " is not in the screw kit")); }
for(k=KIT) for(l=k[1]) assert(fcount_l(k[0],l) <= KIT_PER_LEN, str(k[0], " x ", l, ": more than ", KIT_PER_LEN, " used"));
echo(str("FASTENERS @ plate_top ", plate_top, ": ", len(FASTENERS), " (M3 ", fcount("M3"), ", M2.5 ", fcount("M2.5"), ", M2 ", fcount("M2"), "); ",
  [for(k=KIT) for(l=k[1]) if(fcount_l(k[0],l)>0) str(k[0], "x", l, " x", fcount_l(k[0],l))]));
// ---- nuts: captive + trim + ballast within 100 per size ----
function n_nut(sz) = len([for(f=FASTENERS) if(f[1]==sz && len([for(p=f[6]) if(p[1]=="nut") 1])>0) 1]);
NUTS_M3  = n_nut("M3") + (CW_NMAX-1)*2*len(CW_TX) + BAL_M3;   // 15 captive + 20 trim + 60 ballast = 95
NUTS_M25 = n_nut("M2.5") + BAL_M25;                           // 40
NUTS_M2  = n_nut("M2");                                       // 0
echo(str("NUTS: M3 ", NUTS_M3, ", M2.5 ", NUTS_M25, ", M2 ", NUTS_M2, "; ballast ", BAL_M3*NUT_G + BAL_M25*NUT25_G, " g"));
assert(NUTS_M3 <= KIT_NUTS && NUTS_M25 <= KIT_NUTS && NUTS_M2 <= KIT_NUTS, "more nuts than the kit has");
assert(BAL_M3*NUT_G + BAL_M25*NUT25_G >= 30, "ballast fill < 30 g");
assert(ceil(BAL_M3/BAL_N) + ceil(BAL_M25/floor((BAL_PT-BZ0)/NUT25_T)) <= BAL_COLS*BAL_ROWS, "ballast fill needs more pockets");
// non-M3 only where the bought part's hole is too small for M3
assert(ld_hole_d < 3.0 && sv_flange_hole_d < 3.0 && sr_flange_hole_d < 3.0, "a bought part now takes M3: change its screws");

// ---- thread engagement (pilot >= 2d or a full nut), tip >= 1.0 clear of anything it can reach ----
function eng_ok(pilot_top, tip, d) = pilot_top - tip >= 2*d;
BANK_LIFT_TOP = Z_BELLY + 2 + bank[2] + 1.5;     // 40.5: bank top while lifted over its lip
assert(eng_ok(deck_top+PI_SO, deck_top+PI_SO+PI_PCB-8, 2.5) && (deck_top+PI_SO+PI_PCB-8) - (deck_top-2) >= 1.0, "PI M2.5 x 8");
IMU_TIP = deck_top+IMU_PAD+1.6-IMU_L;            // 46.0
assert(eng_ok(deck_top+IMU_PAD, IMU_TIP, 3) && IMU_TIP >= plate_top + 1.0 - EPS, "IMU M3 x 8");
assert(deck_top-12 <= (plate_top-plate_t-BF_T+NUT_TRAP_D) - NUT_M3_T - 0.5, "BF M3 x 12");
assert(deck_top-12 <= (plate_top-plate_t-3) - NUT_M3_T - 0.5, "CR M3 x 12");
assert(Z_MS-L_TUR <= plate_top+NUT_TRAP_D-NUT_M3_T, "TU nut not fully engaged");
assert(Z_MS-L_TUR >= BANK_LIFT_TOP + 1.0, "TU tip within 1.0 of the lifted bank");
LN_TIP = deck_top+1.6-LN_L;                       // 41.6
assert(LN_TIP <= plate_top+NUT_TRAP_D-NUT_M3_T && LN_TIP >= BANK_LIFT_TOP + 1.0 - EPS, "LN M3 x 8");
assert(eng_ok(SV_FL_Z, SV_FL_Z+sv_flange_t-8, 2) && (SV_FL_Z+sv_flange_t-8) - (SV_FL_Z-8) >= 0.5, "US_SV M2 x 8");
assert(eng_ok(Z_COLTOP, Z_COLTOP+sr_flange_t-6, 2) && (Z_COLTOP+sr_flange_t-6) - (Z_COLTOP-6) >= 0.5, "US_SR M2 x 6");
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
assert(eng_ok(Z_LD0, Z_LD0+ld_base_t-8, 2.5) && (Z_LD0+ld_base_t-8) - (Z_LD0-7) >= 1.0, "LD M2.5 x 8");

// ---- clearances: >= 0.5 static, >= 1.0 round moving parts, >= 2.0 to the tyre, >= 1.5 round wires ----
assert(track/2 - wheel_w/2 - 58 >= 2.0 && 37 - wheel_d/2 >= 2.0, "deck within 2 mm of the tyre");
assert(track/2 - wheel_w/2 - PLUG_Y1 >= 2.0, "plug within 2 mm of the tyre");
assert(track/2 - wheel_w/2 - (isw_c[1]+ISW_HW+ISW_WALL) >= 2.0, "switch clip within 2 mm of the tyre");
assert(motor_in_y - BF_OUT >= 0.5, "belly flange on the motor");
assert((AXIS_X - POST_X1) - 46 >= 1.0, "gantry within 1.0 of the head sweep");
assert(norm([CW_X0, CW_HW]) <= 46 - 1.0 + EPS, "counterweight corner outside the head sweep");
assert((SRC_D - sr_flange_d)/2 >= 1.0 - EPS && (SRB_D - sr_d)/2 >= 1.0 - EPS, "rotor within 1.0 of the static slip ring");
assert(SRC_Z1 - (Z_COLTOP + sr_flange_t + PAN_M2_K) >= 1.0 - EPS && SRC_D/2 - (sr_flange_hole/2 + PAN_M2_DK/2) >= 1.0, "rotor within 1.0 of the flange screw heads");
assert(RN_Z - SRC_Z1 >= 1.0, "rotor neck cone breaks into the counterbore");
assert(Z_ASB0 - AS_K - Z_HUBTOP >= 1.0, "AS5600 screw heads within 1.0 of the rotor hub");
assert(Z_ASB0 - 120 >= 1.0, "carrier cap within 1.0 of the AS5600 board");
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
// pan heads that sit proud
assert(TU_POS[1][0] - PAN_M3_DK/2 - MX1 >= SLIDE_AIR, "TU2-3 heads within 1.0 of the sliding module plate");
assert((Z_MS+MP_T + (TU_POS[1][0]-PAN_M3_DK/2-MX1)) - (Z_MS+PAN_M3_K) >= SLIDE_AIR, "TU2 head within 1.0 of the chamfered collar");
assert(TU_CH_H - PAN_M3_K >= SLIDE_AIR - EPS && TU_CH/2 - PAN_M3_DK/2 >= SLIDE_AIR - EPS, "TU1 channel < 1.0 round the head");
assert(TU_POS[0][1] - TU_CH/2 >= 6.4 + 1.2 && TU_POS[0][1] - PAN_M3_DK/2 - 8.4 >= 1.0, "TU1 channel / head vs the servo pocket");
assert(TU_POS[0][0] - TU_CH/2 - 1.2 >= BX1 + 1.0 && TU_POS[0][1] - TU_CH/2 - 1.2 >= 7 + 1.0, "TU1 channel rib vs ballast box / cable post");
assert(DK_FLOOR - CB_M3_H >= 1.2 - EPS && CR_EAR_Y - CB_M3_D/2 >= PLUG_Y0 + 1.0 && CR_EAR_Y + CB_M3_D/2 <= PLUG_Y1 - 0.8, "plug slot over CR1");
assert(deck_top + PAN_M3_K <= deck_top + PI_SO - 0.5, "BF heads within 0.5 of the Pi");
// scan bands
assert(BAL_TOP <= Z_PLANE - 5 - 0.5 && LP_X1 > 0 && Z_LD0 + 8 <= Z_PLANE - 5 - 0.5, "printed part in the LiDAR band");
assert(NECK_Z0 + 4 <= Z_PLANE - 10 && NECK_Z1 - 4 >= Z_PLANE + 10, "gantry taper in the ultrasonic band");
assert(atan((NECK_W/2)/(AXIS_X - POST_X1)) <= 2.93, "ultrasonic blind slice wider than 2.92 deg");

// ASSEMBLY ORDER (fastener ids; Phillips #1, 5 tip / 7 shaft)
//  1 nuts into the deck underside traps (TU1-3, LN1-4), the belly-frame traps (BF) and the cradle traps (CR).
//  2 deck on the acrylic, belly frame + cradle under it: BF1-4, CR1-4 (CR1 before the harness plug, BF1-2 before the Pi).
//  3 GY-521: IMU1-2 (self-tap).  4 Pi: PI1-4.  5 L298N: LN1-4.  6 shim + rail: TU1-3 (before any module).
//  US module on the bench: 7 servo into the pocket: US_SV1-2. 8 horn on the spline: US_HORN, then the pinion drops over the horn.
//  9 slip ring on the journal: US_SR1-2. 10 rotor sub-assembly on the bench: carrier US_HCL1-2 (before the board drops in),
//    US_HCT1-2; counterweight US_CW1-2 through the slot; 1..5 nuts into each trim well, then US_CWT1-4 from below
//    (they thread up through the nuts); rotor onto the journal (boss into the socket).
//  11 AS5600 onto the gantry from below: US_AS1-2. 12 gantry onto the base from below: US_GT1-2.
//  LiDAR module on the bench: ballast (60 M3 + 40 M2.5 nuts), lid, LD1-3.
//  13 module slides on from -Y until the latch clicks (the TU1 head runs in the underside channel); 14 harness plug pushed -X onto the dock.

// ================= ASSEMBLY / DISPATCH =================
module asm_common(){ color("Gainsboro") deck(); color("Gainsboro") belly_frame(); color("Gainsboro") battery_tray();
  color("Gainsboro") bank_cradle(); color("DimGray") harness_plug();
  color("Silver") turret_shim(); color("Silver") turret_rail(); }
module asm_us(){ asm_common(); color("Orange"){ us_base(); us_gantry();
  translate([SV_X,0,0]) rotate([0,0,180/Z_PINION - rot_a*Z_ROTOR/Z_PINION]) translate([-SV_X,0,0]) us_pinion();  // meshed phase
  translate([AXIS_X,0,0]) rotate([0,0,rot_a]) { us_rotor(); us_head_carrier(); us_counterweight(); } } }
module asm_lidar(){ asm_common(); color("Orange"){ lidar_base(); lidar_ballast_lid(); } }

// print orientation transforms (bed face at z = 0)
module on_bed(z0){ translate([0,0,-z0]) children(); }
if (part=="asm_us") asm_us();
else if (part=="asm_lidar") asm_lidar();
else if (part=="deck") on_bed(plate_top) deck();
else if (part=="turret_shim") on_bed(deck_top) turret_shim();
else if (part=="turret_rail") on_bed(Z_RAIL0) turret_rail();
else if (part=="harness_plug") on_bed(deck_top) harness_plug();
else if (part=="bank_cradle") on_bed(Z_BELLY) bank_cradle();
else if (part=="belly_frame") rotate([180,0,0]) translate([0,0,-(plate_top-plate_t)]) belly_frame(); // plate face down
else if (part=="battery_tray") on_bed(Z_BELLY+3) battery_tray();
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
