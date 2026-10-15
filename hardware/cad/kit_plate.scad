// kit_plate.scad: the chassis kit's clear acrylic plate, every cut-out in it, and everything fixed to it
// (the two motors and their brackets and screws, the two wheels, the caster and its four brass posts).
//
// WHERE THE NUMBERS COME FROM
//   * MEASURED: ruler measurements of the real kit: the plate's length (130 + 78 = 208), the height of its top above the floor
//     (49), the wheel size and track, and the motor's extent. The photos are scaled so the plate is 208 long.
//   * PHOTOS: everything else was measured from three photos of the real plate (flat on the ruler, hanging, and on
//     the built chassis seen from above). Each feature was found in every photo it shows up in, and all photos were
//     solved together, so every position is the average of 2 to 6 sightings.
//       - The outline and the position of every cut-out: about +/-0.5 mm.
//       - The size of the small round holes: +/-0.5 mm (they are only 8 to 10 pixels across in the photos).
//         They are rounded to the nearest 0.5 mm.
//       - The rectangular cut-outs: +/-0.5 mm.
//       - The two bracket slots: +/-1 mm. The brackets sit in them in every photo, so the slots are never seen
//         empty; their size is the bracket's tongue (measured from above) plus a little clearance.
//   * NOT MEASURED: values marked so are the usual size of that part. Check them before you rely on them.
//
// The coordinates: millimetres. +X forward, +Y left, +Z up. The origin is the middle of the drive axle, on the floor.
// To see it: open this file in OpenSCAD and press F5. To see something else, change the line kit_part = "plate"; near the
// end to "outline" (the flat outline), "chassis" (everything assembled) or "attached" (only the parts fixed to the plate).
// To export from PowerShell instead (OpenSCAD writes the file a moment after the command returns):
//   openscad -D 'kit_part=\"plate\"' -o kit_plate.stl kit_plate.scad
//   openscad -D 'kit_part=\"outline\"' -o kit_plate.svg kit_plate.scad
//   openscad -D 'kit_part=\"chassis\"' -o kit_chassis.stl kit_plate.scad
// sensorbot.scad includes this file to use its sizes and shapes. It sets KIT_EMBED, so nothing below is drawn then.
$fa = 1; $fs = 0.2;

// ---------------- the plate ---------------- //
plate_top  = 49.0;    // MEASURED: from the floor to the top of the plate
plate_t    = 3.0;     // NOT MEASURED: the thickness of the plate (the kit's makers say about 3 mm)
half_w     = 49.3;    // half the width of the plate between the wheels (the photos: 98.6 wide; the ruler said 98)
x_front    = 130.0;   // MEASURED: the front edge (the tip of the front curve)
x_rear     = -78.0;   // MEASURED: the rear edge (the tip of the rear curve)
front_cx   = -1.6;    // the front edge is part of a circle centred at (front_cx, 0)...
front_R    = x_front - front_cx;   // ...that passes through x_front: radius 131.6
corner_r   = 12.7;    // the two front corners are rounded with this radius
x_step     = -42.0;   // where the wide rear skirt starts: its front edge is straight, across the plate
rear_cx    = 41.0;    // the skirt's back edge is part of a circle centred at (rear_cx, 0)...
rear_R     = rear_cx - x_rear;     // ...that passes through x_rear: radius 119.0
tip_r      = 6.2;     // the two ends of the skirt are rounded with this radius (the skirt is 150.5 wide)

// The round holes: [X, Y, diameter]. Each one is cut on both sides (at +Y and at -Y).
HOLES_PAIRED = [
    [123.5, 14.1, 4.0],    // the caster's four screws (front pair)
    [101.5, 14.2, 4.0],    // the caster's four screws (rear pair)
    [118.9, 44.4, 3.0],    // only about 0.5 mm from the rounded corner
    [ 62.5, 37.6, 4.5],
    [ 47.2, 45.8, 3.0],
    [ 32.4, 14.9, 3.5],
    [-20.5, 24.1, 3.5],
    [-34.8, 42.5, 3.5],
    [-57.9, 23.8, 4.0],
    [-58.9, 59.3, 3.0],
    [-66.3, 47.4, 3.0],    // only about 0.5 mm from the rear edge
    [-74.9,  7.2, 4.0],
];
// The round holes on the centre line: [X, diameter]
HOLES_CENTRE = [[16.3, 3.5], [1.4, 3.0], [-14.8, 3.0]];
BIG_HOLE = [-47.4, 18.8];    // the large round hole at the back: [X, diameter]

// The rectangular cut-outs: [X, Y, size along X, size along Y]. Each one is cut on both sides.
RECTS_PAIRED = [
    [ 93.5, 39.5, 4.0, 8.0],    // the three slots beside the caster
    [ 85.6, 39.5, 4.0, 8.0],
    [ 77.8, 39.7, 4.0, 8.0],
    [-42.2, 25.2, 8.0, 4.5],    // the three slots in front of the skirt
    [-42.1, 33.0, 8.0, 4.5],
    [-42.2, 40.9, 8.0, 4.5],
    [ 21.8, 28.5, 16.0, 3.2],   // the bracket slot: the motor bracket's tongue goes through it (+/-1 mm)
];
CENTRE_RECT = [29.5, 13.0, 9.0];    // the rectangle on the centre line: [X, size along X, size along Y]
OBLONG = [68.3, 19.4, 14.0, 4.0];   // the two rounded slots ahead of the motors: [X, Y, length along Y, width]
CROSS = [1.7, 21.8];                // the two "+" cut-outs, right over the motor shafts: [X, Y]
CROSS_BAR_X = [19.4, 6.0];          // the "+" is two bars: one long along X...
CROSS_BAR_Y = [6.0, 14.6];          // ...and one long along Y: [size along X, size along Y]

// The long slot across the back: two narrow bridges split it into three (for cable ties).
LONG_SLOT = [-67.6, 65.0, 4.0];     // [X, length along Y end to end, width]
LONG_BRIDGES = [-6.7, 6.7];         // the bridges' centres, as Y
LONG_BRIDGE_W = 2.5;
// The slanted slot on each side of the skirt, also split into three by two bridges.
DIAG_IN  = [-63.9, 37.5];           // the centre of its inner rounded end: [X, Y]
DIAG_OUT = [-47.1, 64.8];           // the centre of its outer rounded end
DIAG_W   = 3.5;
DIAG_BRIDGES = [7.8, 21.9];         // the bridges' centres, as the distance from DIAG_IN along the slot
DIAG_BRIDGE_W = 2.0;

// ---------------- the parts fixed to the plate ---------------- //
track      = 132.0;   // MEASURED: from one wheel's centre to the other's
wheel_d    = 70.0;    // MEASURED
wheel_w    = 25.0;
rim_d      = 52.0;    // NOT MEASURED: the yellow wheel inside the tyre
axle_z     = wheel_d / 2;
motor_x0   = -18.0;   // MEASURED: the rear end of the motor (the ear at the back of the gearbox)
motor_x1   = 65.0;    // MEASURED: the front end of the motor (the wheel-sensor housing)
motor_in_y = 20.5;    // MEASURED: the innermost point of each motor, as |Y|: the tips of its two screws
motor_z0   = 20.0;    // MEASURED: the lowest point of the motor
bracket_y0 = 27.0;    // the motor bracket's inner face, as |Y|: a clear plate 3 thick, against the gearbox (from the top-view photo)
gear_y0    = bracket_y0 + 3;   // the gearbox's inner face
gear_t     = 18.8;    // NOT MEASURED: the gearbox's thickness along the axle (the usual size of this motor); its outer face is then flush with the plate's side
gear_h     = 22.4;    // NOT MEASURED: the gearbox's height; its top touches the plate, the shaft is in its middle
gear_x1    = 25.0;    // where the gearbox ends and the motor can starts (from the top-view photo)
enc_x0     = 50.0;    // NOT MEASURED: where the wheel-sensor housing starts
screw_x    = 21.8;    // the two motor screws (M3 x 28), one above the other (from the top-view photo)
screw_z    = [27.0, 43.0];   // NOT MEASURED
bracket_x  = [13.3, 30.3];   // the bracket below the plate (NOT MEASURED: its width; the photos only show its top)
tongue_x   = [14.0, 29.6];   // its tongue, through the bracket slot (from the top-view photo)
tongue_up  = 3.4;            // NOT MEASURED: how far the tongue stands above the plate

caster_x   = 112.5;   // the caster's swivel axis: the middle of its four screws (the ruler said 113)
caster_plate = [31.5, 36.8, 1.5];   // its mounting plate: [along X, along Y, thick] (from the top-view photo)
post_h     = 13.0;    // the four brass posts between the plate and the caster (5 mm across the flats)
caster_wheel = [25.0, 14.0];        // [diameter, width] (from the front-view photo)
caster_trail = 14.6;  // how far the wheel trails behind the swivel axis: from the measured 28 mm swivel sweep

// ---------------- the plate's shape ---------------- //
module outline() {
    union() {
        // the main part: between the sides, clipped by the front circle, front corners rounded
        offset(r = corner_r) offset(delta = -corner_r) intersection() {
            translate([x_step - 20, -half_w]) square([x_front - x_step + 30, 2 * half_w]);
            translate([front_cx, 0]) circle(r = front_R);
        }
        // the rear skirt: the part of the rear circle behind x_step, its two ends rounded
        offset(r = tip_r) offset(delta = -tip_r) intersection() {
            translate([rear_cx, 0]) circle(r = rear_R);
            translate([x_rear - 5, -rear_R]) square([x_step - x_rear + 5, 2 * rear_R]);
        }
    }
}
module slot2d(p, q, w) { hull() { translate(p) circle(d = w); translate(q) circle(d = w); } }
module bridged_slot(p, q, w, at, bw) {     // a slot from p to q with bridges at distances `at` from p
    u = (q - p) / norm(q - p);
    difference() {
        slot2d(p, q, w);
        for (s = at) translate(p + s * u) rotate(atan2(u[1], u[0])) square([bw, w + 1], center = true);
    }
}
module cuts() {
    for (s = [1, -1]) {
        for (h = HOLES_PAIRED) translate([h[0], s * h[1]]) circle(d = h[2]);
        for (r = RECTS_PAIRED) translate([r[0], s * r[1]]) square([r[2], r[3]], center = true);
        translate([OBLONG[0], s * OBLONG[1]]) slot2d([0, -(OBLONG[2] - OBLONG[3]) / 2], [0, (OBLONG[2] - OBLONG[3]) / 2], OBLONG[3]);
        translate([CROSS[0], s * CROSS[1]]) { square(CROSS_BAR_X, center = true); square(CROSS_BAR_Y, center = true); }
        bridged_slot([DIAG_IN[0], s * DIAG_IN[1]], [DIAG_OUT[0], s * DIAG_OUT[1]], DIAG_W, DIAG_BRIDGES, DIAG_BRIDGE_W);
    }
    for (h = HOLES_CENTRE) translate([h[0], 0]) circle(d = h[1]);
    translate([BIG_HOLE[0], 0]) circle(d = BIG_HOLE[1]);
    translate([CENTRE_RECT[0], 0]) square([CENTRE_RECT[1], CENTRE_RECT[2]], center = true);
    e = (LONG_SLOT[1] - LONG_SLOT[2]) / 2;
    bridged_slot([LONG_SLOT[0], -e], [LONG_SLOT[0], e], LONG_SLOT[2], [for (b = LONG_BRIDGES) b + e], LONG_BRIDGE_W);
}
module plate_2d() { difference() { outline(); cuts(); } }
module plate() { color([0.85, 0.95, 1, 0.45]) translate([0, 0, plate_top - plate_t]) linear_extrude(plate_t) plate_2d(); }

// ---------------- the parts fixed to it (shown for the left side; the right side is a mirror image) ---------------- //
module hex(af, h) { cylinder(d = af / cos(30), h = h, $fn = 6); }
module motor() {
    gear_z0 = plate_top - plate_t - gear_h;
    color("SteelBlue") {
        translate([motor_x0 + 5.5, gear_y0, gear_z0]) cube([gear_x1 - motor_x0 - 5.5, gear_t, gear_h]);    // gearbox
        translate([motor_x0, gear_y0 + gear_t / 2 - 2.5, axle_z - 3]) cube([6, 5, 6]);                     // its rear ear
        translate([gear_x1, gear_y0 + gear_t / 2, axle_z + 1]) rotate([0, 90, 0]) cylinder(d = 20, h = enc_x0 - gear_x1);   // motor can
        translate([enc_x0, gear_y0, motor_z0]) cube([motor_x1 - enc_x0, gear_t, plate_top - plate_t - motor_z0]);          // wheel-sensor housing
    }
    color("WhiteSmoke") translate([0, gear_y0 - 9, axle_z]) rotate([-90, 0, 0]) cylinder(d = 5.4, h = track / 2 - wheel_w / 2 + 3 - gear_y0 + 9);  // the shaft, both ends
}
module bracket() {
    color([0.85, 0.95, 1, 0.6]) difference() {
        union() {
            translate([bracket_x[0], bracket_y0, motor_z0]) cube([bracket_x[1] - bracket_x[0], 3, plate_top - plate_t - motor_z0]);
            translate([tongue_x[0], bracket_y0, plate_top - plate_t]) cube([tongue_x[1] - tongue_x[0], 3, plate_t + tongue_up]);
        }
        for (z = screw_z) translate([screw_x, bracket_y0 - 1, z]) rotate([-90, 0, 0]) cylinder(d = 3.2, h = 5);
    }
}
module motor_screws() {     // M3 x 28: the head outside the gearbox, a nut on the bracket
    color("Silver") for (z = screw_z) translate([screw_x, 0, z]) rotate([-90, 0, 0]) {
        translate([0, 0, gear_y0 + gear_t - 28]) cylinder(d = 3, h = 28);
        translate([0, 0, gear_y0 + gear_t]) cylinder(d = 5.5, h = 2.1);
        translate([0, 0, bracket_y0 - 2.4]) hex(5.5, 2.4);
    }
}
module wheel() {
    function sector(r0, r1, a0, a1) = concat([for (a = [a0 : 2 : a1]) r1 * [cos(a), sin(a)]], [for (a = [a1 : -2 : a0]) r0 * [cos(a), sin(a)]]);
    translate([0, track / 2 - wheel_w / 2, axle_z]) rotate([-90, 0, 0]) {
        color("DimGray") rotate_extrude($fn = 96) translate([rim_d / 2, 0]) offset(r = 3) offset(delta = -3) square([(wheel_d - rim_d) / 2, wheel_w]);
        color("Gold") difference() {
            translate([0, 0, 2.5]) cylinder(d = rim_d + 1, h = wheel_w - 5);
            for (i = [0 : 4]) translate([0, 0, 1]) linear_extrude(wheel_w) polygon(sector(8, rim_d / 2 - 4, i * 72 + 12, i * 72 + 60));
        }
    }
}
module caster_posts() {
    for (h = [HOLES_PAIRED[0], HOLES_PAIRED[1]]) for (s = [1, -1]) translate([h[0], s * h[1], 0]) {
        z1 = plate_top - plate_t;
        z0 = z1 - post_h;
        color("Goldenrod") { translate([0, 0, z0]) hex(5, post_h); translate([0, 0, z0 - 6]) cylinder(d = 3, h = 6); }   // brass post, its stud down
        color("Silver") {
            translate([0, 0, z0 - caster_plate[2] - 2.4]) hex(5.5, 2.4);                                     // nut under the caster
            translate([0, 0, plate_top]) scale([1, 1, 1.65 / 2.85]) sphere(d = 5.7, $fn = 24);              // the screw's round head on top
            translate([0, 0, plate_top - 6]) cylinder(d = 3, h = 6);
        }
    }
}
module caster() {
    z1 = plate_top - plate_t - post_h;              // the top of the caster's mounting plate
    r = caster_wheel[0] / 2;
    translate([caster_x, 0, 0]) {
        color("Silver") {
            translate([0, 0, z1 - caster_plate[2]]) linear_extrude(caster_plate[2]) offset(r = 3) offset(delta = -3) square([caster_plate[0], caster_plate[1]], center = true);
            translate([0, 0, z1 - caster_plate[2] - 3]) cylinder(d = 24, h = 3);    // the swivel's bearing
            for (s = [1, -1]) translate([0, s * (caster_wheel[1] / 2 + 1.1), 0]) rotate([90, 0, 0]) linear_extrude(1.2, center = true)
                hull() { translate([0, z1 - caster_plate[2] - 4]) square([14, 2], center = true); translate([-caster_trail, r]) circle(r = 4); }   // the fork
        }
        color("WhiteSmoke") translate([-caster_trail, 0, r]) rotate([90, 0, 0]) cylinder(d = caster_wheel[0], h = caster_wheel[1], center = true);
    }
}
module attached() {
    for (m = [0, 1]) mirror([0, m, 0]) { motor(); bracket(); motor_screws(); wheel(); }
    caster(); caster_posts();
}

kit_part = "plate";
if (is_undef(KIT_EMBED)) {
    if (kit_part == "plate") plate();
    if (kit_part == "outline") plate_2d();
    if (kit_part == "chassis") { plate(); attached(); }
    if (kit_part == "attached") attached();
}
