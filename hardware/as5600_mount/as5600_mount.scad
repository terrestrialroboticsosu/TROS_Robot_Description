// AS5600 absolute encoder mount for an arm joint: two printed parts.
//
//   magnet_cap      fits on the ROTATING side of the joint, centred on the joint
//                   axis, and holds a diametric magnet exactly on the axis.
//   sensor_bracket  bolts to the NON-rotating side and holds the AS5600 board
//                   over the magnet, chip facing it, a small air gap away.
//
// It only matters that the magnet and sensor are on opposite sides of the joint;
// which side turns makes no difference to the angle.
//
// Coordinates: the joint axis is Z. The outer face of the magnet is at Z = 0,
// facing +Z (out of the joint). Printing: the bracket lies on its side (Z-shaped
// profile on the bed), no supports. The bolt-on cap prints boss up, no supports;
// the slip-over cap prints skirt down with build-plate-only supports in the recess.
//
// Set the parameters for each joint (measure the real arm), then in OpenSCAD:
// F6 to render, File > Export > STL. Or from a terminal:
//   openscad -D 'part="magnet_cap"' -o cap.stl as5600_mount.scad
//   openscad -D 'part="sensor_bracket"' -o bracket.stl as5600_mount.scad
// See README.md for how to measure, mount, centre, wire and check it.

part = "both";               // "magnet_cap", "sensor_bracket" or "both" (preview only)

/* [Magnet: 6 x 2.5 mm DIAMETRIC magnet, bought separately (not included with the
   Adafruit board; Adafruit's own disc magnets are axial and won't work)] */
magnet_d   = 6.0;            // mm
magnet_h   = 2.5;            // mm
magnet_fit = 0.15;           // extra pocket diameter for a press fit; tune for your printer

/* [Magnet cap: how it attaches to the rotating face] */
cap_style     = "rim";       // "rim": fits over a round cover or hub (no drilling)
                             // "bolts": clamps under existing bolts on a bolt circle
cover_d       = 60;          // rim: outside diameter of the round cover/hub it fits over
rim_clearance = 0.3;         // rim: slip fit; add VHB tape or a drop of glue
rim_depth     = 4;           // rim: how far the skirt reaches down over the cover
bolt_circle_d = 40;          // bolts: diameter of the circle through the bolt centres
bolt_count    = 6;
bolt_hole_d   = 3.4;         // bolts: clearance hole (3.4 = M3, 4.5 = M4)
cap_t         = 3.0;         // plate thickness under the boss
boss_d        = 10;          // raised boss carrying the magnet: it lets the board's
                             // connectors pass over the rest of the cap
wall          = 2.0;

/* [Board: Adafruit AS5600 breakout, product 6357 (from Adafruit's PCB file)] */
board_w    = 25.4;           // along X
board_l    = 17.78;          // along Y; the pin row is on the +Y edge
board_t    = 1.6;
board_fit  = 0.4;            // pocket clearance
chip_h     = 1.75;           // SOIC-8 height; the chip is at the board centre
chip_x     = 0;              // chip centre relative to board centre
chip_y     = 0;
comp_h     = 3.0;            // tallest part on the chip side (STEMMA QT connectors, ~2.9 mm;
                             // also the M2.5 screw heads)
comp_r     = 7.0;            // nearest those parts come to the chip centre
hole_dx    = 20.32;          // M2.5 mounting holes, 4 of them
hole_dy    = 12.7;
screw_d    = 2.2;            // pilot for M2.5 self-tapping into the print
pin_y      = 6.35;           // pin row centre from board centre (VIN 3Vo GND SCL SDA OUT)
pin_span   = 16.5;           // length of the wire slot over the pin row
pin_slot   = 3.2;            // its width

/* [Sensor bracket: where it bolts to the non-rotating side] */
reach       = 45;            // from the joint axis out to the centre of the mounting slots
rotating_r  = 0;             // radius of anything that turns under the arm, if bigger than
                             // the magnet cap (e.g. a gear's tip radius on the wrist); the
                             // post must stand outside it
mount_depth = 10;            // from the mounting face up to the magnet face (Z = 0);
                             // positive = mounting face is further into the joint
air_gap     = 1.0;           // chip top to magnet face (AS5600 works from ~0.5 to 3 mm)
arm_t       = 4;             // thickness of the arm carrying the board
post_t      = 5;             // thickness of the upright post
base_t      = 4;             // thickness of the foot
base_l      = 22;            // foot length along X
slot_d      = 4.5;           // slot width (4.5 = M4, 3.4 = M3)
slot_len    = 8;             // adjustment range along X (+/- half of this)
slot_pitch  = 14;            // Y distance between the two slots

$fn = 72;

// ---------------------------------------------------------------- derived
cap_r = (cap_style == "rim")
    ? (cover_d + rim_clearance) / 2 + wall
    : bolt_circle_d / 2 + bolt_hole_d / 2 + wall + 2;
boss_h = max(1.0, comp_h - chip_h - air_gap + 1.0);   // connectors clear the cap by 1 mm
arm_w  = max(board_l + board_fit + 2 * wall, slot_pitch + slot_d + 2 * wall);
arm_z0 = air_gap + chip_h;                    // underside of the board = top of the chip
arm_z1 = arm_z0 + board_t + arm_t;            // top of the arm
post_x = reach - base_l / 2;                  // inner face of the post

assert(cap_t + boss_h > magnet_h + 0.6, "cap too thin under the magnet");
assert(boss_d / 2 < comp_r - 1, "boss would hit the board's connectors: reduce boss_d");
assert(boss_d >= magnet_d + 2, "boss too small for the magnet");
clear_r = max(cap_r, rotating_r);
assert(post_x - clear_r >= 1.5,
       str("Post would hit the rotating part: increase reach to at least ",
           clear_r + 1.5 + base_l / 2, " mm"));
assert(mount_depth + arm_z0 > base_t,
       "Mounting face is too close to the magnet face: post would have no height");

// ---------------------------------------------------------------- magnet cap
module magnet_cap() {
    difference() {
        union() {
            translate([0, 0, -boss_h - cap_t]) cylinder(r = cap_r, h = cap_t);
            translate([0, 0, -boss_h - 0.01]) cylinder(d = boss_d, h = boss_h + 0.01);
            if (cap_style == "rim")
                translate([0, 0, -boss_h - cap_t - rim_depth]) cylinder(r = cap_r, h = rim_depth);
        }
        // magnet pocket on the axis, in the boss, magnet face flush with Z = 0
        translate([0, 0, -magnet_h]) cylinder(d = magnet_d + magnet_fit, h = magnet_h + 1);
        if (cap_style == "rim")
            // recess that fits over the cover
            translate([0, 0, -boss_h - cap_t - rim_depth - 1])
                cylinder(d = cover_d + rim_clearance, h = rim_depth + 1);
        else
            for (i = [0 : bolt_count - 1])
                rotate([0, 0, 360 * i / bolt_count])
                    translate([bolt_circle_d / 2, 0, -boss_h - cap_t - 1])
                        cylinder(d = bolt_hole_d, h = cap_t + 2);
        // index notch on the edge: line it up with a mark on the joint so the cap
        // goes back on at the same angle after removal (keeps the calibration)
        translate([cap_r, 0, -boss_h - cap_t - rim_depth - 1]) cylinder(d = 2, h = cap_t + rim_depth + 2);
    }
}

// ---------------------------------------------------------------- sensor bracket
module slot2d() {
    hull() for (dx = [-slot_len / 2, slot_len / 2]) translate([dx, 0]) circle(d = slot_d);
}

module sensor_bracket() {
    foot_z0 = -mount_depth;
    difference() {
        union() {
            // arm over the magnet, from beyond the board to the post
            translate([-(board_w / 2 + abs(chip_x) + wall), -arm_w / 2, arm_z0])
                cube([post_x + post_t + board_w / 2 + abs(chip_x) + wall, arm_w, board_t + arm_t]);
            // upright post
            translate([post_x, -arm_w / 2, foot_z0]) cube([post_t, arm_w, arm_z1 - foot_z0]);
            // foot on the mounting face
            translate([post_x, -arm_w / 2, foot_z0]) cube([base_l, arm_w, base_t]);
        }
        // board pocket in the underside of the arm, chip centred on the axis
        translate([-chip_x - (board_w + board_fit) / 2, -chip_y - (board_l + board_fit) / 2, arm_z0 - 1])
            cube([board_w + board_fit, board_l + board_fit, board_t + 1]);
        // slot over the pin row: solder VIN, GND, OUT wires from the back, out through here
        translate([-chip_x - pin_span / 2, -chip_y + pin_y - pin_slot / 2, arm_z0 - 1])
            cube([pin_span, pin_slot, board_t + arm_t + 2]);
        // pilot holes for the board's four M2.5 holes (screws go in from the chip side)
        for (sx = [-1, 1], sy = [-1, 1])
            translate([-chip_x + sx * hole_dx / 2, -chip_y + sy * hole_dy / 2, arm_z0 - 1])
                cylinder(d = screw_d, h = board_t + arm_t + 2);
        // small hole marking the chip centre, for lining it up over the magnet
        translate([-chip_x, -chip_y, arm_z0]) cylinder(d = 3, h = board_t + arm_t + 1);
        // two mounting slots in the foot, adjustable along X (towards/away from the axis)
        for (y = [-slot_pitch / 2, slot_pitch / 2])
            translate([reach, y, foot_z0 - 1]) linear_extrude(base_t + 2) slot2d();
    }
}

// ---------------------------------------------------------------- output
if (part == "magnet_cap") magnet_cap();
else if (part == "sensor_bracket") sensor_bracket();
else {
    color("orange") magnet_cap();
    color("steelblue") sensor_bracket();
    color("silver") translate([0, 0, -magnet_h]) cylinder(d = magnet_d, h = magnet_h);
    // board and its connectors (for checking clearance only)
    %translate([-chip_x - board_w / 2, -chip_y - board_l / 2, arm_z0]) cube([board_w, board_l, board_t]);
    %for (sx = [-1, 1]) translate([-chip_x + sx * (comp_r + 2.1), -chip_y, arm_z0 - comp_h / 2])
        cube([4.2, 6, comp_h], center = true);
    %translate([-chip_x, -chip_y, arm_z0 - chip_h / 2]) cube([5, 4, chip_h], center = true);
}
