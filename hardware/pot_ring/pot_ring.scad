// Potentiometer ring encoder for an arm joint: absolute joint angle at power-up.
//
//   ring_half   printed twice: a split ring gear that fixes to the MOVING side of the
//               joint, around the harmonic drive housing (split so it fits on without
//               taking the joint apart). VHB tape or M3 screws.
//   pinion      on the shaft of a 10-turn potentiometer, meshes with the ring.
//   bracket     holds the potentiometer; screws to a wall on the FIXED side.
//
// The pinion is sized from joint_range so the potentiometer uses ~9.4 of its 10 turns
// over the joint's travel: the smaller the range, the finer the reading.
//
// Frame: Z = joint axis; z = 0 is the moving face the ring sits on, the fixed side is
// towards +Z. The potentiometer sits on the +Y side of the axis (pot_ang in the
// scene file rotates the whole set).
//
//   openscad -D 'part="ring_half"' -o ring_half.stl pot_ring.scad      (print 2)
//   openscad -D 'part="pinion"'    -o pinion.stl    pot_ring.scad
//   openscad -D 'part="bracket"'   -o bracket.stl   pot_ring.scad
// See README.md for fitting, wiring and calibration.

part = "all";                // ring_half | pinion | bracket | all (assembled, for checking)

/* [Joint: defaults are the elbow, from the URDF CAD; check on the real arm] */
joint_range  = 300;          // degrees of joint travel actually used
housing_r    = 40;           // radius of the fixed housing the ring must clear
wall_r       = 50;           // distance from the axis to the fixed wall the bracket screws to
wall_hole_z  = 44;           // height (from the moving face) of the bracket's two screws
wall_top_z   = 55;           // top of that wall

/* [Gears] */
m            = 1.0;          // module
ring_T       = 130;          // ring teeth (even): pitch diameter = ring_T * m
use_turns    = 9.4;          // potentiometer turns used over joint_range (of 10)
pinion_T     = max(11, ceil(ring_T * joint_range / (360 * use_turns)));
pressure     = 20;
backlash     = 0.15;         // mm, on each gear
ring_h       = 6;            // ring thickness
ring_ir      = housing_r + 3;
ring_screw_a = [30, 90, 120];// M3 screw angles in each half (0-180); both halves the same.
                             // Put them where the moving face has material under the ring
                             // (elbow: it's missing on the forearm-tube side). Or use VHB.
ring_rot     = 0;            // scene only: ring halves' rotation about the axis
gap          = 1;            // pinion clearance above the moving face

/* [Potentiometer: Bourns 3590S-2-103L or a 22 mm 10-turn clone, 10 kOhm] */
shaft_d      = 6.35;         // 1/4" (clones are often 6.0)
shaft_out    = 22;           // shaft length beyond the bushing
bushing_d    = 9.5;          // 3/8"-32 thread
bushing_l    = 9.5;
body_d       = 22.2;
body_l       = 20;

/* [Bracket] */
plate_t      = 3;
web_t        = 4;
br_w         = 30;
slot         = 1.0;          // +/- radial adjustment of the pot hole to set the mesh

$fn = 64;

// ------------------------------------------------------------------ derived
ratio   = ring_T / pinion_T;
cdist   = (ring_T + pinion_T) * m / 2;          // axis to pot shaft
hub_h   = 6;
z_bush  = gap + (ring_h - gap) + hub_h + 0.5;   // bottom of the bushing
z_plate = z_bush + bushing_l;                   // top of the bracket plate = pot body base

echo(str("pinion ", pinion_T, "T, ratio ", ratio, ": ", joint_range * ratio / 360,
         " pot turns over ", joint_range, " deg; pot ", cdist, " mm from the axis"));
assert(joint_range * ratio / 360 <= 9.6, "potentiometer would run out of turns");
assert(ring_T % 2 == 0, "ring_T must be even (two identical halves)");
assert(shaft_out >= z_bush - gap, str("pot shaft too short: needs ", z_bush - gap, " mm"));
assert(ring_T * m / 2 - 1.25 * m - ring_ir >= 8, "ring too narrow: raise ring_T or lower housing_r");
assert(cdist - body_d / 2 >= wall_r + web_t + 1, "pot body would hit the bracket web: raise ring_T");

// ------------------------------------------------------------------ gears
function inv(r, rb) = let(t = sqrt(max(0, (r / rb) * (r / rb) - 1))) t * 180 / PI - atan(t);

module gear2d(T) {
    rp = T * m / 2; rb = rp * cos(pressure); ra = rp + m; rf = rp - 1.25 * m;
    ht = 90 / T - (backlash / 2) / rp * 180 / PI;            // half tooth at pitch, deg
    invp = tan(pressure) * 180 / PI - pressure;
    r0 = max(rb, rf);
    rs = [for (i = [0 : 8]) r0 + (ra - r0) * i / 8];
    phi = function(r) ht + invp - inv(r, rb);
    tooth = concat(
        [[rf * cos(-phi(r0)), rf * sin(-phi(r0))]],
        [for (r = rs) [r * cos(-phi(r)), r * sin(-phi(r))]],
        [for (i = [8 : -1 : 0]) let(r = rs[i]) [r * cos(phi(r)), r * sin(phi(r))]],
        [[rf * cos(phi(r0)), rf * sin(phi(r0))]]);
    union() {
        circle(r = rf, $fn = 4 * T);
        for (i = [0 : T - 1]) rotate(360 * i / T) polygon(tooth);
    }
}

// one half: teeth centred on 0..180 deg, split in the gaps
module ring_half() {
    rf = ring_T * m / 2 - 1.25 * m;
    screw_r = (ring_ir + rf) / 2;
    difference() {
        linear_extrude(ring_h) intersection() {
            difference() { gear2d(ring_T); circle(r = ring_ir, $fn = 180); }
            rotate(-180 / ring_T) translate([-200, 0]) square(400);
        }
        for (a = ring_screw_a) rotate(a)
            translate([screw_r, 0, -1]) {
                cylinder(d = 3.4, h = ring_h + 2);
                translate([0, 0, ring_h + 1 - 3]) cylinder(d = 6.2, h = 4);    // head counterbore
            }
        // alignment mark on the outer face, at 90 deg: line up with the joint's zero
        rotate(90) translate([ring_ir + 1.5, 0, ring_h - 0.6]) cylinder(d = 1.5, h = 1);
    }
}

module pinion() {
    difference() {
        union() {
            linear_extrude(ring_h - gap) gear2d(pinion_T);
            translate([0, 0, ring_h - gap]) cylinder(d = 14, h = hub_h);
        }
        translate([0, 0, -1]) cylinder(d = shaft_d + 0.2, h = 30);
        // M3 grub screw and nut trap in the hub
        translate([0, 0, ring_h - gap + hub_h / 2]) rotate([0, 90, 0]) {
            cylinder(d = 3.2, h = 10);
            translate([0, 0, 4]) rotate(30) cylinder(d = 6.4, h = 2.6, $fn = 6);
        }
        translate([4, -3.2, ring_h - gap + hub_h / 2 - 3.2 + 0]) cube([2.6, 6.4, hub_h]);
    }
}

// bracket in joint coordinates: pot axis at (0, cdist), wall at y = wall_r
module bracket() {
    difference() {
        union() {
            translate([-br_w / 2, wall_r + 0.5, z_plate - plate_t])
                cube([br_w, cdist + body_d / 2 - wall_r, plate_t]);
            translate([-br_w / 2, wall_r + 0.5, z_plate - plate_t])
                cube([br_w, web_t, wall_top_z - (z_plate - plate_t)]);
            // gussets
            for (x = [-br_w / 2, br_w / 2 - 3])
                translate([x, wall_r + 0.5 + web_t, z_plate]) rotate([90, 0, 90])
                    linear_extrude(3) polygon([[0, 0], [8, 0], [0, 12]]);
        }
        // pot bushing: slot for setting the mesh
        hull() for (dy = [-slot, slot]) translate([0, cdist + dy, z_plate - plate_t - 1])
            cylinder(d = bushing_d + 0.3, h = plate_t + 2);
        for (x = [-9, 9]) translate([x, wall_r - 1, wall_hole_z]) rotate([-90, 0, 0])
            cylinder(d = 3.4, h = web_t + 3);
    }
}

module pot() {
    translate([0, cdist, 0]) {
        color("silver") translate([0, 0, gap]) cylinder(d = shaft_d, h = z_bush - gap);
        color("dimgray") translate([0, 0, z_bush]) cylinder(d = bushing_d, h = bushing_l);
        color("dimgray") translate([0, 0, z_plate - plate_t - 2]) cylinder(d = 12.7, h = 2, $fn = 6);
        color("black") translate([0, 0, z_plate]) cylinder(d = body_d, h = body_l);
    }
}

module assembly() {
    rotate(ring_rot) { color("orange") ring_half(); color("darkorange") rotate(180) ring_half(); }
    color("gold") translate([0, cdist, gap]) rotate(180 / pinion_T * ((pinion_T + 1) % 2)) pinion();
    color("magenta") bracket();
    pot();
}

if (part == "none") ;
else if (part == "ring_half") ring_half();
else if (part == "pinion") pinion();
else if (part == "bracket") translate([0, 0, -(z_plate - plate_t)]) bracket();
else assembly();
