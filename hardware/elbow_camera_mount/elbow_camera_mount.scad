// Elbow camera bracket: holds the Arducam B0322 (OV2311, 38 x 38 mm board) on the
// forearm's flat elbow plate, looking down the forearm towards the gripper.
//
// Frame (mm): the plate's outer face. X along the forearm towards the wrist, Y along
// the elbow axis, Z out of the face. Origin: the plate frame used in README.md.
// The bracket bolts through three of the plate's existing 4.4 mm holes (column at
// X = 36.8, Y = 50.2 / 70.4 / 90.2); replace those screws with M4s 6 mm longer.
//
// Camera pose (from the placement study, see README.md): board centre at
// (-6.6, 59.7, 57.9), lens along +X, image right along -Y, image down towards the
// plate, so the keyboard appears level while typing.
//
//   openscad -o elbow_camera_mount.stl elbow_camera_mount.scad
//   openscad -D 'show="assembly"' elbow_camera_mount.scad      (bracket + camera mesh, if present)

show = "bracket";          // "bracket" or "assembly"

/* [Plate and screws] */
base_t      = 6;           // base thickness on the plate
base_u      = [-25, 44];   // base extent along X
base_w      = [42, 98];    // base extent along Y
plate_holes = [[36.8, 50.2], [36.8, 70.4], [36.8, 90.2]];
m4_clear    = 4.5;
// other holes in the plate under the base: recessed in case a screw head is there
plate_reliefs = [[19.6, 42.9, 10], [-2.8, 44.6, 11], [17.3, 68.9, 12]];

/* [Camera board: Arducam B0322] */
board       = 38;
hole_pitch  = 33.86;       // M2.5 holes, 3.0 mm
pilot       = 2.2;         // M2.5 self-tapping into the posts
board_back  = -2.62;       // board's back face, camera frame z
post_len    = 5;           // clears the parts on the back (deepest: connector, z = -6.24)
holder_t    = 4;
connector   = [[-12, -17], [-2, -10.5]];   // USB connector footprint (camera x, y), plus margin

/* [Camera pose in the plate frame] */
cam_pos = [-6.6, 59.7, 57.9];
// columns: camera x (image right), y (image down), z (optical axis)
cam_R = [[ 0.054,  0.042,  0.998],
         [-0.997, -0.060,  0.057],
         [ 0.062, -0.997,  0.039]];

$fn = 48;

holder_z1 = board_back - post_len;          // holder front face (camera frame)
holder_z0 = holder_z1 - holder_t;

function T() = [[cam_R[0][0], cam_R[0][1], cam_R[0][2], cam_pos[0]],
                [cam_R[1][0], cam_R[1][1], cam_R[1][2], cam_pos[1]],
                [cam_R[2][0], cam_R[2][1], cam_R[2][2], cam_pos[2]],
                [0, 0, 0, 1]];

module in_camera_frame() { multmatrix(T()) children(); }

module holder_plate() {
    translate([-board / 2 - 3, -board / 2 - 3, holder_z0])
        minkowski() { cube([board + 6 - 8, board + 6 - 8, holder_t / 2]); translate([4, 4, 0]) cylinder(r = 4, h = holder_t / 2); }
}

module posts() {
    for (sx = [-1, 1], sy = [-1, 1])
        translate([sx * hole_pitch / 2, sy * hole_pitch / 2, holder_z1 - 0.01])
            cylinder(d = 6.5, h = post_len + 0.01);
}

module base() {
    translate([base_u[0], base_w[0], 0]) cube([base_u[1] - base_u[0], base_w[1] - base_w[0], base_t]);
}

// web from the base (behind the camera) to the back of the holder: kept behind the
// holder's front face so nothing reaches into the camera's view
module web() {
    hull() {
        translate([base_u[0], base_w[0] + 4, 0]) cube([9, base_w[1] - base_w[0] - 8, base_t]);
        in_camera_frame() holder_plate();
    }
}

module bracket() {
    difference() {
        union() {
            base();
            web();
            in_camera_frame() posts();
        }
        // screws through the plate's existing holes, heads on top of the base
        for (h = plate_holes) translate([h[0], h[1], -1]) cylinder(d = m4_clear, h = base_t + 2);
        for (r = plate_reliefs) translate([r[0], r[1], -1]) cylinder(d = r[2], h = 3 + 1);
        in_camera_frame() {
            // M2.5 pilots in the posts and holder
            for (sx = [-1, 1], sy = [-1, 1])
                translate([sx * hole_pitch / 2, sy * hole_pitch / 2, holder_z0 - 1])
                    cylinder(d = pilot, h = post_len + holder_t + 2);
            // channel for the USB plug and cable: straight back through the holder and
            // the web, open to the outer edge so the cable drops in
            translate([connector[0][0], connector[0][1] - 40, -80])
                cube([connector[1][0] - connector[0][0], connector[1][1] - connector[0][1] + 40, 80 + holder_z1 + 0.01]);
        }
    }
}

if (show == "assembly") {
    color("steelblue") bracket();
    color("dimgray") in_camera_frame() import("B0322.stl");
} else {
    bracket();
}
