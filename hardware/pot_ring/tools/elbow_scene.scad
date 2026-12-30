// The elbow's CAD with the potentiometer ring parts in place, for checking fit.
// First export the CAD (from the package root, workspace sourced):
//   python3 hardware/pot_ring/tools/export_joint.py arm_mid_joint hardware/pot_ring/tools/cad
// Elbow frame: Z = joint axis; the forearm face the ring sits on is at z = -10.
use <../pot_ring.scad>
color("steelblue", 0.9) import("cad/arm_mid_joint_parent.stl");   // upper-arm side, fixed
color("limegreen", 0.9) import("cad/arm_mid_joint_child.stl");    // forearm side, moves
color("red") cylinder(d = 1.5, h = 240, center = true);           // joint axis
translate([0, 0, -10]) assembly();
