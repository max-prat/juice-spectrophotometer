// =====================================================================
//  Fasteners, following the OpenFlexure Microscope v7 convention:
//    - M3x10 cap head screws (2.5 mm hex key) into TRAPPED M3 hex nuts
//    - No.2 x 6.5 mm self-tapping screws for circuit boards
//  Nut sizes are standard M3 (5.5 mm across flats, 2.4 mm thick). The
//  slot/seat clearances below are this project's own: the OpenFlexure
//  build pages give the method but not the dimensions, so print
//  nut_trap_test.scad first and adjust slot_w / nut_af if needed.
//
//  How a trap works (same as the OpenFlexure "mounting trapped nuts"):
//    1. slide the nut along the slot until it sits on the screw axis
//    2. put an M3x10 screw in the hole and tighten until reasonable
//       resistance: the nut is pulled out of the loose slot into the
//       tight hexagonal seat and stays there
//    3. remove the screw; fit the mating part and screw in for real
// =====================================================================
m3_clear = 3.4;                 // clearance hole
m3_head_d = 6.0; m3_head_h = 3.2;   // counterbore for a cap head (5.5 x 3)
m3_len = 10;
nut_af = 5.5; nut_t = 2.4;
nut_ac = 2*nut_af/sqrt(3);      // 6.35 across corners
slot_w = 5.9; slot_h = 2.8;     // loose slot the nut slides along
seat_z0 = 3.0; seat_h = 1.0;    // tight hex seat, 3 mm in from the mating face
trap_shaft = 7.8;               // hole depth from the mating face
no2_pilot = 1.8; no2_depth = 7; // pilot hole for No.2 self-tapping screws

// ---- Teardrop holes (Rev C.1) ----------------------------------------
// Every round hole whose axis is horizontal in the print gets a pointed top,
// so its roof is two straight overhangs instead of an unsupported arc.
// Shape from the design drawing: a 5 mm hole with its apex 1.00 mm above the
// radius, i.e. apex at 1.4 x radius from the centre; the sides are tangent to
// the circle at 44.4 deg from horizontal. The same ratio is used for every
// diameter, so the side angle stays 44.4 deg.
tear_k = 1.4;
module teardrop2d(d) {           // point toward 2D +y
    hull() { circle(d=d); translate([0, tear_k*d/2]) square(0.01, center=true); }
}
module teardrop_x(d, h) rotate([90,0,90])  linear_extrude(h) teardrop2d(d);  // along +x, point +z
module teardrop_y(d, h) rotate([90,0,180]) linear_extrude(h) teardrop2d(d);  // along +y, point +z

// Extrude 2D children drawn in the (y, z) plane along +x, from x0 for length L.
module yz_extrude(x0, L) translate([x0, 0, 0]) rotate([90, 0, 90]) linear_extrude(L) children();

// Local frame: the screw enters at the origin along +z (mating face at z=0).
// The nut slides in along local +x (turned by slot_rot about z) from an open
// face slot_len away. Use inside difference().
// tear: for a trap whose screw axis is horizontal in the print, the angle (deg,
// in the local xy plane) of the direction that ends up pointing UP; the shaft
// is then a teardrop pointing that way. Leave undef for vertical screws.
module m3_nut_trap(slot_len, slot_rot=0, tear=undef) {
    translate([0, 0, -eps])
        if (is_undef(tear)) cylinder(d=m3_clear, h=trap_shaft+eps);
        else rotate([0, 0, tear-90]) linear_extrude(trap_shaft+eps) teardrop2d(m3_clear);
    rotate([0, 0, slot_rot]) {
        translate([0, 0, seat_z0]) cylinder(d=nut_ac, h=seat_h+eps, $fn=6);
        translate([-nut_ac/2-0.1, -slot_w/2, seat_z0+seat_h])
            cube([slot_len+nut_ac/2+0.1, slot_w, slot_h]);
    }
}
