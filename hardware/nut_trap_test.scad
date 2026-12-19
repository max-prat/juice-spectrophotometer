// Print this first (about 1 g), as OpenFlexure does with its nut_trap_test:
// the nut must slide into the slot, be pulled into the seat by an M3x10 screw
// tightened to reasonable resistance, and stay put when the screw is removed.
include <params.scad>
include <ofm_hardware.scad>
difference() {
    cube([12, 10, 9]);
    translate([6, 5, 0]) m3_nut_trap(6+eps, 0);
}
