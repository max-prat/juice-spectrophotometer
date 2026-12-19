// Sensor alignment gauge (print 1, about 4 g, any colour). Print before the block.
// A copy of the block wall at a sensor pocket: the same pocket outline and a 3 mm sight
// hole where the aperture is. Put the board on the cover's pegs (sensor side out), push
// the cover into the gauge with two M3 screws through the screw holes as pins, and look
// through the sight hole: the dark window on the chip should be centred in it.
// If it is off, measure by how much and correct sb_chip in params.scad.
include <params.scad>
include <ofm_hardware.scad>
fl = 1.5;                          // floor = the wall the aperture goes through
difference() {
    translate([-cv_w/2, -BEAM_Z, 0]) cube([cv_w, BEAM_Z+scv_top, pk_d+fl]);
    translate([pk_u0, pk_v0, fl]) cube([pk_u1-pk_u0, pk_v1-pk_v0, pk_d+eps]);
    translate([0, 0, -eps]) cylinder(d=ap_d, h=fl+2*eps);
    for (s = [-1, 1]) translate([s*cov_scr, 0, -eps]) cylinder(d=m3_clear, h=pk_d+fl+2*eps);
}
