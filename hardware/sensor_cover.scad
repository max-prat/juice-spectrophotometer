// Sensor cover with locating pegs (print 2, flat, matte black). Rendered outer face down.
// Two pegs pass through the sensor board's 2.5 mm mounting holes and place the board
// so its sensor window sits on the block's 3 mm aperture; shoulders round the pegs press
// the board against its tallest front part (the Qwiic socket). Held on the block by
// 2 x M3x10 cap screws into the nuts trapped in the block. The same cover fits both the
// transmission (+x) and scatter (+y) faces. Wires leave through the 15.3 mm outlet at the
// bottom edge; pack it with black foam or tape after wiring.
include <params.scad>
include <ofm_hardware.scad>

module sensor_cover() {            // inner face at z = 0, pegs on z < 0
    difference() {
        union() {
            translate([-cv_w/2, -BEAM_Z, 0]) cube([cv_w, BEAM_Z+scv_top, cv_t]);
            for (h = sb_holes) let (q = b2uv(h)) translate([q[0], q[1], 0]) {
                translate([0, 0, -pk_sh]) cylinder(d=4, h=pk_sh+eps);                          // shoulder
                translate([0, 0, -pk_sh-sb_t-0.2]) cylinder(d=peg_d, h=sb_t+0.2+eps);         // peg
                translate([0, 0, -pk_sh-sb_t-0.2-peg_tip]) cylinder(d1=peg_d-0.8, d2=peg_d, h=peg_tip+eps);  // tapered tip
            }
        }
        for (s = [-1, 1]) translate([s*cov_scr, 0, -eps]) cylinder(d=m3_clear, h=cv_t+2*eps);
        // wire outlet: from the header pads down to the bottom edge
        let (hq = b2uv([sb_w/2, 1.6]))
            translate([hq[0]-wire_w/2, -BEAM_Z-eps, -eps]) cube([wire_w, hq[1]+3+BEAM_Z+eps, cv_w]);
    }
}

print_orientation = true;
if (print_orientation) translate([0, 0, cv_t]) rotate([0,180,0]) sensor_cover(); else sensor_cover();
