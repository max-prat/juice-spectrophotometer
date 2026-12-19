// LED clamp plate (print 1, flat, matte black). Rendered outer face down.
// Fits on the block's -x (LED) face with 2 x M3x10 cap screws into nuts
// trapped in the block. The two ring bosses press each LED's flange into
// its counterbore, so the BORE keeps the LED aligned and the plate only
// stops it moving. The legs come out through the 4.2 mm holes; seal those
// with black silicone or tape after wiring, or room light can reach the
// back of the LED and pass through its epoxy into the bore.
include <params.scad>
include <ofm_hardware.scad>

module led_clamp() {             // modelled with the inner face at z = 0, bosses on z < 0
    difference() {
        union() {
            translate([-cv_w/2, -cv_h/2, 0]) cube([cv_w, cv_h, cv_t]);
            for (s = [-1, 1]) translate([s*led_dy, 0, -lc_boss_h]) cylinder(d=lc_boss_od, h=lc_boss_h+eps);
        }
        for (s = [-1, 1]) {
            translate([s*cov_scr, 0, -eps]) cylinder(d=m3_clear, h=cv_t+2*eps);
            translate([s*led_dy, 0, -lc_boss_h-eps]) cylinder(d=lc_leg_d, h=lc_boss_h+cv_t+2*eps);
        }
    }
}

print_orientation = true;
if (print_orientation) translate([0, 0, cv_t]) rotate([0,180,0]) led_clamp(); else led_clamp();
