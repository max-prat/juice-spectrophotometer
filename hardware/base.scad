// Base plate (print 1, flat). The block sits on a raised pad (top at z=0) so
// the M3 cap heads can be counterbored into the underside and the plate sits flat.
// Breadboard tray (Rev D.1): a 30-row half-size breadboard drops into a low
// walled tray; its own sticky foam (or a strip of double-sided tape) holds it.
// The Arduino Nano 33 BLE Sense Rev2 plugs into the breadboard.
include <params.scad>
include <ofm_hardware.scad>

module base() {
    zt = -pad_h;                                   // top of the plate
    difference() {
        union() {
            translate([0, 0, zt-PT]) cube([PX, PY, PT]);
            translate([blk_x, blk_y, zt]) cube([BX, BY, pad_h]);          // pad under the block
            translate([0, 0, zt]) linear_extrude(lip_h) difference() {    // drip lip
                translate([lip_in[0]-lip_t, lip_in[1]-lip_t])
                    square([lip_in[2]-lip_in[0]+2*lip_t, lip_in[3]-lip_in[1]+2*lip_t]);
                translate([lip_in[0], lip_in[1]])
                    square([lip_in[2]-lip_in[0], lip_in[3]-lip_in[1]]);
            }
            breadboard_tray(zt);
        }
        // M3x10 from below: clearance hole + counterbore for the cap head
        for (x = [scr_off, BX-scr_off], y = [scr_off, BY-scr_off])
            translate([blk_x+x, blk_y+y, zt-PT-eps]) {
                cylinder(d=m3_clear, h=PT+pad_h+2*eps);
                cylinder(d=m3_head_d, h=m3_head_h+eps);
            }
    }
}
module breadboard_tray(zt) {
    il = bb_l + 2*bb_clr; iw = bb_w + 2*bb_clr;
    ty0 = PY/2 - iw/2 - tray_t;
    translate([tray_x0, ty0, zt]) difference() {
        cube([il + 2*tray_t, iw + 2*tray_t, tray_h]);
        translate([tray_t, tray_t, -eps]) cube([il, iw, tray_h + 2*eps]);
        // finger notches in both long walls
        translate([tray_t + il/2 - grip_w/2, -eps, -eps]) cube([grip_w, iw + 2*tray_t + 2*eps, tray_h + 2*eps]);
    }
}
base();
