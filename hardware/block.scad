// Optical block (print 1, upright as modelled, matte black).
// All horizontal round holes are teardrops (point up) - no supports needed.
// 10 trapped M3 nuts: 4 base screws, 4 sensor-cover screws, 2 LED-clamp screws.
// Top face: a square groove round the cuvette port takes the cap's skirt.
include <params.scad>
include <ofm_hardware.scad>

module block_body() cube([BX, BY, BZ]);

module block() {
    difference() {
        block_body();
        // cuvette well
        translate([CX-well_w/2, CY-well_w/2, well_floor]) cube([well_w, well_w, BZ]);
        // LED bores from the -x face, with counterbore for the LED flange
        // (teardrop: point up, so the bore roof prints without support)
        for (s = [-1, 1]) translate([-eps, CY+s*led_dy, BEAM_Z]) {
            teardrop_x(led_d, slot_x0+2*eps);
            teardrop_x(led_cb_d, led_cb);
        }
        // diffuser slot, open to the top (under the cap)
        translate([slot_x0, CY-slot_hw, BEAM_Z-slot_hw]) cube([slot_t, 2*slot_hw, BZ]);
        // window diffuser -> well
        translate([slot_x0+slot_t-eps, CY-win_w/2, BEAM_Z-win_h/2])
            cube([CX-well_w/2-(slot_x0+slot_t)+2*eps, win_w, win_h]);
        // transmission aperture (+x) and pocket
        translate([CX, CY, BEAM_Z]) teardrop_x(ap_d, BX);
        translate([BX-pk_d, CY+pk_u0, BEAM_Z+pk_v0]) cube([pk_d+eps, pk_u1-pk_u0, pk_v1-pk_v0]);   // board placed so the chip is on the aperture
        // 90 deg scatter aperture (+y) and pocket
        translate([CX, CY, BEAM_Z]) teardrop_y(ap_d, BY);
        translate([CX-pk_u1, BY-pk_d, BEAM_Z+pk_v0]) cube([pk_u1-pk_u0, pk_d+eps, pk_v1-pk_v0]);
        // square groove for the cap skirt (light labyrinth)
        groove();
        // BASE SCREWS: M3x10 from under the base; nut slides in from the -x / +x face
        for (y = [scr_off, BY-scr_off]) {
            translate([scr_off,    y, 0]) m3_nut_trap(scr_off+eps, 180);
            translate([BX-scr_off, y, 0]) m3_nut_trap(scr_off+eps, 0);
        }
        // COVER SCREWS: M3x10 through the cover; nut slides up a slit from the
        // block's underside (closed off by the base pad once assembled)
        for (s = [-1, 1]) {
            translate([BX, CY+s*cov_scr, BEAM_Z]) rotate([0,-90,0]) m3_nut_trap(BEAM_Z+eps, 180, tear=0);
            translate([CX+s*cov_scr, BY, BEAM_Z]) rotate([90,0,0])  m3_nut_trap(BEAM_Z+eps, -90, tear=90);
        }
        // LED CLAMP SCREWS on the -x face, same trap as the covers
        for (s = [-1, 1])
            translate([0, CY+s*cov_scr, BEAM_Z]) rotate([0,90,0]) m3_nut_trap(BEAM_Z+eps, 0, tear=180);
    }
}

// Cap-skirt groove: a square ring, straight vertical walls.
module groove() translate([0, 0, BZ-grv_d]) linear_extrude(grv_d+eps) difference() {
    translate([CX-grv_out, CY-grv_out]) square(2*grv_out);
    translate([CX-grv_in,  CY-grv_in])  square(2*grv_in);
}

block();
