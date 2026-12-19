// Assembled preview only - do not print. Set cap_lift to lift the cap off.
include <params.scad>
include <ofm_hardware.scad>
use <block.scad>
use <cap.scad>
use <led_clamp.scad>
use <sensor_cover.scad>
use <base.scad>
cap_lift = 0;
color("#777") base();
translate([blk_x, blk_y, 0]) {
    color("#333") block();
    color("#222") translate([0, 0, cap_lift]) cap();
    color("#444") translate([BX, CY, BEAM_Z]) rotate([90,0,90])  sensor_cover();
    color("#444") translate([CX, BY, BEAM_Z]) rotate([90,0,180]) sensor_cover();
    color("#555") translate([0, CY, BEAM_Z])  rotate([90,0,-90]) led_clamp();
}
