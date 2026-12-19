// =====================================================================
//  Juice spectrophotometer - Rev E (1 Dec 2026) - shared dimensions (mm)
//  Included by every part file. Licence: CERN-OHL-S-2.0
//  Print (OpenFlexure settings): PLA (matte black for block, cap, covers,
//  LED clamp), 0.2 mm layers, 0.4 mm nozzle, NO supports, brim recommended.
// =====================================================================
eps = 0.01;  $fn = 64;

// ---- optical block ----
BX = 60; BY = 60; BZ = 36;
CX = BX/2; CY = BY/2;
well_w = 12.9; well_floor = 4; beam_h = 15;
BEAM_Z = well_floor + beam_h;                 // 19
led_d = 5.2; led_cb_d = 6.2; led_cb = 2; led_dy = 4;
slot_x0 = 19.5; slot_t = 1.5; slot_hw = 9;    // diffuser slot
win_w = 10; win_h = 6;
ap_d = 3;                                     // sensor apertures
pk_d = 6;                                     // sensor pocket depth (outline set by the board, below)
grv_in = 12.5; grv_out = 15.5; grv_d = 6;     // groove for the cap skirt (light labyrinth)
scr_off = 6;                                  // base screws from the block corners
cov_scr = 15.5;                               // cover / LED-clamp screws either side of centre

// ---- cap (Rev E: replaces the hinged lid) ----
// A plain cap lifted straight off: its skirt drops into the square groove
// round the cuvette port (a light labyrinth). No hinge, no magnets.
sk_in = grv_in + 0.3; sk_out = grv_out - 0.3; sk_d = 5;   // skirt/hood wall 2.4 mm, 0.3 mm clearance each side
hood_h = 15; top_t = 3;                                   // hood clears the cuvette (13 mm proud of the block)
tab_w = 8; tab_l = 6;                                     // grip tab on the front edge

// ---- LED clamp plate (Rev D) ----
led_flange_t = 1.0;                           // 5 mm LED flange thickness: measure yours
lc_boss_h = led_cb - led_flange_t + 0.1;      // ring boss presses the flange home, 0.1 mm preload
lc_boss_od = 5.8; lc_leg_d = 4.2;

// ---- sensor cover ----
cv_w = 38; cv_h = 26; cv_t = 3; notch_w = 10; notch_d = 1.6;   // (cv_h, notch_w: LED clamp plate)

// ---- sensor board (Pimoroni AS7343 breakout PIM707) and pegged cover (Rev D.2) ----
// Board coordinates: seen from the sensor (component) side, header pads along
// the bottom edge, origin at the bottom-left corner.
sb_w = 19; sb_h = 19.5;                       // measured
sb_hole_d = 2.5; sb_gap_side = 1.29; sb_gap_top = 1.09;   // measured: hole edge to board edge
sb_chip = [sb_w/2, sb_h - 2.39];              // sensor window (photodiode): midway between the holes, 2.39 mm
                                              // from the top edge (measured). Check with sensor_alignment_gauge.stl
sb_t = 1.6;                                   // board thickness
sb_conn_h = 3.0;                              // tallest part on the sensor side (the Qwiic socket)
sb_clr = 0.3;                                 // pocket clearance round the board
peg_d = 2.3; peg_tip = 1.0;                   // pegs for the 2.5 mm holes
sb_holes = [[sb_gap_side + sb_hole_d/2, sb_h - sb_gap_top - sb_hole_d/2],
            [sb_w - sb_gap_side - sb_hole_d/2, sb_h - sb_gap_top - sb_hole_d/2]];
// board -> face coordinates (u, v), centred on the aperture, as seen from outside the block
function b2uv(p) = [sb_chip[0] - p[0], p[1] - sb_chip[1]];
pk_u0 = -(sb_w - sb_chip[0]) - sb_clr;  pk_u1 = sb_chip[0] + sb_clr;      // pocket outline: the board,
pk_v0 = -sb_chip[1] - sb_clr;           pk_v1 = sb_h - sb_chip[1] + sb_clr; // placed so the chip is on the aperture
pk_sh = pk_d - sb_conn_h - sb_t;              // peg shoulder: presses the board onto its tallest front part
scv_top = 5;                                  // cover reaches 5 mm above the beam axis (bottom edge at the block bottom)
wire_w = 15.3;                                // wire outlet width

// ---- base ----
PX = 172; PY = 80; PT = 3; pad_h = 3;         // plate + raised pad under the block
blk_x = 10; blk_y = 10;
lip_in = [4, 4, 76, 76]; lip_t = 2; lip_h = 5;
// breadboard tray (Rev D.1, replaces the Raspberry Pi posts)
// 30-row / 400-point half-size breadboard. Common size 82.6 x 55 mm; some
// interlocking types are 82 x 62 mm: MEASURE YOURS and set bb_l / bb_w.
bb_l = 82.6; bb_w = 55;           // breadboard length (x) and width (y)
bb_clr = 0.75;                    // clearance each side
tray_t = 2; tray_h = 4;           // tray wall thickness and height
tray_x0 = 81;                     // outer -x edge of the tray (drip lip ends at x = 78)
grip_w = 20;                      // finger notches in the long walls, to lift the board out
