// Cap (print 1, matte black). Lifts straight off the block; its skirt sits
// in the block's square groove so light has to turn two corners to get in.
// Printed upside down (hood top on the bed): every wall is vertical and the
// grip tab lies on the bed - no supports, no overhangs.
include <params.scad>

module cap() {
    union() {
        difference() {
            translate([CX-sk_out, CY-sk_out, BZ-sk_d]) cube([2*sk_out, 2*sk_out, sk_d+hood_h+top_t]);
            translate([CX-sk_in,  CY-sk_in,  BZ-sk_d-eps]) cube([2*sk_in, 2*sk_in, sk_d+hood_h+eps]);
        }
        translate([CX-tab_w/2, CY-sk_out-tab_l, BZ+hood_h]) cube([tab_w, tab_l+eps, top_t]);   // grip tab
    }
}

print_orientation = true;
if (print_orientation) translate([0, 0, BZ+hood_h+top_t]) mirror([0,0,1]) cap(); else cap();
