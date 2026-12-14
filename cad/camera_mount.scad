// MRider — camera mount (base plate + clamp ring)
// ================================================
// A square base plate with a short ring standing on it. The camera's round
// boss (the cylindrical stub on the camera body, ~18 mm) drops into the ring
// and is clamped by four radial M4 screws at the ring's mid-height.
//
//   Build:  openscad -o camera_mount.stl camera_mount.scad
//
// Spec: user request 2026-12-06 (plate 100 x 100 x 3, ring ID 18 / H 10 / wall 3,
//       four M4 holes at mid-height, 90 deg apart).

/* [Ring] */
RING_ID      = 18.0;   // inner diameter = camera boss diameter, mm
RING_WALL    = 4.0;    // ring wall thickness, mm
RING_H       = 10.0;   // ring height ABOVE the plate, mm

/* [Base plate] */
PLATE_W      = 100.0;  // square side, mm
PLATE_T      = 3.0;    // thickness, mm

/* [Radial screws] */
// M4 hole diameter. 3.4 = self-tap / M4 tap drill into the printed wall.
// Use 4.3 for a clearance hole (then the screw needs a nut or a threaded insert).
HOLE_TOL     = 0.1;    // printing tolerance added to the screw hole diameter, mm
SCREW_D      = 3.4 + HOLE_TOL;
SCREW_N      = 4;      // number of holes, evenly spaced

$fn = 96;

RING_OD = RING_ID + 2*RING_WALL;
SCREW_Z = PLATE_T + RING_H/2;        // mid-height of the ring

difference() {
    union() {
        // base plate, centred on the origin
        translate([-PLATE_W/2, -PLATE_W/2, 0])
            cube([PLATE_W, PLATE_W, PLATE_T]);
        // ring on top of the plate
        cylinder(d = RING_OD, h = PLATE_T + RING_H);
    }
    // bore: blind, stops at the plate's top face (the boss sits on the plate)
    translate([0, 0, PLATE_T])
        cylinder(d = RING_ID, h = RING_H + 1);
    // radial M4 holes through the ring wall
    for (i = [0 : SCREW_N - 1])
        rotate([0, 0, i * 360 / SCREW_N])
            translate([0, 0, SCREW_Z])
                rotate([0, 90, 0])
                    cylinder(d = SCREW_D, h = RING_OD, $fn = 32);
}
