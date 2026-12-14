// MRider — camera + LiDAR sensor mount (two parts, support-free)
// ===============================================================
// A box frame, open at the front, split into two parts that each print flat
// on their plate with no supports, then screw together with 4 x M4.
//
//   BASE : bottom plate + camera clamp ring (ID 18) + back/side walls
//          + 4 corner pillars. Prints plate-down; every wall is vertical.
//   TOP  : top plate + LiDAR clamp ring (ID 70, H 13). Prints plate-down.
//
//       side view (+X = front ->)
//
//        [ LiDAR ring ]
//    ==================== TOP plate      z = PLATE_T + GAP   <- split here
//    |#                 #     (open front)
//    |#     [ camera ]  #  <- pillars (# = M4 pilot, screw from above)
//    |  back    [ring]
//    ==================== BASE plate     z = 0
//
//   Build (one STL per part, each already sitting on z = 0):
//     openscad -D 'PART="base"' -o sensor_mount_base.stl sensor_mount.scad
//     openscad -D 'PART="top"'  -o sensor_mount_top.stl  sensor_mount.scad
//   PART="assembly" shows both in place (preview only, not for printing).
//
// Assembly: 4 x M4 x 16 down through the top plate into the pillars.
//
// Spec: user request 2026-12-06.
//   Camera: body ~30 mm tall over a ~6 mm boss + ~4 mm knob, ~40 mm overall
//           (photo against a steel rule). Boss + knob (~10 mm) sit inside the
//           10 mm ring, so the body rests on the ring top (z = 13) and its top
//           is at ~z = 43, leaving ~5 mm under the top plate (underside z = 48).
//           Camera is 120 deg wide (docs/order-log.md #17), so the front pillars
//           sit back at PILLAR_FRONT_X, behind the lens, not at the front corners.
//   LiDAR : RPLIDAR A1M8 (order-log #16), base ~70 mm diameter, ~13 mm tall
//           excluding the spinning head.

PART = "assembly";     // "base" | "top" | "assembly"

/* [Plates] */
PLATE_W      = 100.0;  // square side of both plates, mm
PLATE_T      = 3.0;    // plate thickness, mm
GAP          = 45.0;   // clear height between bottom-plate top and top-plate underside, mm
WALL_T       = 3.0;    // back / side wall thickness, mm

/* [Camera ring — on the bottom plate] */
CAM_ID       = 18.0;
CAM_WALL     = 4.0;
CAM_H        = 10.0;
CAM_X        = 25.0;   // ring centre ahead of plate centre (+X = front), mm

/* [LiDAR ring — on the top plate] */
LID_ID       = 78.0;   // measured 2026-12-07
LID_WALL     = 4.0;
LID_H        = 13.0;
LID_X        = 0.0;    // ring centre offset (+X = front), mm
// Cable notch in the LiDAR ring (the cable leaves the base sideways).
LID_SLOT_W   = 12.0;   // notch width, mm (0 = no notch)
LID_SLOT_ANG = 180;    // direction of the notch, deg (180 = toward the back)

/* [Clamp screws] */
// 3.4 = self-tap / M4 tap drill into the printed wall; 4.3 = clearance.
HOLE_TOL     = 0.1;    // printing tolerance added to every screw hole diameter, mm
SCREW_D      = 3.4 + HOLE_TOL;
CAM_SCREW_ANG0 = 0;    // camera screws at 0/90/180/270 (front, left, back, right)
LID_SCREW_ANG0 = 45;   // LiDAR screws at 45/135/225/315 (clear of the cable notch)
ACCESS_D     = 9.0;    // screwdriver holes in the side walls, in line with camera screws

/* [Joint: top plate -> pillars] */
PILLAR       = 10.0;   // square pillar side, mm (outer faces flush with the plate edge)
PILLAR_FRONT_X = -20.0; // x of the front pair of pillars (back pair is at the back corners).
                        // -20 keeps an M4 head + washer (r 4.5) clear of the ID 78 LiDAR ring (r 43).
JOIN_PILOT_D = 3.4 + HOLE_TOL;  // M4 pilot in the pillar
JOIN_PILOT_DEPTH = 15; // mm
JOIN_CLEAR_D = 4.5 + HOLE_TOL;  // M4 clearance in the top plate

/* [Camera cable window in the back wall] */
CABLE_W      = 30.0;   // width (Y), mm
CABLE_H      = 25.0;   // height (Z), mm, measured from the bottom-plate top

$fn = 96;

TOP_Z    = PLATE_T + GAP;              // underside of the top plate (the split plane)
CAM_OD   = CAM_ID + 2*CAM_WALL;
LID_OD   = LID_ID + 2*LID_WALL;
CAM_SZ   = PLATE_T + CAM_H/2;          // camera screw height (base frame)
LID_SZ   = PLATE_T + LID_H/2;          // LiDAR screw height (top-part frame)
PC       = PLATE_W/2 - PILLAR/2;       // pillar centre offset from the plate centre
PILLARS  = [[-PC, -PC], [-PC, PC], [PILLAR_FRONT_X, -PC], [PILLAR_FRONT_X, PC]];

module plate() translate([-PLATE_W/2, -PLATE_W/2, 0]) cube([PLATE_W, PLATE_W, PLATE_T]);

module ring(od, id, h, z0, screw_z, ang0, slot_w = 0, slot_ang = 0) {
    difference() {
        translate([0, 0, z0]) cylinder(d = od, h = h);
        translate([0, 0, z0 - 1]) cylinder(d = id, h = h + 2);
        for (a = [0 : 90 : 270])
            rotate([0, 0, ang0 + a]) translate([0, 0, screw_z])
                rotate([0, 90, 0]) cylinder(d = SCREW_D, h = od, $fn = 32);
        if (slot_w > 0)
            rotate([0, 0, slot_ang]) translate([0, -slot_w/2, z0])
                cube([od, slot_w, h + 1]);
    }
}

// Horizontal hole along Y with a 45-deg pointed top, so it prints without support.
module teardrop_y(d, len) {
    rotate([90, 0, 0]) linear_extrude(height = len, center = true)
        hull() {
            circle(d = d, $fn = 48);
            rotate(45) square(d / 2);   // corner points straight up (+Z after rotate)
        }
}

module base_part() {
    union() {
        difference() {
            union() {
                plate();
                // back wall (-X)
                translate([-PLATE_W/2, -PLATE_W/2, PLATE_T]) cube([WALL_T, PLATE_W, GAP]);
                // side walls (±Y)
                for (s = [-1, 1])
                    translate([-PLATE_W/2, s > 0 ? PLATE_W/2 - WALL_T : -PLATE_W/2, PLATE_T])
                        cube([PLATE_W, WALL_T, GAP]);
                // pillars for the top-plate screws
                for (p = PILLARS)
                    translate([p[0] - PILLAR/2, p[1] - PILLAR/2, PLATE_T])
                        cube([PILLAR, PILLAR, GAP]);
            }
            // screwdriver access through the side walls, in line with the camera ±Y screws
            translate([CAM_X, 0, CAM_SZ]) teardrop_y(ACCESS_D, PLATE_W + 2);
            // camera cable window in the back wall (also gives access to the back screw)
            translate([-PLATE_W/2 - 1, -CABLE_W/2, PLATE_T])
                cube([WALL_T + 2, CABLE_W, CABLE_H]);
            // M4 pilots, from the top face down
            for (p = PILLARS)
                translate([p[0], p[1], TOP_Z - JOIN_PILOT_DEPTH])
                    cylinder(d = JOIN_PILOT_D, h = JOIN_PILOT_DEPTH + 1, $fn = 32);
        }
        // ring added after the cut, so the access holes do not bore out its screw holes
        translate([CAM_X, 0, 0])
            ring(CAM_OD, CAM_ID, CAM_H, PLATE_T, CAM_SZ, CAM_SCREW_ANG0);
    }
}

module top_part() {
    difference() {
        union() {
            plate();
            translate([LID_X, 0, 0])
                ring(LID_OD, LID_ID, LID_H, PLATE_T, LID_SZ, LID_SCREW_ANG0,
                     LID_SLOT_W, LID_SLOT_ANG);
        }
        for (p = PILLARS)
            translate([p[0], p[1], -1]) cylinder(d = JOIN_CLEAR_D, h = PLATE_T + 2, $fn = 32);
    }
}

if (PART == "base") base_part();
else if (PART == "top") top_part();
else { base_part(); translate([0, 0, TOP_Z]) top_part(); }
