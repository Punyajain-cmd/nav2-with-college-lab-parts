// Navigation under Partial Proprioception — printable chassis.
// Units: millimetres. Frame: REP-103, origin at base_link, +X forward, +Y left, +Z up.
// Numbers match src/uno_nav2_description/urdf/uno_bot.urdf.xacro (measured wheel and track).
// This is a fabrication model, not the Gazebo collision model. Simulation keeps the URDF primitives
// (sphere wheels) on purpose: a cylinder in gz contacts on the inner edge and shortens the track.
//
//   openscad -o stl/base_plate.stl -D 'part="base"' uno_bot.scad
//   openscad -o stl/sonar_plate.stl -D 'part="sonar"' uno_bot.scad
//   openscad -o stl/encoder_disc_20.stl -D 'part="disc"' uno_bot.scad
//   openscad -o stl/wheel_reference.stl -D 'part="wheel"' uno_bot.scad
//
// STL already exported by cad/export_stl.py is in stl/ (same dimensions, no OpenSCAD required).

part = "assembly"; // base | sonar | disc | wheel | assembly

wheel_d = 73;          // measured
wheel_r = wheel_d / 2;
wheel_w = 26;
track = 112.5;         // measured centre to centre
base_l = 200;
base_w = 150;
plate_t = 4;
axle_x = 30;
caster_x = -70;
sonar_x = 100;

module disc_20() {
  difference() {
    cylinder(h = 1.6, r = 16, center = true, $fn = 64);
    cylinder(h = 4, r = 2.2, center = true, $fn = 24);
    for (i = [0:19])
      rotate([0, 0, i * 18])
        translate([10, 0, 0])
          cube([8, 1.4, 4], center = true);
  }
}

module base_plate() {
  difference() {
    cube([base_l, base_w, plate_t], center = true);
    // motor-can clearance, left and right, at the axle station
    for (s = [-1, 1])
      translate([axle_x, s * track / 2, 0])
        cube([38, 22, plate_t + 2], center = true);
    // caster clearance
    translate([caster_x, 0, 0]) cylinder(h = plate_t + 2, r = 8, center = true, $fn = 32);
    // corner screws
    for (x = [-base_l / 2 + 8, base_l / 2 - 8])
      for (y = [-base_w / 2 + 8, base_w / 2 - 8])
        translate([x, y, 0]) cylinder(h = plate_t + 2, r = 1.6, center = true, $fn = 16);
  }
}

module sonar_plate() {
  difference() {
    cube([3, 46, 22], center = true);
    for (y = [-13, 13])
      translate([0, y, 2]) rotate([0, 90, 0]) cylinder(h = 8, r = 8.2, center = true, $fn = 32);
  }
}

module wheel_ref() {
  rotate([90, 0, 0]) difference() {
    cylinder(h = wheel_w, r = wheel_r, center = true, $fn = 64);
    cylinder(h = wheel_w + 2, r = 3, center = true, $fn = 24);
  }
}

if (part == "base") base_plate();
else if (part == "sonar") sonar_plate();
else if (part == "disc") disc_20();
else if (part == "wheel") wheel_ref();
else {
  translate([0, 0, wheel_r]) base_plate();
  translate([sonar_x, 0, wheel_r + 16]) sonar_plate();
  for (s = [-1, 1])
    translate([axle_x, s * (track / 2 + wheel_w / 2 + 1), wheel_r]) wheel_ref();
  translate([caster_x, 0, 12]) sphere(r = 12, $fn = 32);
}
