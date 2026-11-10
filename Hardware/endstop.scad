height = 10;
width_rail = 24.2;
width = 60;
depth = 40;
step = (width-width_rail)/2;
$fn=100;

difference() {
union() {
cube([width, 10, height]);

hull() {
translate([(width-45)/2, 0, 0])
cube([45, 10, height]);
translate([15, 0, 0])
cube([30, depth, height]);     
}
}
translate([step, 0, 5])
cube([width_rail, 800, height]);

translate([width/2, 10+17, 0])
cylinder(d=6.2, h=height+1);
}