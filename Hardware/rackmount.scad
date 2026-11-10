h=22-9;
d1=11-0.5;
d2=7-0.2;
$fn=100;

difference() {
union() {
cylinder(h=1, d = d1);
cylinder(h=h+1, d=d2);
}
cylinder(h=h+1, d=3.2);
}