// SPDX-License-Identifier: GPL-3.0-only
// MG996R prototype. mm, X forward, Y left, Z up. All mounting datums
// relative to the horn contact plane. Check the coupon before fabrication.
part = "assembly";
$fn=40;
caseW=20.7; caseL=41.7; offset=10.5;
earPitch=49.5; across=10; flange=14; wall=5;
hipY=95; kneeY=142.4;
module block(lo,hi) { translate(lo) cube(hi-lo); }
// Local output points +Y, long case axis downward.
module bore(x,z,d) {
  translate([x,-60,z]) rotate([-90,0,0]) cylinder(h=130,d=d);
}
module cuts() {
  block([-caseW/2,-60,offset-caseL],[caseW/2,5,offset]);
  for(x=[-across/2,across/2],s=[-1,1])
    bore(x,offset-caseL/2+s*earPitch/2,3.5);
}
module mount() {
  difference(){
    block([-16,-flange-wall,-41],[16,-flange,21]);
    cuts();
  }
}
module horn(length) {
  difference(){
    block([-13,0,-length],[13,wall,13]);
    bore(0,0,8);
    for(z=[-10,10]) bore(0,z,3.3);
  }
}
module carrier() {
  // The A horn faces out along X, H case faces out along Y.
  translate([130,58,0]) rotate([0,0,-90]) horn(25);
  translate([166,hipY,0]) mount();
  block([130,hipY-flange-wall,-25],[151,hipY-flange,13]);
  block([130,69,-25],[135,78,13]);
}
module thigh() {
  horn(65);
  block([-13,0,-65],[13,kneeY-hipY-flange,-59]);
  block([-13,kneeY-hipY-flange-wall,-105],[13,kneeY-hipY-flange,-60]);
  translate([0,kneeY-hipY,-124]) mount();
}
module shin() {
  horn(130);
  translate([0,0,-130]) rotate([-90,0,0]) cylinder(d=26,h=wall);
}
module deck() {
  difference(){
    block([-116,-76,19],[116,76,24]);
    for(x=[-90:30:90],y=[-60:20:60])
      translate([x,y,18]) cylinder(d=4,h=8,$fn=20);
    for(x=[-60,0,60],y=[-30,30])
      block([x-10,y-2,18],[x+10,y+2,26]);
  }
  for(f=[-1,1],s=[-1,1]) scale([f,s,1])
    translate([130,58,0]) rotate([0,0,-90]) mount();
}
module servo() {
  color("DimGray") block([-9.85,-42.9,-30.2],[9.85,-5,10.5]);
  color("Orange") translate([0,-5,0]) rotate([-90,0,0]) cylinder(h=5,d=12);
}
module leg(f,s) {
  scale([f,s,1]) translate([130,58,0]) rotate([0,0,-90]) servo();
  translate([0,s*58,0]) rotate([-5.0112*s,0,0]) translate([0,-s*58,0]) {
    color("Orange") scale([f,s,1]) carrier();
    translate([166*f,hipY*s,0]) scale([1,s,1]) {
      servo();
      rotate([0,29.36034,0]) {
        color("SteelBlue") thigh();
        translate([0,kneeY-hipY,-124]){
          servo();
          rotate([0,-57.24359,0]) color("Orange") shin();
        }
      }
    }
  }
}
if(part=="assembly") {
  deck();
  for(f=[-1,1],s=[-1,1]) leg(f,s);
}
if(part=="deck") deck();
if(part=="coupon") mount();
if(part=="shin") shin();
if(part=="thigh") thigh();
if(part=="carrier") carrier();
if(part=="carrier_mirror") mirror([0,1,0]) carrier();
