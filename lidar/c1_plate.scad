// Draft only; measure TT-02 attachment points before fabrication.
// Units mm. Origin = C1 center; +X front. Print flat, underside z=0.
// 3 mm plate. M2.5 screw insertion <=4 mm; select length with washers.
// Existing chassis fastening positions are NOT verified.
$fn=64;
thickness=3;
sensor_pitch=43;
sensor_clearance=2.8;
front_hole=3.2;
rear_hole=3.2;
difference(){
  union(){
    translate([-32,-32,0]) cube([64,64,thickness]);
    for (side=[-1,1])
      translate([-26,side==1?31:-60,0]) cube([12,29,thickness]);
  }
  for (x=[-sensor_pitch/2,sensor_pitch/2])
    for (y=[-sensor_pitch/2,sensor_pitch/2])
      translate([x,y,-1]) cylinder(h=thickness+2,d=sensor_clearance);
  for (side=[-1,1]){
    // Supports need matching measured anchor or fabricated adapter.
    translate([25,side*18,-1]) cylinder(h=thickness+2,d=front_hole);
    translate([-20,side*57,-1]) cylinder(h=thickness+2,d=rear_hole);
  }
}
// The nearby front and sensor holes have very little ligament; DO NOT
// fabricate this draft until front support location/fastener fit is revised.
