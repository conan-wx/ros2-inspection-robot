// mm; x forward, y left, positive z above floor. Configure using -D 'part="deck"'.
part="assembly"; $fn=72;
track=300; wheel_radius=65; deck=[340,240,4]; lidar_z=190;
post=50; deck_z=94; tray_z=146; // tray top = 149; optics target 190, adjust to module
module rounded(w,d,r){offset(r=r) square([w-2*r,d-2*r],center=true);}
module slot(len,width){hull() for(x=[-(len-width)/2,(len-width)/2])translate([x,0])circle(d=width);}
module deck2(){
 difference(){rounded(deck[0],deck[1],24);
 for(x=[-post,post],y=[-post,post])translate([x,y])circle(d=3.4);
 for(x=[-12.7,12.7],y=[-104,-85,85,104])translate([x,y])rotate(90)slot(15,3.8);
 for(x=[-142.5,-117.5],y=[-12.5,12.5])translate([x,y])circle(d=4.4);
 for(x=[-86,84,112],y=[-66,66])translate([x,y])slot(21,4.4);
 }}
module tray2(){difference(){rounded(118,118,8);
 for(x=[-post,post],y=[-post,post]) translate([x,y])circle(d=3.4);
 // Central opening for cables. Transfer sensor-foot holes to this removable tray after measuring the scanner.
 translate([0,0])slot(25,12);
 }}
module wheel2(){difference(){circle(r=63);circle(d=7);for(a=[0:60:300]) rotate(a)translate([9.5,0])circle(d=3.4);
 for(a=[0:60:300])rotate(a)translate([40,0])circle(d=18);}}
module wheel(){color("dimgray") difference(){cylinder(r=wheel_radius,h=18,center=true);cylinder(r=62.8,h=19,center=true);}
 color("silver")translate([0,0,-4])linear_extrude(8)wheel2();}
module casterplate(){difference(){rounded(50,50,5);for(x=[-12.5,12.5],y=[-12.5,12.5]) translate([x,y])circle(d=4.4);}}
module assembled(){
 color("slategray")translate([0,0,deck_z])linear_extrude(deck[2])deck2();
 for(side=[-1,1]){
 translate([0,side*track/2,wheel_radius]) rotate([90,0,0]) wheel();
 color("gray")translate([0,side*90,65]) rotate([90,0,0])cylinder(d=37,h=68,center=true);}
 for(x=[-post,post],y=[-post,post]) color("gray")translate([x,y,97.9]) cylinder(d=6,h=48.2);
 color("lightgray")translate([0,0,tray_z])linear_extrude(3)tray2();
 color("dimgray")translate([0,0,152])cylinder(d=75,h=38.5);
 color("orange")translate([0,0,lidar_z])cylinder(d=76,h=1);
 color("gray")translate([-130,0,78])linear_extrude(3)casterplate();
 // Caster assembly shown as an envelope. A spacer sets the measured installed height.
 color("slategray")translate([-130,0,18])sphere(r=18);
}
assert(sqrt(pow(deck[0]/2,2)+pow(deck[1]/2,2))<240);
assert(sqrt(pow(track/2+9,2)+pow(wheel_radius,2))<240);
if(part=="assembly")assembled();else if(part=="deck")linear_extrude(4)deck2();
else if(part=="tray")linear_extrude(3)tray2();else if(part=="wheel")linear_extrude(8)wheel2();
else if(part=="caster")linear_extrude(3)casterplate();
else if(part=="deck2d")deck2();else if(part=="tray2d")tray2();else if(part=="wheel2d")wheel2();else if(part=="caster2d")casterplate();
