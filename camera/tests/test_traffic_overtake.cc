#include "traffic_build/traffic_overtake.hh"
#include <cassert>
#include <iostream>
using namespace tt02;
Route straight(double y){
 Route r;
 for(int i=0;i<=1000;i++)r.p.push_back({i*.1,i*.1,y,i*.1});
 return r;
}
int main(){
 auto r=straight(0),mid=straight(.45),left=straight(.90);
 std::vector<Route> lanes{r,mid,left};
 std::vector<Target> cars{{"fast",r,5.,5.,2.2},{"slow",r,8.,8.,.3}};
 std::vector<double> actual{1.8,.3};
 FleetOvertake p(lanes,cars);
 assert(!p.try_change(cars,0,2.,2.2,2.6,1.8,false,actual,{}));
 assert(!p.try_change(cars,0,2.,2.2,.3,0.,true,actual,{}));
 ExternalCar ego{{5.1,.45,0.,0.},0.,0.};
 assert(!p.try_change(cars,0,2.,2.2,2.6,1.8,true,actual,ego));
 assert(p.try_change(cars,0,2.,2.2,2.6,1.8,true,actual,{}));
 assert(p.active(0));auto begin=cars[0].route.at(cars[0].s);
 assert(std::abs(begin.y)<.001);
 p.finish(cars,0,2.);assert(p.active(0));
 double minGap=10.;
 for(int i=0;i<100;i++){
   cars[0].speed=1.8;cars[1].speed=.3;
   auto ds=advance_fleet(cars,.01);
   for(int j=0;j<2;j++)cars[j].s=Route::wrap(cars[j].s+ds[j],cars[j].route.length());
   p.finish(cars,0,2.+i*.01);
   auto a=cars[0].route.at(cars[0].s),b=cars[1].route.at(cars[1].s);
   assert(!overlap(a,b));
   minGap=std::min(minGap,std::hypot(a.x-b.x,a.y-b.y));
 }
 assert(!p.active(0));assert(p.state(0).lane==1&&p.state(0).changes==1);
 // Return cannot be started into the slow vehicle ahead.
 assert(!p.try_change(cars,0,6.,2.2,12.,2.2,true,actual,{}));
 cars[0].s=arc_at_center(cars[0].route,11.);
 p.finish(cars,0,6.5);assert(p.state(0).passes==1);
 assert(p.try_change(cars,0,7.,2.2,12.,2.2,true,actual,{}));
 cars[0].s=arc_at_center(cars[0].route,12.7);
 p.finish(cars,0,8.);assert(p.state(0).returns==1&&p.state(0).lane==0);
 // Reject a coincident slot and a target lane with a fast vehicle behind.
 assert(!straight_adjacent(r,r,5.));
 cars={{"fast",r,5.,5.,2.2},{"slow",r,8.,8.,.3},{"rear",mid,3.5,3.5,3.}};
 actual={1.,.3,3.};FleetOvertake q(lanes,cars);
 assert(!q.try_change(cars,0,3.,2.2,2.6,1.5,true,actual,{}));
 std::cout<<"overtake, return, blind rear, coincident lane, stale scan, swept collision tests PASS\n";
}
