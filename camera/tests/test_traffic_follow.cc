#include "traffic_build/traffic_follow.hh"
#include <cassert>
#include <iostream>
using namespace tt02;
int main(){
 Route r; r.p={{0,0,0,0},{100,100,0,100}}; Target t{"test",r,0,5,2.};
 std::vector<double> scan(500,std::numeric_limits<double>::infinity());
 const double step=3.141592653589793/499.,a=-3.141592653589793/2;
 assert(std::isinf(scan_gap(t,scan,a,step)));
 scan[249]=.40;
 double gap=scan_gap(t,scan,a,step);assert(gap>.1&&gap<.40);
 assert(follow_cap(2.,gap,.1,true)==0.);
 scan[249]=std::numeric_limits<double>::infinity();
 // A side return on a parallel lane is not a same-guide obstacle.
 scan[499]=.45;assert(std::isinf(scan_gap(t,scan,a,step)));
 assert(follow_cap(2.,4.,.1,true)==2.);
 assert(follow_cap(2.,4.,.4,true)==0.);
 assert(follow_cap(2.,4.,.1,false)==0.);
 assert(follow_cap(2.,1.,.1,true)<2.);
 std::vector<Target> cars;
 for(int i=0;i<10;++i)cars.push_back({"car",r,5.+i*2,5.+i*2,(i+1)/3.6});
 auto ds=advance_fleet(cars,.01);assert(ds.size()==10);
 for(int i=0;i<10;++i)assert(std::abs(ds[i]-cars[i].speed*.01)<1e-9);
 cars[1].s=cars[0].s+.54;cars[0].speed=3.;cars[1].speed=0.;
 ds=advance_fleet(cars,.01);assert(ds[0]==0.);
 std::cout<<"traffic guard tests PASS\n";
}
