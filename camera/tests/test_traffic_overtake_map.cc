#include "traffic_build/traffic_overtake.hh"
#include <iostream>
#include <iomanip>
using namespace tt02;
std::vector<double> mocked_scan(const std::vector<Target>& cars,size_t i){
 auto a=cars[i].route.at(cars[i].s);auto ox=a.x+.39*std::cos(a.yaw),oy=a.y+.39*std::sin(a.yaw);
 std::vector<double> r(500,std::numeric_limits<double>::infinity());
 for(size_t j=0;j<cars.size();++j)if(j!=i){
   auto b=cars[j].route.at(cars[j].s);double co=std::cos(b.yaw),si=std::sin(b.yaw);
   double dx=ox-b.x,dy=oy-b.y,x=co*dx+si*dy-.1285,y=-si*dx+co*dy;
   if(std::hypot(dx,dy)>6.)continue;
   for(int k=0;k<500;k++){
     double h=a.yaw-1.5707963267948966+k*3.141592653589793/499.,u=std::cos(h-b.yaw),v=std::sin(h-b.yaw);
     double near=0.,far=12.;bool hit=true;
     for(auto z:std::array<std::array<double,3>,2>{{{x,u,.25},{y,v,.125}}}){
       if(std::abs(z[1])<1e-9){if(std::abs(z[0])>z[2])hit=false;continue;}
       double l=(-z[2]-z[0])/z[1],m=(z[2]-z[0])/z[1];if(l>m)std::swap(l,m);
       near=std::max(near,l);far=std::min(far,m);
     }
     if(hit&&near<=far&&near>=.05)r[k]=std::min(r[k],near);
   }
 }
 return r;
}
int main(int argc,char**argv){
 if(argc<7||(argc-4)%3!=0){std::cerr<<"usage: bench right.csv mid.csv left.csv [route.csv offset speed_mps]...\n";return 2;}
 std::vector<Route> lanes;
 for(int i=1;i<=3;i++)lanes.push_back(Route::read(argv[i]));
 std::vector<Target> initial;std::vector<double> nominal;
 for(int i=4;i<argc;i+=3){double s=std::stod(argv[i+1]),v=std::stod(argv[i+2]);initial.push_back({std::to_string(i),Route::read(argv[i]),s,s,v});nominal.push_back(v);}
 double baseline=0.;
 for(bool enabled:{false,true}){
   auto cars=initial;FleetOvertake p(lanes,cars);
   std::vector<double> actual(cars.size()),command(cars.size()),gap(cars.size()),cap(cars.size()),dist(cars.size());
   for(int step=0;step<15000;step++){
     double now=step*.01;
     if(step%10==0){
       for(size_t i=0;i<cars.size();i++){
         auto scan=mocked_scan(cars,i);gap[i]=scan_gap(cars[i],scan,-1.5707963267948966,3.141592653589793/499.);
         if(enabled&&now>2.&&p.try_change(cars,i,now,nominal[i],gap[i],follow_cap(nominal[i],gap[i],0.,true),true,actual,{}))
           gap[i]=scan_gap(cars[i],scan,-1.5707963267948966,3.141592653589793/499.);
       }
     }
     for(size_t i=0;i<cars.size();i++){
       cap[i]=follow_cap(nominal[i],gap[i],(step%10)*.01,true);
       command[i]=std::min(cap[i],command[i]+.012);cars[i].speed=command[i];
     }
     auto ds=advance_fleet(cars,.01);
     for(size_t i=0;i<cars.size();i++){cars[i].s=Route::wrap(cars[i].s+ds[i],cars[i].route.length());actual[i]=ds[i]/.01;dist[i]+=ds[i];if(enabled)p.finish(cars,i,now);}
   }
   int changes=0,returns=0,passes=0;double sum=0;
   for(size_t i=0;i<cars.size();i++){sum+=dist[i];changes+=p.state(i).changes;returns+=p.state(i).returns;passes+=p.state(i).passes;}
   std::cout<<(enabled?"overtake":"follow-only")<<" total distance "<<sum<<" m changes "<<changes<<" returns "<<returns<<" verified station passes "<<passes<<"\n";
   if(!enabled)baseline=sum;
   if(enabled&&(changes==0||passes==0||sum<=baseline))return 1;
 }
}
