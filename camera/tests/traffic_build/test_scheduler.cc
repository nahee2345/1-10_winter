#include "traffic_scheduler.hh"
#include <iostream>
#include <cassert>
int main(int argc,char**argv){
 if(argc!=4)return 2;
 std::vector<tt02::Target> t;
 for(int i=0;i<3;++i){double s=std::array<double,3>{6.,35.,65.}[i];t.push_back({std::to_string(i),tt02::Route::read(argv[i+1]),s,s,(3.+2*i)/3.6});}
 std::array<double,3> distance{},zero{},maxZero{};
 for(int n=0;n<60000;++n){
   auto ds=tt02::advance_traffic(t,.01);
   for(int i=0;i<3;++i){t[i].s=tt02::Route::wrap(t[i].s+ds[i],t[i].route.length());distance[i]+=ds[i];zero[i]=ds[i]<1e-7?zero[i]+.01:0.;maxZero[i]=std::max(maxZero[i],zero[i]);}
   for(int i=0;i<3;++i)for(int j=i+1;j<3;++j)assert(!tt02::overlap(t[i].route.at(t[i].s),t[j].route.at(t[j].s),0.));
 }
 for(int i=0;i<3;++i){std::cout<<i<<" distance "<<distance[i]<<" max_stop_s "<<maxZero[i]<<'\n';assert(distance[i]>3*t[i].route.length());assert(maxZero[i]<15.);}
}
