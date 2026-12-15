// Diagnostic native Gazebo Transport subscriber. No ground-truth input or replay.
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <mutex>
#include <vector>
using Clock=std::chrono::steady_clock;
int main(){
  std::mutex mu;std::condition_variable cv;
  std::vector<std::pair<long long,double>> samples;
  bool invalid=false,done=false;
  auto origin=Clock::now();
  gz::transport::Node node;
  auto cb=[&](const gz::msgs::Image &m){
    std::lock_guard<std::mutex> lock(mu);
    if(done)return;
    if(m.width()!=1920||m.height()!=1200||m.step()<m.width()*3||
       m.data().size()<size_t(m.step())*m.height()||
       gz::msgs::PixelFormatType_Name(m.pixel_format_type())!="RGB_INT8"){
       invalid=true;cv.notify_all();return;
    }
    long long ns=1000000000LL*m.header().stamp().sec()+m.header().stamp().nsec();
    if(!samples.empty()&&ns<=samples.back().first){invalid=true;cv.notify_all();return;}
    samples.emplace_back(ns,std::chrono::duration<double>(Clock::now()-origin).count());
    cv.notify_all();
  };
  if(!node.Subscribe("/camera/sim_ideal",std::function<void(const gz::msgs::Image&)>(cb)))return 3;
  std::unique_lock<std::mutex> lock(mu);
  cv.wait_for(lock,std::chrono::seconds(35),[&]{return !samples.empty()||invalid;});
  if(!samples.empty()&&!invalid)cv.wait_for(lock,std::chrono::seconds(10),[&]{return invalid;});
  done=true;
  std::cout<<"stamp_ns,wall_s\n";
  for(auto &p:samples)std::cout<<p.first<<","<<p.second<<"\n";
  return samples.size()>=2&&!invalid?0:4;
}
