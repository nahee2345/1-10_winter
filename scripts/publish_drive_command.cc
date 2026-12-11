#include <gz/transport/Node.hh>
#include <gz/msgs/twist.pb.h>
#include <chrono>
#include <thread>
#include <cmath>
#include <iostream>
#include <cstdlib>
int main(int argc,char**argv){
  if(argc!=4)return 2;
  double v=std::stod(argv[1]),w=std::stod(argv[2]),seconds=std::stod(argv[3]);
  if(!std::isfinite(v)||!std::isfinite(w)||!std::isfinite(seconds)||seconds<=0||seconds>240)return 2;
  gz::transport::Node node;
  auto pub=node.Advertise<gz::msgs::Twist>("/hardware/cmd_vel");
  if(!pub)return 3;
  using clock=std::chrono::steady_clock;
  auto until=clock::now()+std::chrono::seconds(5);
  while(!pub.HasConnections()&&clock::now()<until)std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if(!pub.HasConnections()){std::cerr<<"cmd_vel has no subscriber\n";return 4;}
  gz::msgs::Twist msg;msg.mutable_linear()->set_x(v);msg.mutable_angular()->set_z(w);
  auto start=clock::now(),next=start;
  unsigned count=0;
  while(std::chrono::duration<double>(clock::now()-start).count()<seconds){
    if(!pub.Publish(msg))return 5;
    ++count;next+=std::chrono::milliseconds(50);std::this_thread::sleep_until(next);
  }
  std::cout<<"Published "<<count<<" commands\n";
}
