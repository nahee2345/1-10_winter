#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
#include <chrono>
#include <thread>
#include <iostream>
int main(){
  gz::transport::Node node;
  auto pub=node.Advertise<gz::msgs::Double>("/hardware/test_duty");
  if(!pub)return 2;
  using C=std::chrono::steady_clock;
  auto deadline=C::now()+std::chrono::seconds(5);
  while(!pub.HasConnections()&&C::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if(!pub.HasConnections())return 3;
  for(int i=0;i<160;++i){
    gz::msgs::Double msg;msg.set_data(.35);
    if(!pub.Publish(msg))return 4;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  for(int i=0;i<20;++i){
    gz::msgs::Double msg;msg.set_data(0.);
    if(!pub.Publish(msg))return 5;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::cout<<"Direct duty .35 for 8 seconds; zero for 1 second\n";
}
