#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/model.pb.h>
#include <fstream>
#include <mutex>
#include <thread>
#include <chrono>
#include <iomanip>
int main(){
  gz::transport::Node node;
  std::mutex lock;
  std::ofstream pose("results/integration/physical_pose.csv"), joints("results/integration/physical_joints.csv");
  pose<<"sec,nsec,x,y,z,qx,qy,qz,qw\n";
  joints<<"sec,nsec,name,position\n";
  pose<<std::setprecision(16); joints<<std::setprecision(16);
  auto p=[&](const gz::msgs::Pose_V &msg){
    std::lock_guard<std::mutex> g(lock);
    for(const auto &v:msg.pose()) if(v.name()=="tt02_bumperless"){
      auto t=msg.header().stamp(); auto a=v.position(); auto q=v.orientation();
      pose<<t.sec()<<','<<t.nsec()<<','<<a.x()<<','<<a.y()<<','<<a.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';pose.flush();
    }
  };
  auto j=[&](const gz::msgs::Model &msg){
    std::lock_guard<std::mutex> g(lock);
    for(const auto &v:msg.joint()) if(v.name().find("_steer")!=std::string::npos && v.has_axis1()){
      auto t=msg.header().stamp();
      joints<<t.sec()<<','<<t.nsec()<<','<<v.name()<<','<<v.axis1().position()<<'\n';joints.flush();
    }
  };
  if(!node.Subscribe<gz::msgs::Pose_V>("/world/bench/pose/info",p) || !node.Subscribe<gz::msgs::Model>("/evaluation/joints",j)) return 2;
  std::this_thread::sleep_for(std::chrono::seconds(90));
}
