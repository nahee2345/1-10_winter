// Read-only native Gazebo scan listener, best-effort UDP to localhost.
#include <gz/transport/Node.hh>
#include <gz/msgs/laserscan.pb.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cmath>
#include <sstream>
#include <functional>
#include <iostream>
int main(){
  int fd=socket(AF_INET,SOCK_DGRAM,0);if(fd<0)return 2;
  sockaddr_in dst{};dst.sin_family=AF_INET;dst.sin_port=htons(8766);
  inet_pton(AF_INET,"127.0.0.1",&dst.sin_addr);
  gz::transport::Node node;
  std::function<void(const gz::msgs::LaserScan&)> cb=[&](const auto &s){
    if(!s.has_header()||!s.header().has_stamp()||s.count()!=s.ranges_size()||s.vertical_count()!=1||s.count()>2048)return;
    std::ostringstream o;o.precision(7);o<<"{\"kind\":\"lidar\",\"stamp_s\":"<<std::fixed<<s.header().stamp().sec()+s.header().stamp().nsec()*1e-9<<",\"points\":[";
    bool first=true;
    for(int i=0;i<s.ranges_size();++i){
      const double r=s.ranges(i),a=s.angle_min()+i*s.angle_step();
      if(!std::isfinite(r)||!std::isfinite(a)||r<.05||r>12.)continue;
      if(!first)o<<',';first=false;o<<'['<<.225+r*std::cos(a)<<','<<r*std::sin(a)<<']';
    }
    o<<"],\"samples\":"<<s.count()<<'}';auto b=o.str();
    if(b.size()<60000)sendto(fd,b.data(),b.size(),MSG_DONTWAIT,reinterpret_cast<sockaddr*>(&dst),sizeof(dst));
  };
  if(!node.Subscribe("/lidar/c1/scan",cb)){std::cerr<<"scan subscribe failed\n";return 3;}
  gz::transport::waitForShutdown();node.Unsubscribe("/lidar/c1/scan");close(fd);
}
