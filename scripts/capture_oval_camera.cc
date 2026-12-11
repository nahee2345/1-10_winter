#include <algorithm>
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
int main(){
  gz::transport::Node n;std::atomic<bool> saved{false};
  if(!n.Subscribe<gz::msgs::Image>("/hardware/camera/image",[&](const gz::msgs::Image &m){
    if(saved||m.width()!=640||m.height()!=360||m.step()!=1920||m.data().size()!=691200||m.pixel_format_type()!=gz::msgs::PixelFormatType::RGB_INT8)return;
    unsigned dark=0,white=0,yellow=0;
    for(size_t i=0;i<m.data().size();i+=3){
      unsigned r=(unsigned char)m.data()[i],g=(unsigned char)m.data()[i+1],b=(unsigned char)m.data()[i+2];
      if(r<60&&g<60&&b<60)++dark;
      if(r>130&&g>130&&b>130&&std::max(r,std::max(g,b))-std::min(r,std::min(g,b))<35)++white;
      if(r>110&&g>90&&b+45<g&&b+45<r)++yellow;
    }
    if(dark<1000||white<50||yellow<20)return;
    std::ofstream f("results/track_level1/camera_actual.ppm",std::ios::binary);
    f<<"P6\n640 360\n255\n";f.write(m.data().data(),m.data().size());f.close();
    if(f){std::cout<<"Actual camera RGB: dark="<<dark<<" white="<<white<<" yellow="<<yellow<<std::endl;saved=true;}
  }))return 2;
  for(int i=0;i<600&&!saved;++i)std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if(!saved)std::cerr<<"No valid color-marked camera frame; check texture and visibility."<<std::endl;
  return saved?0:1;
}
