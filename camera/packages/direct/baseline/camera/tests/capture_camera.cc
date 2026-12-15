// Capture actual Gazebo Transport camera messages. No synthetic image fallback.
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <string>
int main(int argc,char** argv){
  if(argc!=2)return 2;
  std::string out=argv[1]; std::mutex mu;std::condition_variable cv;
  int count=0; bool error=false; long long last=-1;
  std::ofstream meta(out+"/frames.tsv");
  if(!meta)return 2;
  gz::transport::Node node;
  auto callback=[&](const gz::msgs::Image &m){
    std::lock_guard<std::mutex> lock(mu);
    if(count>=3||error)return;
    const long long ns=1000000000LL*m.header().stamp().sec()+m.header().stamp().nsec();
    if(ns<=last)return;
    if(m.width()!=1920||m.height()!=1200||m.step()<m.width()*3||
       m.data().size()<size_t(m.step())*m.height()||
       gz::msgs::PixelFormatType_Name(m.pixel_format_type())!="RGB_INT8"){
      std::cerr<<"Unexpected image "<<m.width()<<"x"<<m.height()<<" step="<<m.step()<<" format="<<m.pixel_format_type()<<std::endl;
      error=true;cv.notify_all();return;
    }
    std::ofstream f(out+"/frame_"+std::to_string(count)+".ppm",std::ios::binary);
    f<<"P6\n"<<m.width()<<" "<<m.height()<<"\n255\n";
    for(unsigned r=0;r<m.height();++r)f.write(m.data().data()+r*m.step(),m.width()*3);
    f.close();if(!f){error=true;cv.notify_all();return;}
    meta<<count<<"\t"<<ns<<"\t"<<m.width()<<"\t"<<m.height()<<"\n";meta.flush();
    last=ns;++count;cv.notify_all();
  };
  if(!node.Subscribe("/camera/sim_ideal",std::function<void(const gz::msgs::Image&)>(callback)))return 3;
  std::unique_lock<std::mutex> lock(mu);
  cv.wait_for(lock,std::chrono::seconds(90),[&]{return count>=3||error;});
  std::cout<<"Captured "<<count<<" actual Gazebo frames"<<std::endl;
  return count==3&&!error?0:4;
}
