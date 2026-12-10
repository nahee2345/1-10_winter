#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <png.h>
#include <filesystem>
#include <chrono>
#include <thread>
#include <mutex>
#include <set>
#include <iostream>
#include <vector>
#include <functional>
#include <string>
#include <map>
int main(){
  gz::transport::Node node;
  std::mutex mutex;
  std::set<std::string> done;
  std::map<std::string,unsigned> received;
  const std::vector<std::string> views={"front","rear","left","right","top","bottom","oblique"};
  for(const auto &name:views){
    std::function<void(const gz::msgs::Image&)> cb=[&,name](const gz::msgs::Image &im){
      std::lock_guard<std::mutex> lock(mutex);
      if(done.count(name))return;
      ++received[name];
      if(received[name]==1) std::cout<<name<<" first frame width="<<im.width()<<" height="<<im.height()<<" format="<<im.pixel_format_type()<<" step="<<im.step()<<" bytes="<<im.data().size()<<" header="<<im.has_header()<<" stamp="<<im.header().has_stamp()<<std::endl;
      if(im.width()!=800 || im.height()!=600 || im.pixel_format_type()!=gz::msgs::PixelFormatType::RGB_INT8 || im.step()!=im.width()*3 || im.data().size()!=im.step()*im.height() || !im.has_header() || !im.header().has_stamp()){if(received[name]<=3)std::cerr<<name<<" rejected frame: incompatible size, format, stride or timestamp"<<std::endl;return;}
      auto dir=std::filesystem::path("results/render")/name;
      std::filesystem::create_directories(dir);
      png_image img{};img.version=PNG_IMAGE_VERSION;img.width=im.width();img.height=im.height();img.format=PNG_FORMAT_RGB;
      auto path=(dir/"actual.png").string();
      if(png_image_write_to_file(&img,path.c_str(),0,im.data().data(),im.step(),nullptr)){
        done.insert(name);std::cout<<name<<" "<<im.header().stamp().sec()<<" "<<im.header().stamp().nsec()<<" "<<im.width()<<"x"<<im.height()<<std::endl;
      } else std::cerr<<img.message<<std::endl;
      png_image_free(&img);
    };
    if(!node.Subscribe("/evaluation/render/"+name,cb)){std::cerr<<"subscribe failed "<<name<<std::endl;return 2;}
    std::cout<<"subscribed "<<name<<std::endl;
  }
  for(int i=0;i<600;i++){
    {std::lock_guard<std::mutex> lock(mutex);if(done.size()==views.size())return 0;}
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  {std::lock_guard<std::mutex> lock(mutex);for(const auto &name:views)std::cerr<<name<<" received="<<received[name]<<" saved="<<done.count(name)<<std::endl;}
  return 1;
}
