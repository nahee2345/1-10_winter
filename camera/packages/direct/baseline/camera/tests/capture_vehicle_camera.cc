// Native Gazebo image transport: count every accepted message, save sparse PPM samples.
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <chrono>
#include <thread>
#include <mutex>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <functional>
#include <cstdint>
using Clock=std::chrono::steady_clock;
int main(int argc,char**argv){
    if(argc!=2)return 2;
    std::filesystem::path dir=argv[1];std::filesystem::create_directories(dir);
    std::ofstream csv(dir/"frames.csv");
    if(!csv)return 2;
    csv<<"stamp_ns,arrival_ns,width,height,step,bytes,valid,sample\n";
    std::mutex lock;
    uint64_t count=0,bad=0,saved=0;
    int64_t first=0,last=0,last_sample=-1;
    gz::transport::Node node;
    std::function<void(const gz::msgs::Image&)> cb=[&](const gz::msgs::Image& im){
        auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> g(lock);
        int64_t stamp=im.has_header()&&im.header().has_stamp()?
            int64_t(im.header().stamp().sec())*1000000000LL+im.header().stamp().nsec():0;
        bool valid=stamp>0&&im.width()==1920&&im.height()==1200&&im.step()==5760&&
            im.data().size()==6912000&&im.pixel_format_type()==gz::msgs::PixelFormatType::RGB_INT8;
        std::string sample;
        if(valid){
            if(!count)first=stamp;
            if(count&&stamp<=last)valid=false;
        }
        if(valid){
            ++count;last=stamp;
            if(saved<12&&(last_sample<0||stamp-last_sample>=1000000000LL)){
                sample="frame_"+std::to_string(saved)+".ppm";
                std::ofstream img(dir/sample,std::ios::binary);
                img<<"P6\n1920 1200\n255\n";
                img.write(im.data().data(),im.data().size());
                if(!img){++bad;sample.clear();}
                else{++saved;last_sample=stamp;}
            }
        }else ++bad;
        csv<<stamp<<','<<now<<','<<im.width()<<','<<im.height()<<','<<im.step()<<','<<im.data().size()<<','<<valid<<','<<sample<<'\n';
    };
    if(!node.Subscribe("/camera/sim_ideal",cb))return 2;
    auto start=Clock::now();bool done=false;
    while(Clock::now()-start<std::chrono::seconds(90)){
        {std::lock_guard<std::mutex> g(lock);if(count>1&&last-first>=10000000000LL){done=true;break;}}
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    node.Unsubscribe("/camera/sim_ideal");
    std::lock_guard<std::mutex> g(lock);
    csv.flush();
    std::cout<<"valid="<<count<<" invalid="<<bad<<" saved="<<saved<<" sim_span_ns="<<last-first<<std::endl;
    return done&&bad==0&&saved>=10&&csv?0:1;
}
