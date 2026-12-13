// Native ROS 2 latest-image subscriber; no Gazebo input or command publisher.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <memory>
#include <atomic>
using Image=sensor_msgs::msg::Image;
static int64_t ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Receiver{
    rclcpp::Context::SharedPtr context=std::make_shared<rclcpp::Context>();
    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<Image>::SharedPtr sub;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
    std::thread thread;
    std::mutex lock;
    Image::ConstSharedPtr frame;
    int64_t seq=0,stamp=0,arrival=0,bad=0;
    std::atomic<bool> failed{false};
    void start(){
        context->init(0,nullptr);
        rclcpp::NodeOptions opt;opt.context(context);
        node=std::make_shared<rclcpp::Node>("stage76_native_image_rx",opt);
        sub=node->create_subscription<Image>("/camera/image_raw",rclcpp::SensorDataQoS().keep_last(1),
            [this](Image::ConstSharedPtr m){
                const auto t=ns();
                const int64_t ts=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
                std::lock_guard<std::mutex> g(lock);
                if(ts<=stamp||m->height!=1200||m->width!=1920||m->step!=5760||m->data.size()!=6912000||
                    (m->encoding!="rgb8"&&m->encoding!="bgr8")){++bad;return;}
                frame=std::move(m);stamp=ts;arrival=t;++seq;
            });
        rclcpp::ExecutorOptions eo;eo.context=context;
        exec=std::make_unique<rclcpp::executors::SingleThreadedExecutor>(eo);
        exec->add_node(node);
        thread=std::thread([this]{try{exec->spin();}catch(...){failed=true;}});
    }
    ~Receiver(){
        if(exec)exec->cancel();
        if(thread.joinable())thread.join();
        sub.reset();exec.reset();node.reset();
        if(context->is_valid())context->shutdown("receiver closed");
    }
};
extern "C" void* ros76_rx_open(){
    try{auto p=std::make_unique<Receiver>();p->start();return p.release();}catch(...){return nullptr;}
}
extern "C" int ros76_rx_ready(void* p){
    auto& r=*static_cast<Receiver*>(p);std::lock_guard<std::mutex> g(r.lock);
    return !r.failed&&r.frame?1:0;
}
extern "C" int ros76_rx_read(void* p,unsigned char* dst,int64_t* info,int64_t last){
    auto& r=*static_cast<Receiver*>(p);Image::ConstSharedPtr m;
    int64_t seq,stamp,arrival,bad;
    {
        std::lock_guard<std::mutex> g(r.lock);
        if(r.failed||!r.frame||r.seq<=last)return 0;
        m=r.frame;seq=r.seq;stamp=r.stamp;arrival=r.arrival;bad=r.bad;
    }
    if(m->encoding=="rgb8")std::memcpy(dst,m->data.data(),m->data.size());
    else for(size_t i=0;i<m->data.size();i+=3){dst[i]=m->data[i+2];dst[i+1]=m->data[i+1];dst[i+2]=m->data[i];}
    info[0]=seq;info[1]=stamp;info[2]=ns()-arrival;info[3]=bad;return 1;
}
extern "C" void ros76_rx_close(void* p){delete static_cast<Receiver*>(p);}
