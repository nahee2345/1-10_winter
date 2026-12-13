// ROS2 latest-image subscriber; optional co-located Gazebo-to-ROS image publisher.
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <functional>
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
struct Receiver;
struct SourceGate{std::mutex lock;Receiver* owner=nullptr;};
struct Receiver{
    std::shared_ptr<SourceGate> gate=std::make_shared<SourceGate>();
    gz::transport::Node gznode;
    rclcpp::Publisher<Image>::SharedPtr image_pub;
    std::atomic<int64_t> source_frames{0};
    bool local=false;
    rclcpp::Context::SharedPtr context=std::make_shared<rclcpp::Context>();
    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<Image>::SharedPtr sub;
    std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec;
    std::thread thread;
    std::mutex lock;
    Image::ConstSharedPtr frame;
    int64_t seq=0,stamp=0,arrival=0,bad=0;
    std::atomic<bool> failed{false};
    void start(bool intra){
        local=intra;
        context->init(0,nullptr);
        rclcpp::NodeOptions opt;opt.context(context).use_intra_process_comms(local);
        node=std::make_shared<rclcpp::Node>("stage76_native_image_rx",opt);
        if(local)image_pub=node->create_publisher<Image>("/camera/image_raw",rclcpp::SensorDataQoS().keep_last(1));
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
        if(local){
            {std::lock_guard<std::mutex> g(gate->lock);gate->owner=this;}
            std::function<void(const gz::msgs::Image&)> cb=[gate=gate](const gz::msgs::Image& im){
                std::lock_guard<std::mutex> g(gate->lock);auto r=gate->owner;if(!r)return;
                if(!im.has_header()||!im.header().has_stamp()||im.width()!=1920||im.height()!=1200||im.step()!=5760||im.data().size()!=6912000||im.pixel_format_type()!=gz::msgs::PixelFormatType::RGB_INT8)return;
                try{
                    auto m=std::make_unique<Image>();m->header.stamp.sec=im.header().stamp().sec();m->header.stamp.nanosec=im.header().stamp().nsec();
                    m->header.frame_id="front_camera";m->height=1200;m->width=1920;m->encoding="rgb8";m->step=5760;m->is_bigendian=0;
                    m->data.assign(im.data().begin(),im.data().end());
                    ++r->source_frames;r->image_pub->publish(std::move(m));
                }catch(...){r->failed=true;}
            };
            if(!gznode.Subscribe("/camera/sim_ideal",cb))throw std::runtime_error("Gazebo image subscription failed");
        }
    }
    ~Receiver(){
        {std::lock_guard<std::mutex> g(gate->lock);gate->owner=nullptr;}
        if(local)gznode.Unsubscribe("/camera/sim_ideal");
        if(exec)exec->cancel();
        if(thread.joinable())thread.join();
        sub.reset();image_pub.reset();exec.reset();node.reset();
        if(context->is_valid())context->shutdown("receiver closed");
    }
};
extern "C" void* ros76_rx_open(int local){
    try{auto p=std::make_unique<Receiver>();p->start(local!=0);return p.release();}catch(...){return nullptr;}
}
extern "C" int64_t ros76_rx_source_count(void* p){return static_cast<Receiver*>(p)->source_frames.load();}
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
