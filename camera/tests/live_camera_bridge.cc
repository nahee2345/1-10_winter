// Native Gazebo transport bridge; bounded latest-frame queue and independent wall watchdog.
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <algorithm>
#include <chrono>
#include <thread>
#include <mutex>
#include <shared_mutex>
#include <atomic>
#include <fstream>
#include <iomanip>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <functional>
#include <memory>
using Clock=std::chrono::steady_clock;
static int64_t now_ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
struct Bridge;
struct CallbackGate{std::shared_mutex lock;Bridge* owner=nullptr;};
struct Bridge{
    std::shared_ptr<CallbackGate> gate=std::make_shared<CallbackGate>();
    std::mutex lock,commands,loglock;
    std::vector<unsigned char> frame=std::vector<unsigned char>(6912000);
    int64_t stamp=0,arrival=0,last_command=0,sequence=0,bad=0;
    std::ofstream poses;
    double px=0,py=0,yaw=0;int64_t pose_stamp=0,pose_arrival=0;
    std::atomic<bool> running{true};
    gz::transport::Node node;
    gz::transport::Node::Publisher pub;
    std::thread watchdog;
    std::string pose_topic,lidar_topic;
    std::mutex lidar_lock;
    std::vector<double> scan_ranges=std::vector<double>(500);
    double scan_angle_min=0.,scan_angle_step=0.;
    bool scan_latest_valid=false;
    int64_t scan_count=0,scan_invalid=0,scan_first=0,scan_last=0,scan_first_arrival=0,scan_last_arrival=0,scan_max_gap=0;
    void send(double speed,double yaw){
        gz::msgs::Twist t;t.mutable_linear()->set_x(speed);t.mutable_angular()->set_z(yaw);pub.Publish(t);
    }
    bool start(const char* log,const char* world){
        poses.open(log);if(!poses)return false;
        poses<<"arrival_ns,stamp_ns,x,y,z,qx,qy,qz,qw\n"<<std::setprecision(16);
        pub=node.Advertise<gz::msgs::Twist>("/hardware/cmd_vel");if(!pub)return false;
        gate->owner=this;
        std::function<void(const gz::msgs::Image&)> image=[gate=gate](const gz::msgs::Image& im){
            const auto receipt=now_ns();
            std::shared_lock<std::shared_mutex> life(gate->lock);auto b=gate->owner;if(!b)return;
            std::lock_guard<std::mutex> g(b->lock);
            if(!im.has_header()||!im.header().has_stamp()||im.width()!=1920||im.height()!=1200||
               im.step()!=5760||im.data().size()!=b->frame.size()||im.pixel_format_type()!=gz::msgs::PixelFormatType::RGB_INT8){++b->bad;return;}
            int64_t ts=int64_t(im.header().stamp().sec())*1000000000LL+im.header().stamp().nsec();
            if(ts<=b->stamp){++b->bad;return;}
            std::memcpy(b->frame.data(),im.data().data(),b->frame.size());
            b->stamp=ts;b->arrival=receipt;++b->sequence;
        };
        if(!node.Subscribe("/camera/sim_ideal",image))return false;
        pose_topic=std::string("/world/")+world+"/pose/info";
        std::function<void(const gz::msgs::Pose_V&)> pose=[gate=gate](const gz::msgs::Pose_V& msg){
            const auto receipt=now_ns();
            std::shared_lock<std::shared_mutex> life(gate->lock);auto b=gate->owner;if(!b)return;
            // Evaluation only. No pose data is returned to Python controller.
            int64_t ts=msg.has_header()&&msg.header().has_stamp()?int64_t(msg.header().stamp().sec())*1000000000LL+msg.header().stamp().nsec():0;
            for(const auto& p:msg.pose())if(p.name()=="tt02_bumperless"){
                std::lock_guard<std::mutex> g(b->loglock);
                if(ts<=b->pose_stamp)return;
                auto a=p.position();auto q=p.orientation();
                b->px=a.x();b->py=a.y();b->yaw=std::atan2(2*(q.w()*q.z()+q.x()*q.y()),1-2*(q.y()*q.y()+q.z()*q.z()));b->pose_stamp=ts;b->pose_arrival=receipt;
                b->poses<<receipt<<','<<ts<<','<<a.x()<<','<<a.y()<<','<<a.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<'\n';
            }
        };
        if(!node.Subscribe(pose_topic,pose))return false;
        watchdog=std::thread([this]{
            while(running){
                {std::lock_guard<std::mutex> g(commands);
                 if(now_ns()-last_command>150000000LL)send(0,0);}
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
            }
        });
        return true;
    }
    bool start_lidar(){
        if(!lidar_topic.empty())return false;
        lidar_topic="/lidar/c1/scan";
        std::function<void(const gz::msgs::LaserScan&)> scan=[gate=gate](const gz::msgs::LaserScan& msg){
            const auto receipt=now_ns();
            std::shared_lock<std::shared_mutex> life(gate->lock);auto b=gate->owner;if(!b)return;
            std::lock_guard<std::mutex> g(b->lidar_lock);
            if(!msg.has_header()||!msg.header().has_stamp()||msg.count()!=500||
               msg.vertical_count()!=1||msg.ranges_size()!=500||
               !std::isfinite(msg.angle_min())||!std::isfinite(msg.angle_max())||!std::isfinite(msg.angle_step())||
               msg.angle_step()<=0||std::abs(msg.angle_min()+499*msg.angle_step()-msg.angle_max())>1e-4||
               !std::isfinite(msg.range_min())||!std::isfinite(msg.range_max())||
               std::abs(msg.range_min()-.05)>1e-4||std::abs(msg.range_max()-12.)>1e-4){++b->scan_invalid;b->scan_latest_valid=false;return;}
            const auto &t=msg.header().stamp();
            if(t.sec()<0||t.nsec()<0||t.nsec()>=1000000000){++b->scan_invalid;b->scan_latest_valid=false;return;}
            const int64_t ts=int64_t(t.sec())*1000000000LL+t.nsec();
            if(b->scan_count&&ts<=b->scan_last){++b->scan_invalid;b->scan_latest_valid=false;return;}
            if(!b->scan_count){b->scan_first=ts;b->scan_first_arrival=receipt;}
            else b->scan_max_gap=std::max(b->scan_max_gap,ts-b->scan_last);
            b->scan_last=ts;b->scan_last_arrival=receipt;++b->scan_count;
            std::copy(msg.ranges().begin(),msg.ranges().end(),b->scan_ranges.begin());
            b->scan_angle_min=msg.angle_min();b->scan_angle_step=msg.angle_step();b->scan_latest_valid=true;
        };
        return node.Subscribe(lidar_topic,scan);
    }
    ~Bridge(){
        running=false;if(watchdog.joinable())watchdog.join();
        if(pub)send(0,0);
        {std::unique_lock<std::shared_mutex> life(gate->lock);gate->owner=nullptr;}
        node.Unsubscribe("/camera/sim_ideal");if(!pose_topic.empty())node.Unsubscribe(pose_topic);if(!lidar_topic.empty())node.Unsubscribe(lidar_topic);
    }
};
extern "C" void* bridge_open(const char* log,const char* world){
    try{auto b=new Bridge;if(!b->start(log,world)){delete b;return nullptr;}return b;}catch(...){return nullptr;}
}
extern "C" int bridge_read(void* p,unsigned char* dst,int64_t* data,int64_t previous){
    auto& b=*static_cast<Bridge*>(p);std::lock_guard<std::mutex> g(b.lock);
    if(b.sequence<=previous)return 0;
    std::memcpy(dst,b.frame.data(),b.frame.size());
    data[0]=b.sequence;data[1]=b.stamp;data[2]=now_ns()-b.arrival;data[3]=b.bad;return 1;
}
extern "C" int bridge_command(void* p,double v,double w,int64_t seq,int64_t age_ns){
    auto& b=*static_cast<Bridge*>(p);std::lock_guard<std::mutex> g(b.commands);
    // The age supplied by caller is measured from transport receipt, not simulated time.
#ifndef TT02_TEST_MAX_SPEED_KMH
#define TT02_TEST_MAX_SPEED_KMH 10
#endif
    constexpr double maxSpeed=TT02_TEST_MAX_SPEED_KMH/3.6;
    const double maxCurvature=std::tan(28.*std::acos(-1.)/180.)/.257;
    bool ok=std::isfinite(v)&&std::isfinite(w)&&v>=0&&v<=maxSpeed+1e-9
        &&std::abs(w)<=v*maxCurvature+1e-9
        &&(v==0||(seq>0&&age_ns>=0&&age_ns<=150000000LL));
    b.send(ok?v:0,ok?w:0);b.last_command=now_ns();return ok?1:0;
}
extern "C" int bridge_trial_pose(void* p,double* xyz,int64_t* times){
    auto& b=*static_cast<Bridge*>(p);std::lock_guard<std::mutex> g(b.loglock);
    if(b.pose_stamp<=0)return 0;
    xyz[0]=b.px;xyz[1]=b.py;xyz[2]=b.yaw;times[0]=b.pose_stamp;times[1]=now_ns()-b.pose_arrival;return 1;
}
extern "C" int bridge_enable_lidar(void* p){
    try{return static_cast<Bridge*>(p)->start_lidar()?1:0;}catch(...){return 0;}
}
extern "C" int bridge_read_lidar(void* p,double* ranges,double* angles,int64_t* info,int64_t previous){
    auto& b=*static_cast<Bridge*>(p);std::lock_guard<std::mutex> g(b.lidar_lock);
    if(!b.scan_latest_valid)return -1;
    info[0]=b.scan_count;info[1]=b.scan_last;info[2]=now_ns()-b.scan_last_arrival;
    if(b.scan_count==previous)return 0;
    std::copy(b.scan_ranges.begin(),b.scan_ranges.end(),ranges);
    angles[0]=b.scan_angle_min;angles[1]=b.scan_angle_step;return 1;
}
extern "C" void bridge_lidar_stats(void* p,int64_t* out){
    auto& b=*static_cast<Bridge*>(p);std::lock_guard<std::mutex> g(b.lidar_lock);
    out[0]=b.scan_count;out[1]=b.scan_invalid;out[2]=b.scan_last-b.scan_first;
    out[3]=b.scan_last_arrival-b.scan_first_arrival;out[4]=b.scan_max_gap;
    out[5]=b.scan_count?now_ns()-b.scan_last_arrival:-1;
}
extern "C" void bridge_close(void* p){delete static_cast<Bridge*>(p);}
