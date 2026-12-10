#include <gz/transport/Node.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/world_stats.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/imu.pb.h>
#include <google/protobuf/message.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <algorithm>
#include <csignal>
#include <cstdint>
#include <type_traits>
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
volatile std::sig_atomic_t stop_requested=0;
void signal_handler(int){stop_requested=1;}
constexpr size_t capacity=2048, byte_capacity=16*1024*1024, writer_count=4;
struct Pending{
  std::unique_ptr<google::protobuf::Message> msg;
  Clock::time_point arrival;
  size_t bytes;
};
struct Stream{
  std::mutex lock;
  std::deque<Pending> queue;
  std::ofstream file;
  uint64_t received=0,saved=0,overflow=0,late=0,write_errors=0,peak=0,peak_bytes=0,queued_bytes=0,max_delay_us=0,sum_delay_us=0;
};
struct Worker{
  std::mutex wake_lock;
  std::condition_variable wake;
  std::atomic<uint64_t> generation{0};
  std::vector<Stream*> streams;
  std::thread thread;
};
struct Collector{
  std::map<std::string,std::unique_ptr<Stream>> streams;
  Worker workers[writer_count];
  std::atomic<int64_t> clock_ns{0};
  std::atomic<bool> bad{false},closing{false};
  // Node destroyed before streams, including on partial registration failure.
  std::unique_ptr<gz::transport::Node> node=std::make_unique<gz::transport::Node>();
  template<class Msg> bool subscribe(const std::string& topic){
    if(streams.count(topic))return false;
    auto filename=topic;std::replace(filename.begin(),filename.end(),'/','_');
    auto owned=std::make_unique<Stream>();
    owned->file.open("results/topics/"+filename+".log",std::ios::binary);
    if(!owned->file)return false;
    auto* stream=owned.get();
    auto* worker=&workers[streams.size()%writer_count];
    streams.emplace(topic,std::move(owned));
    worker->streams.push_back(stream);
    std::function<void(const Msg&)> callback=[this,stream,worker](const Msg& msg){
      auto arrival=Clock::now();
      if constexpr(std::is_same_v<Msg,gz::msgs::WorldStatistics>){
        if(msg.has_sim_time()){
          const auto& t=msg.sim_time();
          int64_t ns=int64_t(t.sec())*1000000000LL+t.nsec();
          if(ns<clock_ns.load()||t.nsec()<0||t.nsec()>=1000000000)bad=true;
          clock_ns=ns;
        }
      }
      // Copy outside lock; no text formatting or disk I/O in callback.
      auto bytes=msg.ByteSizeLong();
      auto copy=std::make_unique<Msg>(msg);
      {
        std::lock_guard<std::mutex> guard(stream->lock);
        ++stream->received;
        if(closing){++stream->late;bad=true;return;}
        if(stream->queue.size()>=capacity||bytes>byte_capacity-stream->queued_bytes){
          ++stream->overflow;bad=true;return;
        }
        stream->queue.push_back({std::move(copy),arrival,bytes});
        stream->queued_bytes+=bytes;
        stream->peak=std::max<uint64_t>(stream->peak,stream->queue.size());
        stream->peak_bytes=std::max(stream->peak_bytes,stream->queued_bytes);
      }
      {std::lock_guard<std::mutex> guard(worker->wake_lock);++worker->generation;}
      worker->wake.notify_one();
    };
    return node->Subscribe(topic,callback);
  }
  void start(){
    for(auto& w:workers){
      auto* worker=&w;
      w.thread=std::thread([this,worker]{
        for(;;){
          auto generation=worker->generation.load();
          bool worked=false;
          for(auto* s:worker->streams){
            Pending p{};
            {
              std::lock_guard<std::mutex> guard(s->lock);
              if(s->queue.empty())continue;
              p=std::move(s->queue.front());s->queue.pop_front();s->queued_bytes-=p.bytes;
            }
            worked=true;
            auto delay=std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-p.arrival).count();
            s->file<<p.msg->DebugString()<<"\n";
            if(s->file)++s->saved;else{++s->write_errors;bad=true;}
            s->max_delay_us=std::max<uint64_t>(s->max_delay_us,delay);
            s->sum_delay_us+=delay;
          }
          if(worked)continue;
          if(closing)break;
          std::unique_lock<std::mutex> guard(worker->wake_lock);
          worker->wake.wait_for(guard,10ms,[&]{return closing||worker->generation.load()!=generation;});
        }
      });
    }
  }
  void finish(){
    // Stop ingress while the workers remain active. Node destruction unregisters callbacks.
    for(auto& [topic,s]:streams)node->Unsubscribe(topic);
    node.reset();
    closing=true;
    for(auto& w:workers)w.wake.notify_all();
    for(auto& w:workers)if(w.thread.joinable())w.thread.join();
    std::ofstream out("results/collector_counts.tsv");
    std::ofstream metrics("results/collector_queue_metrics.tsv");
    metrics<<"topic\treceived\tsaved\toverflow\tlate\twrite_errors\tpending\tpeak_messages\tpeak_payload_bytes\tcapacity_messages\tcapacity_payload_bytes\tmax_delay_us\tmean_delay_us\tflush_ok\n";
    for(auto& [topic,s]:streams){
      s->file.flush();bool flushed=bool(s->file);s->file.close();flushed=flushed&&bool(s->file);
      out<<topic<<"\t"<<s->saved<<"\n";
      metrics<<topic<<'\t'<<s->received<<'\t'<<s->saved<<'\t'<<s->overflow<<'\t'<<s->late<<'\t'<<s->write_errors<<'\t'<<s->queue.size()<<'\t'<<s->peak<<'\t'<<s->peak_bytes<<'\t'<<capacity<<'\t'<<byte_capacity<<'\t'<<s->max_delay_us<<'\t'<<(s->saved?double(s->sum_delay_us)/s->saved:0)<<'\t'<<flushed<<'\n';
      if(!flushed||s->received!=s->saved||!s->queue.empty()||s->overflow||s->late||s->write_errors)bad=true;
    }
    out.flush();metrics.flush();if(!out||!metrics)bad=true;
  }
};
int main(int argc,char**argv){
  if(argc<2)return 2;
  std::signal(SIGTERM,signal_handler);std::signal(SIGINT,signal_handler);
  std::filesystem::create_directories("results/topics");
  Collector c;
  if(!c.subscribe<gz::msgs::WorldStatistics>("/world/bench/stats")
     || !c.subscribe<gz::msgs::Pose_V>("/world/bench/pose/info")
     || !c.subscribe<gz::msgs::Model>("/evaluation/joints")
     || !c.subscribe<gz::msgs::Odometry>("/evaluation/odometry")
     || !c.subscribe<gz::msgs::IMU>("/evaluation/imu"))return 2;
  for(int i=1;i<argc;++i)if(!c.subscribe<gz::msgs::Contacts>(argv[i]))return 2;
  c.start();
  std::ofstream("results/collector_ready.txt")<<"subscriptions registered; writers started; reception not certified\n";
  auto start=Clock::now();
  while(!stop_requested&&!c.bad&&Clock::now()-start<240s){
    {std::ofstream tmp("results/clock_ns.tmp");tmp<<c.clock_ns.load()<<"\n";}
    std::filesystem::rename("results/clock_ns.tmp","results/clock_ns.txt");
    std::this_thread::sleep_for(100ms);
  }
  c.finish();
  return c.bad||!stop_requested?1:0;
}
