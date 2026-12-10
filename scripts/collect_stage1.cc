#include <gz/transport/Node.hh>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/world_stats.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/imu.pb.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <algorithm>
#include <csignal>
#include <cstdint>
using namespace std::chrono_literals;
volatile std::sig_atomic_t stop_requested=0;
void signal_handler(int){stop_requested=1;}
struct Collector{
  std::mutex lock;
  std::map<std::string,std::ofstream> files;
  std::map<std::string,uint64_t> counts;
  std::atomic<int64_t> clock_ns{0};
  std::atomic<bool> bad{false};
  gz::transport::Node node;
  template<class Msg> bool subscribe(const std::string& topic){
    auto filename=topic; std::replace(filename.begin(),filename.end(),'/','_');
    files[topic].open("results/topics/"+filename+".log",std::ios::binary);
    if(!files[topic])return false;
    counts[topic]=0;
    std::function<void(const Msg&)> callback=[this,topic](const Msg& msg){
      std::lock_guard<std::mutex> guard(lock);
      auto& file=files.at(topic);
      file<<msg.DebugString()<<"\n";
      ++counts.at(topic);
      if(!file)bad=true;
    };
    return node.Subscribe(topic,callback);
  }
  bool stats(){
    std::string topic="/world/bench/stats";
    files[topic].open("results/topics/_world_bench_stats.log");
    if(!files[topic])return false;
    counts[topic]=0;
    std::function<void(const gz::msgs::WorldStatistics&)> callback=[this,topic](const auto& msg){
      std::lock_guard<std::mutex> guard(lock);
      auto& file=files.at(topic);
      file<<msg.DebugString()<<"\n"; ++counts.at(topic);
      if(!file)bad=true;
      if(msg.has_sim_time()){
        auto t=msg.sim_time();
        int64_t ns=int64_t(t.sec())*1000000000LL+t.nsec();
        if(ns<clock_ns.load() || t.nsec()<0 || t.nsec()>=1000000000)bad=true;
        clock_ns=ns;
      }
    };
    return node.Subscribe(topic,callback);
  }
  void report(){
    std::lock_guard<std::mutex> guard(lock);
    std::ofstream out("results/collector_counts.tsv");
    for(auto& [topic,count]:counts){files[topic].flush();out<<topic<<"\t"<<count<<"\n";if(!files[topic])bad=true;}
  }
};
int main(int argc,char**argv){
  if(argc<2)return 2;
  std::signal(SIGTERM,signal_handler);std::signal(SIGINT,signal_handler);
  std::filesystem::create_directories("results/topics");
  Collector c;
  if(!c.stats() || !c.subscribe<gz::msgs::Pose_V>("/world/bench/pose/info")
     || !c.subscribe<gz::msgs::Model>("/evaluation/joints")
     || !c.subscribe<gz::msgs::Odometry>("/evaluation/odometry")
     || !c.subscribe<gz::msgs::IMU>("/evaluation/imu")) return 2;
  for(int i=1;i<argc;++i)if(!c.subscribe<gz::msgs::Contacts>(argv[i]))return 2;
  std::ofstream("results/collector_ready.txt")<<"subscriptions registered\n";
  auto start=std::chrono::steady_clock::now();
  // Keep collecting until the controller requests stop, or bounded wall timeout.
  while(!stop_requested && !c.bad && std::chrono::steady_clock::now()-start<240s){
    {std::ofstream tmp("results/clock_ns.tmp");tmp<<c.clock_ns.load()<<"\n";}
    std::filesystem::rename("results/clock_ns.tmp","results/clock_ns.txt");
    std::this_thread::sleep_for(100ms);
  }
  c.report();
  return c.bad || !stop_requested ? 1:0;
}
