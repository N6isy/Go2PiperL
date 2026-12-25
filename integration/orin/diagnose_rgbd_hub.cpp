// Camera-only bounded concurrent RGB-D diagnostic. No ROS/robot/arm commands.
// Enumerate by default; opt in to sensors with --seconds N --fps 6|15.
// Default remains two devices; --expected-cameras 1 permits a single-camera test.
#include <librealsense2/rs.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using Clock = std::chrono::steady_clock;
struct Stats {
  std::mutex mutex;
  unsigned count=0, repeated=0, backwards=0;
  double max_gap=0, max_source_gap_ms=0, source_last=0;
  unsigned long long number_last=0;
  Clock::time_point last;
};
int main(int argc, char** argv) {
  int seconds=0, fps=15, expected_cameras=2;
  for (int i=1;i<argc;++i) {
    const std::string arg=argv[i];
    if (arg=="--seconds" && i+1<argc) seconds=std::stoi(argv[++i]);
    else if (arg=="--fps" && i+1<argc) fps=std::stoi(argv[++i]);
    else if (arg=="--expected-cameras" && i+1<argc) expected_cameras=std::stoi(argv[++i]);
    else { std::cerr<<"Only --seconds 1..60, --fps 6|15 and --expected-cameras 1|2 allowed\n";return 2; }
  }
  if (seconds<0 || seconds>60 || (fps!=6 && fps!=15) ||
      (expected_cameras!=1 && expected_cameras!=2)) return 2;
  try {
    rs2::context context;
    auto devices=context.query_devices();
    std::vector<std::string> serials;
    for(auto device:devices) {
      const std::string serial=device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
      serials.push_back(serial);
      std::cout<<"CAMERA serial="<<serial<<" name="<<device.get_info(RS2_CAMERA_INFO_NAME);
      for(auto info:{RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR,RS2_CAMERA_INFO_FIRMWARE_VERSION})
        if(device.supports(info))std::cout<<" "<<rs2_camera_info_to_string(info)<<"="<<device.get_info(info);
      std::cout<<std::endl;
    }
    if (serials.size()!=static_cast<size_t>(expected_cameras)) {
      std::cerr<<"Expected exactly "<<expected_cameras<<" cameras; no stream started\n";return 3;
    }
    if (!seconds)return 0;
    std::atomic<bool> sampling{false};
    std::vector<std::unique_ptr<Stats>> stats;
    std::vector<std::unique_ptr<rs2::pipeline>> pipelines;
    for(const auto& serial:serials) {
      stats.emplace_back(new Stats);
      Stats* st=stats.back().get();
      pipelines.emplace_back(new rs2::pipeline(context));
      rs2::config config;
      config.enable_device(serial);
      config.enable_stream(RS2_STREAM_COLOR,640,480,RS2_FORMAT_RGB8,fps);
      config.enable_stream(RS2_STREAM_DEPTH,640,480,RS2_FORMAT_Z16,fps);
      pipelines.back()->start(config,[st,&sampling](rs2::frame frame) {
        if(!sampling.load())return;
        auto set=frame.as<rs2::frameset>();
        if(!set || !set.get_color_frame() || !set.get_depth_frame())return;
        auto depth=set.get_depth_frame();
        const auto now=Clock::now();
        const auto number=depth.get_frame_number();
        const double stamp=depth.get_timestamp();
        std::lock_guard<std::mutex> lock(st->mutex);
        if(st->count) {
          st->max_gap=std::max(st->max_gap,std::chrono::duration<double>(now-st->last).count());
          st->max_source_gap_ms=std::max(st->max_source_gap_ms,stamp-st->source_last);
          if(number==st->number_last || stamp==st->source_last)++st->repeated;
          if(number<st->number_last || stamp<st->source_last)++st->backwards;
        }
        ++st->count;st->last=now;st->number_last=number;st->source_last=stamp;
      });
      std::cout<<"STREAM_STARTED serial="<<serial<<" color=640x480_RGB8 depth=640x480_Z16 fps="<<fps<<std::endl;
    }
    std::this_thread::sleep_for(std::chrono::seconds(2));
    sampling=true;
    auto begin=Clock::now();
    for(int i=0;i<seconds;++i)std::this_thread::sleep_for(std::chrono::seconds(1));
    sampling=false;
    const double elapsed=std::chrono::duration<double>(Clock::now()-begin).count();
    bool passed=true;
    for(size_t i=0;i<stats.size();++i) {
      auto& s=*stats[i];std::lock_guard<std::mutex> lock(s.mutex);
      const double age=s.count ? std::chrono::duration<double>(Clock::now()-s.last).count():elapsed;
      const bool ok=s.count>=fps*elapsed*.8 && s.max_gap<1. && age<1. && !s.repeated && !s.backwards;
      passed=passed && ok;
      std::cout<<"RESULT serial="<<serials[i]<<" pairs="<<s.count<<" elapsed_s="<<elapsed
               <<" fps="<<s.count/elapsed<<" max_arrival_gap_s="<<s.max_gap
               <<" max_depth_source_gap_ms="<<s.max_source_gap_ms<<" final_age_s="<<age
               <<" repeated="<<s.repeated<<" backwards="<<s.backwards
               <<" pass="<<(ok?"true":"false")<<std::endl;
    }
    for(auto& p:pipelines)p->stop();
    std::cout<<"CAMERA_ONLY_STREAMS_STOPPED overall_pass="<<(passed?"true":"false")<<std::endl;
    return passed?0:4;
  } catch(const std::exception& e) {
    std::cerr<<"CAMERA_ONLY_DIAGNOSTIC_ERROR "<<e.what()<<std::endl;
    return 1;
  }
}
