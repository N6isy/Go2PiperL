#pragma once
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

struct RemoteState {
  uint16_t btn = 0;
  float lx = 0.0f, rx = 0.0f, ry = 0.0f, ly = 0.0f;
  bool r1() const { return (btn >> 0) & 1; }
  bool l1() const { return (btn >> 1) & 1; }
  bool start() const { return (btn >> 2) & 1; }
  bool select() const { return (btn >> 3) & 1; }
  bool r2() const { return (btn >> 4) & 1; }
  bool l2() const { return (btn >> 5) & 1; }
  bool a() const { return (btn >> 8) & 1; }
  bool b() const { return (btn >> 9) & 1; }
  bool x() const { return (btn >> 10) & 1; }
  bool y() const { return (btn >> 11) & 1; }
};

inline RemoteState decode_unitree_remote(const std::array<uint8_t, 40>& raw) {
  RemoteState r;
  std::memcpy(&r.btn, raw.data() + 2, 2);
  std::memcpy(&r.lx,  raw.data() + 4, 4);
  std::memcpy(&r.rx,  raw.data() + 8, 4);
  std::memcpy(&r.ry,  raw.data() + 12, 4);
  std::memcpy(&r.ly,  raw.data() + 20, 4);
  auto clean = [](float v) { return (std::isfinite(v) && std::fabs(v) <= 1.2f) ? v : 0.0f; };
  r.lx = clean(r.lx); r.rx = clean(r.rx); r.ry = clean(r.ry); r.ly = clean(r.ly);
  return r;
}

#pragma pack(push, 1)
struct UdpCmdPacket {
  char magic[4];
  uint32_t seq;
  uint32_t mode_cmd;
  float vx;
  float vy;
  float wz;
  float body_pitch;
  float base_height;
  float reserved;
};

struct UdpTelemetryPacket {
  char magic[4];
  uint32_t seq;
  uint32_t fsm_state;
  float mono_s;
  float max_temp_c;
  float soc_pct;
  float power_v;
  float tilt_deg;
  float loop_dt_max_ms;
  float odom_x;
  float odom_y;
  float odom_yaw;
  float odom_vx;
  float odom_vy;
  float cmd_vx;
  float cmd_vy;
  float cmd_wz;
  float q[12];
  float tau[12];
  int16_t foot_force[4];
};
#pragma pack(pop)

class UdpGateway {
public:
  bool open(uint16_t rx_port, const std::string& default_tx_ip, uint16_t tx_port) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return false;
    int reuse = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    int flags = fcntl(fd_, F_GETFL, 0);
    fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(rx_port);
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      ::close(fd_); fd_ = -1; return false;
    }
    tx_addr_.sin_family = AF_INET;
    tx_addr_.sin_port = htons(tx_port);
    inet_pton(AF_INET, default_tx_ip.c_str(), &tx_addr_.sin_addr);
    return true;
  }

  ~UdpGateway() { if (fd_ >= 0) ::close(fd_); }

  bool poll_cmd(UdpCmdPacket& out) {
    if (fd_ < 0) return false;
    bool got = false;
    UdpCmdPacket tmp{};
    sockaddr_in from{};
    socklen_t flen = sizeof(from);
    while (true) {
      ssize_t n = ::recvfrom(fd_, &tmp, sizeof(tmp), 0, reinterpret_cast<sockaddr*>(&from), &flen);
      if (n == static_cast<ssize_t>(sizeof(tmp)) && std::memcmp(tmp.magic, "GRLC", 4) == 0) {
        out = tmp;
        tx_addr_.sin_addr = from.sin_addr;
        got = true;
      } else {
        break;
      }
    }
    return got;
  }

  void send_telemetry(const UdpTelemetryPacket& pkt) {
    if (fd_ < 0) return;
    ::sendto(fd_, &pkt, sizeof(pkt), 0, reinterpret_cast<const sockaddr*>(&tx_addr_), sizeof(tx_addr_));
  }

private:
  int fd_ = -1;
  sockaddr_in tx_addr_{};
};

class FlightRecorder {
public:
  void start(const std::string& csv_path) {
    path_ = csv_path;
    running_.store(true);
    th_ = std::thread([this]() { run_writer(); });
  }
  void push_line(std::string line) {
    std::lock_guard<std::mutex> lk(mu_);
    if (q_.size() < 2000) q_.push_back(std::move(line));
    cv_.notify_one();
  }
  void stop() {
    running_.store(false);
    cv_.notify_all();
    if (th_.joinable()) th_.join();
  }
  ~FlightRecorder() { stop(); }

private:
  void run_writer() {
    std::ofstream ofs(path_);
    if (!ofs) return;
    ofs << "mono_s,fsm,dt_max_ms,max_temp_c,soc,power_v,tilt_deg,cmd_vx,cmd_vy,cmd_wz,"
           "odom_x,odom_y,odom_yaw,odom_vx,odom_vy,ff0,ff1,ff2,ff3,"
           "q0,q1,q2,q3,q4,q5,q6,q7,q8,q9,q10,q11,"
           "qdes0,qdes1,qdes2,qdes3,qdes4,qdes5,qdes6,qdes7,qdes8,qdes9,qdes10,qdes11,"
           "tau0,tau1,tau2,tau3,tau4,tau5,tau6,tau7,tau8,tau9,tau10,tau11\n";
    int flush_cnt = 0;
    while (running_.load() || !q_.empty()) {
      std::unique_lock<std::mutex> lk(mu_);
      cv_.wait_for(lk, std::chrono::milliseconds(100), [this]() { return !q_.empty() || !running_.load(); });
      std::deque<std::string> batch;
      batch.swap(q_);
      lk.unlock();
      for (auto& s : batch) {
        ofs << s << '\n';
        if (++flush_cnt >= 50) { ofs.flush(); flush_cnt = 0; }
      }
    }
    ofs.flush();
  }

  std::string path_;
  std::atomic<bool> running_{false};
  std::mutex mu_;
  std::condition_variable cv_;
  std::deque<std::string> q_;
  std::thread th_;
};
