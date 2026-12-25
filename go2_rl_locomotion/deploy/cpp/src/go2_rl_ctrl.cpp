#include "deploy_config.hpp"
#include "io_and_recorder.hpp"
#include "mlp_policy.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>

#include <dds/dds.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

using namespace unitree::robot;
using namespace unitree::robot::b2;

namespace {
constexpr float kPosStopF = 2.146e9f;
constexpr float kVelStopF = 16000.0f;

std::atomic<int> g_sig_count{0};
void on_signal(int) { g_sig_count.fetch_add(1); }

double mono_now_s() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

uint32_t crc32_core(uint32_t* ptr, uint32_t len) {
  uint32_t crc = 0xFFFFFFFFu;
  constexpr uint32_t poly = 0x04c11db7u;
  for (uint32_t i = 0; i < len; ++i) {
    uint32_t xbit = 1u << 31;
    uint32_t data = ptr[i];
    for (int b = 0; b < 32; ++b) {
      crc = (crc & 0x80000000u) ? ((crc << 1) ^ poly) : (crc << 1);
      if (data & xbit) crc ^= poly;
      xbit >>= 1;
    }
  }
  return crc;
}

enum class FsmState : uint32_t { PASSIVE = 0, FIX_STAND = 1, RL_ACTIVE = 2, SIT_DOWN = 3, ESTOP = 4 };
const char* fsm_name(FsmState s) {
  switch (s) {
    case FsmState::PASSIVE: return "PASSIVE";
    case FsmState::FIX_STAND: return "FIX_STAND";
    case FsmState::RL_ACTIVE: return "RL_ACTIVE";
    case FsmState::SIT_DOWN: return "SIT_DOWN";
    case FsmState::ESTOP: return "ESTOP";
  }
  return "?";
}

class ObsHistory5 {
public:
  void reset(const std::array<float, 55>& f0) {
    for (int i = 0; i < 5; ++i) frames_[i] = f0;
    inited_ = true;
  }
  void push(const std::array<float, 55>& f, std::array<float, 275>& out) {
    if (!inited_) {
      reset(f);
    } else {
      for (int i = 0; i < 4; ++i) frames_[i] = frames_[i + 1];
      frames_[4] = f;
    }
    for (int i = 0; i < 5; ++i) std::memcpy(out.data() + i * 55, frames_[i].data(), 55 * sizeof(float));
  }
  void clear() { inited_ = false; }

private:
  std::array<std::array<float, 55>, 5> frames_{};
  bool inited_ = false;
};

float map_stick_vx(float raw) {
  constexpr float dz = 0.08f;
  if (std::fabs(raw) < dz) return 0.0f;
  float t = (std::fabs(raw) - dz) / (1.0f - dz);
  return (raw > 0.0f) ? (t * 0.42f) : (-t * 0.32f);
}
float slew_toward(float cur, float target, float max_delta) {
  if (target > cur + max_delta) return cur + max_delta;
  if (target < cur - max_delta) return cur - max_delta;
  return target;
}
float map_stick_sym(float raw, float vmax) {
  constexpr float dz = 0.08f;
  if (std::fabs(raw) < dz) return 0.0f;
  float t = (std::fabs(raw) - dz) / (1.0f - dz);
  return (raw > 0.0f ? 1.0f : -1.0f) * t * vmax;
}

bool build_obs_55(const DeployConfig& cfg,
                  const std::array<float, 3>& gyro,
                  const std::array<float, 3>& g_proj,
                  const std::array<float, 5>& cmd_raw,
                  const std::array<float, 12>& q_leg,
                  const std::array<float, 12>& dq_leg,
                  const std::array<float, 12>& prev_act,
                  float gait_sin,
                  float gait_cos,
                  std::array<float, 55>& out) {
  int k = 0;
  for (int i = 0; i < 3; ++i) out[k++] = gyro[i] * cfg.obs_ang_vel_scale;
  for (int i = 0; i < 3; ++i) out[k++] = g_proj[i];
  std::array<float, 5> c = cmd_raw;
  if (cfg.lock_pitch_and_height) {
    c[3] = cfg.default_body_pitch_rad;
    c[4] = cfg.default_base_height_m;
  }
  for (int i = 0; i < 5; ++i) out[k++] = (c[i] - cfg.cmd_offset[i]) * cfg.cmd_scale[i];
  for (int i = 0; i < 12; ++i) out[k++] = (q_leg[i] - cfg.default_leg_q[i]) * cfg.obs_dof_pos_scale;
  for (int i = 0; i < 12; ++i) out[k++] = dq_leg[i] * cfg.obs_dof_vel_scale;
  for (int i = 0; i < 12; ++i) out[k++] = prev_act[i];
  for (int i = 0; i < 6; ++i) out[k++] = cfg.stowed_arm_q[i] * cfg.obs_arm_pos_scale;
  out[k++] = gait_sin;
  out[k++] = gait_cos;
  for (int i = 0; i < 55; ++i) {
    if (!std::isfinite(out[i])) return false;
    out[i] = clampf(out[i], -cfg.obs_clip, cfg.obs_clip);
  }
  return true;
}

bool decode_action(const DeployConfig& cfg,
                   const std::array<float, 12>& raw_act,
                   const std::array<float, 12>& prev_q_des,
                   std::array<float, 12>& clipped_act,
                   std::array<float, 12>& q_des) {
  for (int i = 0; i < 12; ++i) {
    if (!std::isfinite(raw_act[i])) return false;
    clipped_act[i] = clampf(raw_act[i], -cfg.raw_action_clip, cfg.raw_action_clip);
    float q = cfg.default_leg_q[i] + cfg.action_scale[i] * clipped_act[i];
    if (cfg.max_q_step_rad > 0.0f) {
      q = prev_q_des[i] + clampf(q - prev_q_des[i], -cfg.max_q_step_rad, cfg.max_q_step_rad);
    }
    q_des[i] = clampf(q, cfg.safe_leg_q_min[i], cfg.safe_leg_q_max[i]);
  }
  return true;
}

void init_low_cmd(unitree_go::msg::dds_::LowCmd_& cmd) {
  cmd.head()[0] = 0xFE;
  cmd.head()[1] = 0xEF;
  cmd.level_flag() = 0xFF;
  cmd.gpio() = 0;
  for (int i = 0; i < 20; ++i) {
    cmd.motor_cmd()[i].mode() = 0x01;
    cmd.motor_cmd()[i].q() = kPosStopF;
    cmd.motor_cmd()[i].dq() = kVelStopF;
    cmd.motor_cmd()[i].kp() = 0.0f;
    cmd.motor_cmd()[i].kd() = 0.0f;
    cmd.motor_cmd()[i].tau() = 0.0f;
  }
}

void fill_damp_cmd(unitree_go::msg::dds_::LowCmd_& cmd, float kd) {
  for (int i = 0; i < 12; ++i) {
    cmd.motor_cmd()[i].mode() = 0x01;
    cmd.motor_cmd()[i].q() = kPosStopF;
    cmd.motor_cmd()[i].dq() = 0.0f;
    cmd.motor_cmd()[i].kp() = 0.0f;
    cmd.motor_cmd()[i].kd() = kd;
    cmd.motor_cmd()[i].tau() = 0.0f;
  }
}

void fill_pos_cmd(unitree_go::msg::dds_::LowCmd_& cmd,
                  const std::array<float, 12>& q_des,
                  const std::array<float, 12>& kp,
                  const std::array<float, 12>& kd) {
  for (int i = 0; i < 12; ++i) {
    cmd.motor_cmd()[i].mode() = 0x01;
    cmd.motor_cmd()[i].q() = q_des[i];
    cmd.motor_cmd()[i].dq() = 0.0f;
    cmd.motor_cmd()[i].kp() = kp[i];
    cmd.motor_cmd()[i].kd() = kd[i];
    cmd.motor_cmd()[i].tau() = 0.0f;
  }
}

// 单槽位异步最新帧发布器 + 原生 BEST_EFFORT/KEEP_LAST(1) DataWriter：
// Go2 主控 rt/lowcmd Reader 实测为 BEST_EFFORT，unitree_sdk2 默认 RELIABLE 会引入无谓 WHC/重传阻塞。
struct BestEffortLowCmdWriter {
  dds::domain::DomainParticipant dp = dds::core::null;
  dds::pub::Publisher publisher = dds::core::null;
  dds::topic::Topic<unitree_go::msg::dds_::LowCmd_> topic = dds::core::null;
  dds::pub::DataWriter<unitree_go::msg::dds_::LowCmd_> writer = dds::core::null;

  bool init_on_domain(int32_t domain_id) {
    dp = dds::domain::find(domain_id);
    if (dp == dds::core::null) return false;
    publisher = dds::pub::Publisher(dp);
    topic = dds::topic::Topic<unitree_go::msg::dds_::LowCmd_>(dp, "rt/lowcmd");
    auto qos = publisher.default_datawriter_qos();
    qos << dds::core::policy::Reliability::BestEffort(dds::core::Duration::zero());
    qos << dds::core::policy::History::KeepLast(1);
    qos << dds::core::policy::Durability::Volatile();
    writer = dds::pub::DataWriter<unitree_go::msg::dds_::LowCmd_>(publisher, topic, qos);
    return true;
  }

  int32_t matched_count() {
    if (writer == dds::core::null) return 0;
    return writer.publication_matched_status().current_count();
  }

  void write(const unitree_go::msg::dds_::LowCmd_& cmd) {
    writer.write(cmd);
  }
};

class AsyncLowCmdPublisher {
public:
  void start(std::shared_ptr<BestEffortLowCmdWriter> pub) {
    pub_ = std::move(pub);
    running_.store(true);
    th_ = std::thread([this]() { run(); });
  }

  void submit(const unitree_go::msg::dds_::LowCmd_& cmd) {
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (has_pending_) ++overwritten_cnt_;
      latest_ = cmd;
      has_pending_ = true;
    }
    cv_.notify_one();
  }

  void stop_and_flush(const unitree_go::msg::dds_::LowCmd_& final_cmd) {
    if (!running_.load()) return;
    {
      std::lock_guard<std::mutex> lk(mu_);
      latest_ = final_cmd;
      has_pending_ = true;
      running_.store(false);
    }
    cv_.notify_all();
    if (th_.joinable()) th_.join();
  }

  // 主循环零阻塞调用：检测发送线程是否卡在 write() 内部，直接读取内核 wchan、UDP tx_queue 与 eth0 tx_packets
  void check_stuck_diagnostic(double now_s) {
    if (!in_write_.load()) {
      stuck_reported_.store(false);
      return;
    }
    double age_ms = (now_s - write_start_s_.load()) * 1000.0;
    if (age_ms > 50.0 && !stuck_reported_.exchange(true)) {
      long tid = write_tid_.load();
      std::string wchan = "?", tx_pkts = "?", rx_pkts = "?";
      if (tid > 0) {
        std::ifstream ifs("/proc/self/task/" + std::to_string(tid) + "/wchan");
        if (ifs) std::getline(ifs, wchan);
      }
      {
        std::ifstream ifs("/sys/class/net/eth0/statistics/tx_packets");
        if (ifs) std::getline(ifs, tx_pkts);
      }
      {
        std::ifstream ifs("/sys/class/net/eth0/statistics/rx_packets");
        if (ifs) std::getline(ifs, rx_pkts);
      }
      std::cerr << "[DDS-STUCK] age=" << std::fixed << std::setprecision(1) << age_ms
                << "ms tid=" << tid << " wchan=" << wchan
                << " eth0_tx=" << tx_pkts << " eth0_rx=" << rx_pkts << "\n";
      std::ifstream ufs("/proc/self/net/udp");
      std::string line;
      while (std::getline(ufs, line)) {
        if (line.find("tx_queue") != std::string::npos) continue;
        std::istringstream iss(line);
        std::string sl, local, rem, st, queues;
        if (iss >> sl >> local >> rem >> st >> queues) {
          if (queues.size() > 9 && queues.rfind("00000000:", 0) != 0) {
            std::cerr << "  [UDP-TXQ] local=" << local << " rem=" << rem << " q=" << queues << "\n";
          }
        }
      }
    }
  }

  double max_write_ms() const { return max_write_ms_.load(); }
  uint64_t block_cnt() const { return block_cnt_.load(); }
  uint64_t overwritten_cnt() const {
    std::lock_guard<std::mutex> lk(mu_);
    return overwritten_cnt_;
  }
  uint64_t sent_cnt() const { return sent_cnt_.load(); }

  ~AsyncLowCmdPublisher() {
    if (running_.load()) {
      running_.store(false);
      cv_.notify_all();
      if (th_.joinable()) th_.join();
    }
  }

private:
  static double thread_cpu_ms() {
    timespec ts{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) * 1000.0 + static_cast<double>(ts.tv_nsec) * 1e-6;
  }

  void run() {
    write_tid_.store(syscall(SYS_gettid));
    double t_start = mono_now_s();
    while (true) {
      unitree_go::msg::dds_::LowCmd_ local{};
      {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [this]() { return has_pending_ || !running_.load(); });
        if (!has_pending_) break;
        local = latest_;
        has_pending_ = false;
      }
      if (!pub_) continue;
      double t0 = mono_now_s();
      double c0 = thread_cpu_ms();
      write_start_s_.store(t0);
      in_write_.store(true);
      pub_->write(local);
      in_write_.store(false);
      double dt_ms = (mono_now_s() - t0) * 1000.0;
      double cpu_ms = thread_cpu_ms() - c0;
      sent_cnt_.fetch_add(1);
      double prev_max = max_write_ms_.load();
      while (dt_ms > prev_max && !max_write_ms_.compare_exchange_weak(prev_max, dt_ms)) {}
      if (dt_ms > 20.0) {
        uint64_t bc = block_cnt_.fetch_add(1) + 1;
        uint64_t ow = overwritten_cnt();
        std::string tx_after = "?", rx_after = "?";
        {
          std::ifstream ifs("/sys/class/net/eth0/statistics/tx_packets");
          if (ifs) std::getline(ifs, tx_after);
        }
        {
          std::ifstream ifs("/sys/class/net/eth0/statistics/rx_packets");
          if (ifs) std::getline(ifs, rx_after);
        }
        std::cerr << "[DDS-BLOCK] t=" << std::fixed << std::setprecision(2) << (t0 - t_start)
                  << "s write=" << dt_ms << "ms cpu=" << cpu_ms
                  << "ms blocks=" << bc << " overwritten=" << ow
                  << " eth0_tx=" << tx_after << " eth0_rx=" << rx_after << "\n";
      }
    }
  }

  std::shared_ptr<BestEffortLowCmdWriter> pub_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  unitree_go::msg::dds_::LowCmd_ latest_{};
  bool has_pending_ = false;
  uint64_t overwritten_cnt_ = 0;
  std::atomic<bool> running_{false};
  std::atomic<bool> in_write_{false};
  std::atomic<bool> stuck_reported_{false};
  std::atomic<long> write_tid_{0};
  std::atomic<double> write_start_s_{0.0};
  std::atomic<double> max_write_ms_{0.0};
  std::atomic<uint64_t> block_cnt_{0};
  std::atomic<uint64_t> sent_cnt_{0};
  std::thread th_;
};
}  // namespace

int main(int argc, char** argv) {
  std::string iface = "eth0";
  std::string cfg_path = "model/deploy.yaml";
  std::string bin_path = "model/policy.mlp.bin";
  std::string vec_path = "model/verify_vectors.bin";
  std::string dev_ip = "192.168.123.111";
  std::string log_dir = "logs";
  bool dry_run = false;
  bool verify_only = false;
  bool skip_prone_check = false;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--iface" && i + 1 < argc) iface = argv[++i];
    else if (a == "--config" && i + 1 < argc) cfg_path = argv[++i];
    else if (a == "--model" && i + 1 < argc) bin_path = argv[++i];
    else if (a == "--verify" && i + 1 < argc) vec_path = argv[++i];
    else if (a == "--dev-ip" && i + 1 < argc) dev_ip = argv[++i];
    else if (a == "--log-dir" && i + 1 < argc) log_dir = argv[++i];
    else if (a == "--dry-run") dry_run = true;
    else if (a == "--verify-only") verify_only = true;
    else if (a == "--skip-prone-check") skip_prone_check = true;
  }

  DeployConfig cfg = load_deploy_config(cfg_path);
  EigenMlpPolicy policy;
  policy.load(bin_path);
  if (policy.in_dim() != 275 || policy.out_dim() != 12) {
    std::cerr << "[FATAL] MLP dims mismatch: " << policy.in_dim() << " -> " << policy.out_dim() << "\n";
    return 1;
  }
  float max_err = policy.verify_vectors(vec_path);
  std::array<float, 275> dummy_obs{};
  std::array<float, 12> dummy_act{};
  double t0 = mono_now_s();
  for (int i = 0; i < 200; ++i) policy.infer(dummy_obs.data(), dummy_act.data());
  double avg_us = (mono_now_s() - t0) * 1e6 / 200.0;
  std::cout << "[SELF-CHECK] Eigen3 MLP vs ONNX max_abs_err=" << max_err
            << " | avg_infer=" << std::fixed << std::setprecision(1) << avg_us << " us\n";
  if (max_err > 1e-4f) {
    std::cerr << "[FATAL] Numerical parity check failed (>1e-4)!\n";
    return 1;
  }
  if (verify_only) return 0;

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  mkdir(log_dir.c_str(), 0755);

  ChannelFactory::Instance()->Init(0, iface);

  std::mutex state_mu;
  unitree_go::msg::dds_::LowState_ latest_st{};
  double last_state_mono = 0.0;
  std::atomic<bool> has_state{false};

  auto sub = std::make_shared<ChannelSubscriber<unitree_go::msg::dds_::LowState_>>("rt/lowstate");
  sub->InitChannel([&](const void* msg) {
    std::lock_guard<std::mutex> lk(state_mu);
    latest_st = *static_cast<const unitree_go::msg::dds_::LowState_*>(msg);
    last_state_mono = mono_now_s();
    has_state.store(true);
  }, 1);

  std::cout << "[INIT] 等待 Go2 rt/lowstate (" << iface << ")...\n";
  for (int i = 0; i < 100 && !has_state.load() && g_sig_count.load() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!has_state.load()) {
    std::cerr << "[FATAL] 5秒内未收到 rt/lowstate，退出。\n";
    return 2;
  }

  std::shared_ptr<BestEffortLowCmdWriter> pub;
  AsyncLowCmdPublisher async_pub;
  if (!dry_run) {
    unitree_go::msg::dds_::LowState_ st0{};
    { std::lock_guard<std::mutex> lk(state_mu); st0 = latest_st; }
    if (!skip_prone_check) {
      int calves[4] = {2, 5, 8, 11};
      for (int idx : calves) {
        if (st0.motor_state()[idx].q() > -2.15f) {
          std::cerr << "[ABORT] 实机模式启动互锁拦截：calf[" << idx << "]="
                    << st0.motor_state()[idx].q() << " > -2.15 rad（未趴地），严禁空中释放原厂运控！\n";
          return 3;
        }
      }
    }
    MotionSwitcherClient msc;
    msc.SetTimeout(5.0f);
    msc.Init();
    std::string form, name;
    msc.CheckMode(form, name);
    if (!name.empty()) {
      std::cout << "[INIT] 当前原厂服务 '" << name << "' 正在运行，执行 ReleaseMode()...\n";
      int32_t ret = msc.ReleaseMode();
      std::this_thread::sleep_for(std::chrono::milliseconds(800));
      form.clear(); name.clear();
      msc.CheckMode(form, name);
      if (ret != 0 || !name.empty()) {
        std::cerr << "[FATAL] ReleaseMode 失败 (ret=" << ret << ", active='" << name << "')，拒绝发底层指令！\n";
        return 4;
      }
    }
    pub = std::make_shared<BestEffortLowCmdWriter>();
    if (!pub->init_on_domain(0)) {
      std::cerr << "[FATAL] 无法获取 Domain 0 参与者创建 BEST_EFFORT rt/lowcmd Writer！\n";
      return 5;
    }
    int32_t matched = 0;
    for (int i = 0; i < 20; ++i) {
      matched = pub->matched_count();
      if (matched > 0) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (matched <= 0) {
      std::cerr << "[WARN] rt/lowcmd BEST_EFFORT Writer 1s 内未匹配到订阅端，请检查网线与 Go2 状态。\n";
    }
    async_pub.start(pub);
    std::cout << "[INIT] 原厂运控已释放 | rt/lowcmd=BEST_EFFORT+KEEP_LAST(1)+异步线程 (matched="
              << matched << ")，进入 PASSIVE(Damp) 待命态。L2+A 缓起 | START 切RL | L2+X 缓趴 | L2+B 急停。\n";
  } else {
    std::cout << "[DRY-RUN] 只读零使能模式：不释放原厂运控、不发送 rt/lowcmd。\n";
  }

  UdpGateway udp;
  if (!udp.open(19001, dev_ip, 19002)) {
    std::cerr << "[WARN] UDP 端口 19001 绑定失败，仅保留遥控器通道。\n";
  }

  std::ostringstream log_name;
  log_name << log_dir << "/flight_" << (dry_run ? "dryrun_" : "real_")
           << static_cast<long long>(mono_now_s()) << ".csv";
  FlightRecorder recorder;
  recorder.start(log_name.str());
  std::cout << "[LOG] 黑盒飞行记录仪已开启: " << log_name.str() << "\n";

  unitree_go::msg::dds_::LowCmd_ low_cmd{};
  init_low_cmd(low_cmd);
  FsmState fsm = FsmState::PASSIVE;
  ObsHistory5 hist;
  LegContactOdom odom;
  {
    std::lock_guard<std::mutex> lk(state_mu);
    odom.reset(yaw_from_quat_wxyz(latest_st.imu_state().quaternion()));
  }

  std::array<float, 12> interp_start_q{}, prev_act{}, prev_q_des = cfg.default_leg_q, q_cmd_now = cfg.default_leg_q;
  std::array<float, 12> rl_blend_start_q = cfg.default_leg_q;
  double state_enter_s = mono_now_s();
  bool stand_settled = false;
  bool exit_after_sit = false;

  UdpCmdPacket last_udp{};
  double last_udp_mono = -10.0;
  uint32_t last_udp_mode_seq = 0;
  uint32_t telem_seq = 0;
  float smooth_vx = 0.0f, smooth_vy = 0.0f, smooth_wz = 0.0f;
  float gait_phase = 0.0f;

  double start_mono = mono_now_s();
  double prev_loop_s = start_mono;
  double dt_window_max_ms = 0.0;
  double dt_global_max_ms = 0.0;
  double last_print_s = start_mono;
  double last_work_ms = 0.0, last_submit_ms = 0.0, last_print_ms = 0.0;
  uint64_t tick = 0;

  constexpr double kLoopDt = 0.002;
  double next_wake_s = mono_now_s();

  while (true) {
    next_wake_s += kLoopDt;
    double sleep_t0 = mono_now_s();
    double sleep_s = next_wake_s - sleep_t0;
    if (sleep_s > 0.0) {
      timespec req{0, static_cast<long>(sleep_s * 1e9)};
      clock_nanosleep(CLOCK_MONOTONIC, 0, &req, nullptr);
    } else if (sleep_s < -0.02) {
      next_wake_s = sleep_t0;
    }

    double now_s = mono_now_s();
    double actual_sleep_ms = (now_s - sleep_t0) * 1000.0;
    double loop_dt_ms = (now_s - prev_loop_s) * 1000.0;
    prev_loop_s = now_s;
    if (tick > 5) {
      dt_window_max_ms = std::max(dt_window_max_ms, loop_dt_ms);
      dt_global_max_ms = std::max(dt_global_max_ms, loop_dt_ms);
      if (loop_dt_ms > 20.0) {
        std::ostringstream js;
        js << "[JITTER] t=" << std::fixed << std::setprecision(2) << (now_s - start_mono)
           << "s dt=" << loop_dt_ms << "ms (prev_work=" << last_work_ms
           << " submit=" << last_submit_ms << " print=" << last_print_ms
           << " sleep=" << actual_sleep_ms << "ms req=" << (sleep_s * 1000.0) << "ms)";
        std::cerr << js.str() << "\n";
      }
    }
    double work_t0 = now_s;

    unitree_go::msg::dds_::LowState_ st{};
    double st_age_s = 0.0;
    {
      std::lock_guard<std::mutex> lk(state_mu);
      st = latest_st;
      st_age_s = now_s - last_state_mono;
    }

    std::array<float, 4> quat = st.imu_state().quaternion();
    std::array<float, 3> gyro = st.imu_state().gyroscope();
    std::array<float, 3> g_proj{};
    bool imu_ok = projected_gravity_wxyz(quat, g_proj);
    float tilt_deg = imu_ok ? (std::acos(clampf(-g_proj[2], -1.0f, 1.0f)) * 57.2957795f) : 90.0f;

    std::array<float, 12> q_leg{}, dq_leg{}, tau_est{};
    int max_temp = -100;
    for (int i = 0; i < 12; ++i) {
      q_leg[i] = st.motor_state()[i].q();
      dq_leg[i] = st.motor_state()[i].dq();
      tau_est[i] = st.motor_state()[i].tau_est();
      max_temp = std::max(max_temp, static_cast<int>(st.motor_state()[i].temperature()));
    }
    int soc = static_cast<int>(st.bms_state().soc());
    float power_v = st.power_v();
    std::array<int16_t, 4> foot_force = st.foot_force();
    RemoteState rem = decode_unitree_remote(st.wireless_remote());
    odom.update(quat, gyro, q_leg, dq_leg, foot_force, static_cast<float>(kLoopDt));

    UdpCmdPacket pkt{};
    uint32_t udp_mode_req = 0;
    if (udp.poll_cmd(pkt)) {
      last_udp = pkt;
      last_udp_mono = now_s;
      if (pkt.mode_cmd != 0 && pkt.seq != last_udp_mode_seq) {
        udp_mode_req = pkt.mode_cmd;
        last_udp_mode_seq = pkt.seq;
      }
    }

    int sigs = g_sig_count.load();
    if (sigs >= 2 || (sigs == 1 && (dry_run || fsm == FsmState::PASSIVE || fsm == FsmState::ESTOP))) {
      if (!dry_run && pub) {
        fill_damp_cmd(low_cmd, cfg.passive_damp_kd);
        low_cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&low_cmd), (sizeof(low_cmd) >> 2) - 1);
        async_pub.stop_and_flush(low_cmd);
      }
      break;
    }
    if (sigs == 1 && !exit_after_sit && (fsm == FsmState::FIX_STAND || fsm == FsmState::RL_ACTIVE)) {
      std::cout << "\n[SAFE-EXIT] 捕获 Ctrl+C，先执行 2.0s SitDown 缓趴保护机械臂后再退出（双击 Ctrl+C 立即 Damp）...\n";
      fsm = FsmState::SIT_DOWN;
      interp_start_q = q_cmd_now;
      state_enter_s = now_s;
      exit_after_sit = true;
    }

    bool estop_hit = (rem.l2() && rem.b()) || (udp_mode_req == 5);
    if (!dry_run && (estop_hit || !imu_ok || st_age_s > 0.20 ||
                     (fsm != FsmState::PASSIVE && fsm != FsmState::ESTOP && tilt_deg > cfg.estop_tilt_deg))) {
      if (fsm != FsmState::ESTOP) {
        std::cerr << "[ESTOP] 触发硬急停！tilt=" << tilt_deg << "deg st_age=" << st_age_s << "s\n";
      }
      fsm = FsmState::ESTOP;
      state_enter_s = now_s;
    }

    bool soft_guard_trip = (!dry_run) && (fsm == FsmState::FIX_STAND || fsm == FsmState::RL_ACTIVE) &&
                           (max_temp >= cfg.max_motor_temp_c ||
                            (soc > 0 && soc <= cfg.min_battery_soc_pct) ||
                            (power_v > 5.0f && power_v < cfg.min_bus_voltage_v));
    if (soft_guard_trip) {
      std::cerr << "[GUARD] 触发软保护退场（temp=" << max_temp << "C soc=" << soc
                << "% V=" << power_v << "V），切入 SitDown 缓趴...\n";
      fsm = FsmState::SIT_DOWN;
      interp_start_q = q_cmd_now;
      state_enter_s = now_s;
    }

    if (fsm == FsmState::PASSIVE || fsm == FsmState::ESTOP) {
      if (fsm == FsmState::ESTOP && !estop_hit && (now_s - state_enter_s) > 1.0) fsm = FsmState::PASSIVE;
      if (fsm == FsmState::PASSIVE && ((rem.l2() && rem.a()) || udp_mode_req == 2)) {
        fsm = FsmState::FIX_STAND;
        interp_start_q = q_leg;
        state_enter_s = now_s;
        stand_settled = false;
        std::cout << "[FSM] PASSIVE -> FIX_STAND (" << cfg.fix_stand_duration_s << "s 缓起)\n";
      }
    } else if (fsm == FsmState::FIX_STAND) {
      if ((rem.l2() && rem.x()) || udp_mode_req == 4) {
        fsm = FsmState::SIT_DOWN;
        interp_start_q = q_cmd_now;
        state_enter_s = now_s;
        std::cout << "[FSM] FIX_STAND -> SIT_DOWN\n";
      } else if (stand_settled && (rem.start() || udp_mode_req == 3)) {
        fsm = FsmState::RL_ACTIVE;
        state_enter_s = now_s;
        rl_blend_start_q = q_cmd_now;  // 关键修复：衔接上一帧 PD 目标角，避免撤回误差导致瞬间掉力后坐
        prev_act.fill(0.0f);
        prev_q_des = cfg.default_leg_q;
        gait_phase = 0.0f;
        hist.clear();
        std::cout << "[FSM] FIX_STAND -> RL_ACTIVE (0.5s 平滑混合)\n";
      }
    } else if (fsm == FsmState::RL_ACTIVE) {
      if ((rem.l2() && rem.x()) || udp_mode_req == 4) {
        fsm = FsmState::SIT_DOWN;
        interp_start_q = q_cmd_now;
        state_enter_s = now_s;
        std::cout << "[FSM] RL_ACTIVE -> SIT_DOWN\n";
      } else if (udp_mode_req == 2) {
        fsm = FsmState::FIX_STAND;
        interp_start_q = q_cmd_now;
        state_enter_s = now_s;
        stand_settled = false;
      }
    }

    float target_vx = 0.0f, target_vy = 0.0f, target_wz = 0.0f;
    float cmd_pitch = cfg.default_body_pitch_rad, cmd_h = cfg.default_base_height_m;
    bool rem_moving = (std::fabs(rem.ly) >= 0.08f || std::fabs(rem.lx) >= 0.08f || std::fabs(rem.rx) >= 0.08f);
    if (rem_moving) {
      target_vx = map_stick_vx(rem.ly);
      target_vy = map_stick_sym(-rem.lx, 0.28f);
      target_wz = map_stick_sym(-rem.rx, 0.55f);
    } else if ((now_s - last_udp_mono) * 1000.0 <= static_cast<double>(cfg.cmd_watchdog_timeout_ms)) {
      target_vx = clampf(last_udp.vx, -0.40f, 0.55f);
      target_vy = clampf(last_udp.vy, -0.30f, 0.30f);
      target_wz = clampf(last_udp.wz, -0.70f, 0.70f);
      if (!cfg.lock_pitch_and_height) {
        cmd_pitch = clampf(last_udp.body_pitch, -0.25f, 0.38f);
        cmd_h = clampf(last_udp.base_height, 0.22f, 0.34f);
      }
    }
    if (fsm == FsmState::RL_ACTIVE || dry_run) {
      float dvx = (std::fabs(target_vx) < std::fabs(smooth_vx) || target_vx * smooth_vx < 0.0f) ? 0.80f : 0.40f;
      float dvy = (std::fabs(target_vy) < std::fabs(smooth_vy) || target_vy * smooth_vy < 0.0f) ? 0.80f : 0.40f;
      float dwz = 1.20f;
      smooth_vx = slew_toward(smooth_vx, target_vx, dvx * static_cast<float>(kLoopDt));
      smooth_vy = slew_toward(smooth_vy, target_vy, dvy * static_cast<float>(kLoopDt));
      smooth_wz = slew_toward(smooth_wz, target_wz, dwz * static_cast<float>(kLoopDt));
    } else {
      smooth_vx = 0.0f;
      smooth_vy = 0.0f;
      smooth_wz = 0.0f;
    }
    float cmd_vx = smooth_vx, cmd_vy = smooth_vy, cmd_wz = smooth_wz;

    bool policy_tick = (tick % 10 == 0);
    if (policy_tick && (fsm == FsmState::RL_ACTIVE || dry_run)) {
      std::array<float, 55> frame55{};
      std::array<float, 275> obs275{};
      std::array<float, 12> raw_act{}, clipped_act{}, next_q{};
      float cmd_norm = std::sqrt(cmd_vx * cmd_vx + cmd_vy * cmd_vy + cmd_wz * cmd_wz);
      float g_sin = 0.0f, g_cos = 0.0f;
      if (cfg.gait_clock_enabled && cmd_norm >= cfg.gait_zero_cmd_threshold) {
        gait_phase = std::fmod(gait_phase + cfg.gait_freq_hz * 0.02f, 1.0f);
        float ang = 6.283185307179586f * gait_phase;
        g_sin = std::sin(ang);
        g_cos = std::cos(ang);
      }
      bool ok = build_obs_55(cfg, gyro, g_proj, {cmd_vx, cmd_vy, cmd_wz, cmd_pitch, cmd_h},
                             q_leg, dq_leg, prev_act, g_sin, g_cos, frame55);
      if (ok) {
        hist.push(frame55, obs275);
        policy.infer(obs275.data(), raw_act.data());
        ok = decode_action(cfg, raw_act, prev_q_des, clipped_act, next_q);
      }
      if (!ok && !dry_run) {
        std::cerr << "[ESTOP] 观测或策略输出 NaN，立即切 Damp！\n";
        fsm = FsmState::ESTOP;
        state_enter_s = now_s;
      } else if (ok) {
        prev_act = clipped_act;
        prev_q_des = next_q;
      }
    }

    if (fsm == FsmState::PASSIVE || fsm == FsmState::ESTOP) {
      fill_damp_cmd(low_cmd, cfg.passive_damp_kd);
      q_cmd_now = q_leg;
    } else if (fsm == FsmState::FIX_STAND) {
      float alpha = clampf(static_cast<float>((now_s - state_enter_s) / cfg.fix_stand_duration_s), 0.0f, 1.0f);
      for (int i = 0; i < 12; ++i) q_cmd_now[i] = (1.0f - alpha) * interp_start_q[i] + alpha * cfg.default_leg_q[i];
      if (alpha >= 1.0f) stand_settled = true;
      std::array<float, 12> stand_kp, stand_kd;
      stand_kp.fill(60.0f);
      stand_kd.fill(2.0f);
      fill_pos_cmd(low_cmd, q_cmd_now, stand_kp, stand_kd);
    } else if (fsm == FsmState::RL_ACTIVE) {
      float b = clampf(static_cast<float>((now_s - state_enter_s) / cfg.rl_blend_duration_s), 0.0f, 1.0f);
      for (int i = 0; i < 12; ++i) q_cmd_now[i] = (1.0f - b) * rl_blend_start_q[i] + b * prev_q_des[i];
      fill_pos_cmd(low_cmd, q_cmd_now, cfg.kp, cfg.kd);
    } else if (fsm == FsmState::SIT_DOWN) {
      float alpha = clampf(static_cast<float>((now_s - state_enter_s) / cfg.sit_down_duration_s), 0.0f, 1.0f);
      for (int i = 0; i < 12; ++i) q_cmd_now[i] = (1.0f - alpha) * interp_start_q[i] + alpha * cfg.prone_leg_q[i];
      std::array<float, 12> sit_kp, sit_kd;
      sit_kp.fill(35.0f);
      sit_kd.fill(2.0f);
      fill_pos_cmd(low_cmd, q_cmd_now, sit_kp, sit_kd);
      if (alpha >= 1.0f) {
        fsm = FsmState::PASSIVE;
        state_enter_s = now_s;
        std::cout << "[FSM] SIT_DOWN 完成 -> PASSIVE(Damp)\n";
        if (exit_after_sit) {
          fill_damp_cmd(low_cmd, cfg.passive_damp_kd);
          if (!dry_run && pub) {
            low_cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&low_cmd), (sizeof(low_cmd) >> 2) - 1);
            async_pub.stop_and_flush(low_cmd);
          }
          break;
        }
      }
    }

    double sub_t0 = mono_now_s();
    if (!dry_run && pub) {
      async_pub.check_stuck_diagnostic(sub_t0);
      low_cmd.crc() = crc32_core(reinterpret_cast<uint32_t*>(&low_cmd), (sizeof(low_cmd) >> 2) - 1);
      async_pub.submit(low_cmd);
    }
    last_submit_ms = (mono_now_s() - sub_t0) * 1000.0;

    if (policy_tick) {
      std::ostringstream ss;
      ss << std::fixed << std::setprecision(4)
         << (now_s - start_mono) << ',' << static_cast<uint32_t>(fsm) << ','
         << dt_window_max_ms << ',' << max_temp << ',' << soc << ',' << power_v << ','
         << tilt_deg << ',' << cmd_vx << ',' << cmd_vy << ',' << cmd_wz << ','
         << odom.x << ',' << odom.y << ',' << odom.yaw << ',' << odom.vx_body << ',' << odom.vy_body << ','
         << foot_force[0] << ',' << foot_force[1] << ',' << foot_force[2] << ',' << foot_force[3];
      for (int i = 0; i < 12; ++i) ss << ',' << q_leg[i];
      for (int i = 0; i < 12; ++i) ss << ',' << q_cmd_now[i];
      for (int i = 0; i < 12; ++i) ss << ',' << tau_est[i];
      recorder.push_line(ss.str());

      if ((tick / 10) % 2 == 0) {
        UdpTelemetryPacket tp{};
        std::memcpy(tp.magic, "GRLT", 4);
        tp.seq = ++telem_seq;
        tp.fsm_state = static_cast<uint32_t>(fsm);
        tp.mono_s = static_cast<float>(now_s - start_mono);
        tp.max_temp_c = static_cast<float>(max_temp);
        tp.soc_pct = static_cast<float>(soc);
        tp.power_v = power_v;
        tp.tilt_deg = tilt_deg;
        tp.loop_dt_max_ms = static_cast<float>(dt_window_max_ms);
        tp.odom_x = odom.x; tp.odom_y = odom.y; tp.odom_yaw = odom.yaw;
        tp.odom_vx = odom.vx_body; tp.odom_vy = odom.vy_body;
        tp.cmd_vx = cmd_vx; tp.cmd_vy = cmd_vy; tp.cmd_wz = cmd_wz;
        for (int i = 0; i < 12; ++i) { tp.q[i] = q_leg[i]; tp.tau[i] = tau_est[i]; }
        for (int i = 0; i < 4; ++i) tp.foot_force[i] = foot_force[i];
        udp.send_telemetry(tp);
      }
      dt_window_max_ms = 0.0;
    }

    if (now_s - last_print_s >= 0.5) {
      last_print_s = now_s;
      double pt0 = mono_now_s();
      std::printf("[%s%s] dt_max=%.2fms T=%dC SOC=%d%% V=%.2fV tilt=%.1f° g=(%+.2f,%+.2f,%+.2f) "
                  "cmd=(%+.2f,%+.2f,%+.2f) ph=%.2f rem=(ly=%+.2f,lx=%+.2f,rx=%+.2f,btn=0x%04x) "
                  "FR=(%+.2f,%+.2f,%+.2f) FL=(%+.2f,%+.2f,%+.2f) RR=(%+.2f,%+.2f,%+.2f) RL=(%+.2f,%+.2f,%+.2f)\n",
                  dry_run ? "DRY/" : "", fsm_name(fsm), dt_global_max_ms, max_temp, soc, power_v, tilt_deg,
                  g_proj[0], g_proj[1], g_proj[2], cmd_vx, cmd_vy, cmd_wz, gait_phase,
                  rem.ly, rem.lx, rem.rx, rem.btn,
                  q_leg[0], q_leg[1], q_leg[2], q_leg[3], q_leg[4], q_leg[5],
                  q_leg[6], q_leg[7], q_leg[8], q_leg[9], q_leg[10], q_leg[11]);
      std::fflush(stdout);
      last_print_ms = (mono_now_s() - pt0) * 1000.0;
    } else {
      last_print_ms = 0.0;
    }
    last_work_ms = (mono_now_s() - work_t0) * 1000.0;
    ++tick;
  }

  recorder.stop();
  std::cout << "[EXIT] 安全退出完成 | loop dt_max=" << std::fixed << std::setprecision(2) << dt_global_max_ms
            << "ms | dds_sent=" << async_pub.sent_cnt()
            << " dds_write_max=" << async_pub.max_write_ms()
            << "ms dds_blocks(>20ms)=" << async_pub.block_cnt()
            << " overwritten=" << async_pub.overwritten_cnt() << "\n";
  return 0;
}
