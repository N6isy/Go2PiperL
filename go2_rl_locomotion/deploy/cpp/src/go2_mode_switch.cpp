#include <atomic>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

using namespace unitree::robot;
using namespace unitree::robot::b2;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "Usage: " << argv[0] << " <iface:eth0> <check|release|select-normal> [--force]\n";
    return 2;
  }
  std::string iface = argv[1];
  std::string action = argv[2];
  bool force = (argc >= 4 && std::string(argv[3]) == "--force");

  ChannelFactory::Instance()->Init(0, iface);

  std::atomic<bool> got_state{false};
  unitree_go::msg::dds_::LowState_ st{};
  auto sub = std::make_shared<ChannelSubscriber<unitree_go::msg::dds_::LowState_>>("rt/lowstate");
  sub->InitChannel([&](const void* msg) {
    st = *static_cast<const unitree_go::msg::dds_::LowState_*>(msg);
    got_state.store(true);
  }, 1);

  MotionSwitcherClient msc;
  msc.SetTimeout(5.0f);
  msc.Init();

  std::string form, name;
  int32_t ret = msc.CheckMode(form, name);
  std::cout << "[CheckMode] ret=" << ret << " form='" << form << "' name='" << name << "'\n";

  if (action == "check") {
    for (int i = 0; i < 20 && !got_state.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (got_state.load()) {
      std::cout << "[LowState] calf_q=[" << st.motor_state()[2].q() << ", " << st.motor_state()[5].q()
                << ", " << st.motor_state()[8].q() << ", " << st.motor_state()[11].q()
                << "] soc=" << int(st.bms_state().soc()) << "% power_v=" << st.power_v() << "V\n";
    }
    return ret == 0 ? 0 : 1;
  }

  if (action == "release") {
    if (!force) {
      for (int i = 0; i < 40 && !got_state.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
      if (!got_state.load()) {
        std::cerr << "[ABORT] 未收到 rt/lowstate，拒绝释放原厂运控！\n";
        return 3;
      }
      int calves[4] = {2, 5, 8, 11};
      for (int idx : calves) {
        if (st.motor_state()[idx].q() > -2.15f) {
          std::cerr << "[ABORT] 检测到机器狗未处于趴地姿态（calf[" << idx << "]="
                    << st.motor_state()[idx].q() << " > -2.15 rad），严禁站立态释放运控！\n";
          return 4;
        }
      }
    }
    ret = msc.ReleaseMode();
    std::cout << "[ReleaseMode] ret=" << ret << "\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    form.clear(); name.clear();
    msc.CheckMode(form, name);
    std::cout << "[Verify] form='" << form << "' name='" << name << "'\n";
    return (ret == 0 && name.empty()) ? 0 : 1;
  }

  if (action == "select-normal") {
    ret = msc.SelectMode("normal");
    std::cout << "[SelectMode(normal)] ret=" << ret << "\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
    form.clear(); name.clear();
    msc.CheckMode(form, name);
    std::cout << "[Verify] form='" << form << "' name='" << name << "'\n";
    return (ret == 0 && !name.empty()) ? 0 : 1;
  }

  std::cerr << "Unknown action: " << action << "\n";
  return 2;
}
