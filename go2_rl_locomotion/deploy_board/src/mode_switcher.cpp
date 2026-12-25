#include <iostream>
#include <string>
#include <unistd.h>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

using namespace unitree::robot;
using namespace unitree::robot::b2;

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <iface:eth0> <status|release|normal>\n";
        return 2;
    }
    std::string iface = argv[1];
    std::string cmd = argv[2];
    ChannelFactory::Instance()->Init(0, iface);

    MotionSwitcherClient msc;
    msc.SetTimeout(5.0f);
    msc.Init();

    auto print_status = [&]() -> int {
        std::string form, name;
        int32_t ret = msc.CheckMode(form, name);
        std::cout << "CheckMode ret=" << ret << " form='" << form << "' name='" << name << "'\n";
        return ret;
    };

    if (cmd == "status") {
        return print_status() == 0 ? 0 : 1;
    } else if (cmd == "release") {
        for (int k = 0; k < 5; ++k) {
            std::string form, name;
            msc.CheckMode(form, name);
            if (name.empty()) {
                std::cout << "[OK] Motion mode already released.\n";
                return 0;
            }
            int32_t ret = msc.ReleaseMode();
            std::cout << "[TRY " << (k + 1) << "] ReleaseMode ret=" << ret << " (was '" << name << "')\n";
            usleep(600000);
        }
        return print_status() == 0 ? 0 : 1;
    } else if (cmd == "normal") {
        int32_t ret = msc.SelectMode("normal");
        std::cout << "SelectMode('normal') ret=" << ret << "\n";
        usleep(800000);
        print_status();
        return ret == 0 ? 0 : 1;
    }
    std::cerr << "Unknown command: " << cmd << "\n";
    return 2;
}
