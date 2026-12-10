#include "HYYRobotInterface.h"
#include "mobile_base_interface.h"
using namespace HYYRobotBase;
int MobileBaseDemo()
{
    std::string ip = "192.168.6.120";

    int port = 8888;
    if (0 != OmniBaseConnect(ip, port))
    {
        return -1;
    }
    double cmd_vel[3] = {0.02, 0.0, 0.0};
    double cmd_vel_reverse[3] = {-0.02, 0.0, 0.0};
    RTimer timer;
    initUserTimer(&timer, 0, 50);

    long cnt = 0;
    bool flag = true;
    std::cout << "[INFO]: connect sucess, begin speed mode test..." << std::endl;

    OmniSpeed(cmd_vel);
    Rsleep(5000);
    OmniSpeed(cmd_vel_reverse);
    Rsleep(5000);
    OmniBaseClose();
    return 0;
}