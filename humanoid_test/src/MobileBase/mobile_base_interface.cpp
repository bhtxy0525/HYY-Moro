#include "mobile_base_interface.h"
namespace HYYRobotBase
{
    int DiffBaseConnect(std::string ip, int port)
    {
        const char *connect_ip = ip.c_str();
        int ret = ClientCreate(connect_ip, port, "DiffBaseControl");
        if (0 != ret)
        {
            std::cout << "ClientCreate failure, err = " << ret << std::endl;
            return ret;
        }
        return 0;
    }
    int OmniBaseConnect(std::string ip, int port)
    {
        const char *connect_ip = ip.c_str();
        int ret = ClientCreate(connect_ip, port, "OmniBaseControl");
        if (0 != ret)
        {
            std::cout << "ClientCreate failure, err = " << ret << std::endl;
            return ret;
        }
        return 0;
    }
    int DiffBaseClose()
    {
        SocketClose("DiffBaseControl");
        return 0;
    }
    int OmniBaseClose()
    {
        SocketClose("OmniBaseControl");
        return 0;
    }
    int DiffSpeed(double *cmd_vel)
    {
        std::stringstream cmd_vel_;
        cmd_vel_ << cmd_vel[0] << "," << cmd_vel[1] << "\n";
        std::string message_str = cmd_vel_.str();
        const char *message_data = message_str.c_str();
        int status = SocketSendString(message_data, "DiffBaseControl");
        if (status <= 0)
        {
            std::cout << "SocketSendString failure, err = " << status << std::endl;
            return status;
        }
        return 0;
    }
    int OmniSpeed(double *cmd_vel)
    {
        std::stringstream cmd_vel_;
        cmd_vel_ << cmd_vel[0] << "," << cmd_vel[1] << "," << cmd_vel[2] << "\n";
        std::string message_str = cmd_vel_.str();
        const char *message_data = message_str.c_str();
        int status = SocketSendString(message_data, "OmniBaseControl");
        if (status <= 0)
        {
            std::cout << "SocketSendString failure, err = " << status << std::endl;
            return status;
        }
        return 0;
    }
}