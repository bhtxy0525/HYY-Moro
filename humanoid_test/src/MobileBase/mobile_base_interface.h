#include <stdio.h>
#include <iostream>
#include <string>
#include <sstream>
#include <thread>
#include "HYYRobotInterface.h"
namespace HYYRobotBase
{
    /**
     * @brief 差速底盘通讯连接
     * @param ip ip地址
     * @param port 端口号
     * @return int 0：正常，其他：异常
     */
    int DiffBaseConnect(std::string ip, int port);
    /**
     * @brief 断开差速底盘通讯
     * @return int 0：正常，其他：异常
     */
    int DiffBaseClose();
    /**
     * @brief 全向底盘通讯连接
     * @param ip ip地址
     * @param port 端口号
     * @return int 0：正常，其他：异常
     */
    int OmniBaseConnect(std::string ip, int port);
    /**
     * @brief 断开全向底盘通讯
     * @return int 0：正常，其他：异常
     */
    int OmniBaseClose();
    /**
     * @brief 差速底盘线速度控制
     * @param cmd_vel X向线速度m/s；绕Z角速度rad/s
     * @return int 0：正常，其他：异常
     */
    int DiffSpeed(double *cmd_vel);
    /**
     * @brief 全向底盘速度控制
     * @param cmd_vel X向线速度m/s；Y向线速度m/s；绕Z角速度rad/s
     * @return int 0：正常，其他：异常
     */
    int OmniSpeed(double *cmd_vel);
}