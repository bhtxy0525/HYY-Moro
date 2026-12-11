
/**
 * @file fdcc_psg_experiment.cpp
 * @brief Experiment 3: Workspace recovery comparison with selectable drag/trajectory interaction
 *
 * Recovery modes:
 *   1. Fixed-base: mobile base remains stationary
 *   2. Reactive: trigger recovery from current workspace margin
 *   3. PSG-FDCC: trigger recovery from predicted workspace margin
 *
 * Control architecture:
 *   1. Upper-body FDCC: 1 kHz
 *   2. Recovery strategy and QP: 50 Hz (QP only when required)
 *   3. Mobile-base admittance: 50 Hz
 *
 * Workspace:
 *   Left/right arm: independent XYZ rectangular regions
 *   Reference frame: mobile-base frame
 *
 * QP:
 *   Solver: qpSWIFT
 *   Decision variables: 3 base recovery inputs + 12 slack variables
 *   Constraints: 12 workspace boundaries + 6 input bounds + 12 slack bounds
 */

#include "fdcc_hri_controller.h"

#include "HYYRobotInterface.h"
#include "mobile_base_interface.h"
#include "qpSWIFT.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <string>

using namespace HYYRobotBase;

namespace fdcc
{
    // 实验3的三种底盘恢复策略
    enum class RecoveryMode
    {
        FixedBase,
        Reactive,
        PSG
    };

    // 上肢运动模式：0=人工定点拖拽，1=双臂自动轨迹
    enum class InteractionMode
    {
        FixedPointDrag = 0,
        Trajectory = 1
    };

    constexpr double REACTIVE_TRIGGER_MARGIN = 0.01;   // Reactive触发裕度，单位m
    constexpr double REACTIVE_RELEASE_MARGIN = 0.03;   // Reactive退出裕度，单位m
    constexpr double REACTIVE_STOP_LINEAR_VEL = 0.01;  // 退出时底盘平移速度阈值，单位m/s
    constexpr double REACTIVE_STOP_ANGULAR_VEL = 0.01; // 退出时底盘偏航速度阈值，单位rad/s

    // ============================================================
    // 1. 实验参数
    // ============================================================

    // ------------------------------------------------------------
    // 1.1 左右臂XYZ工作空间边界
    // 坐标系：移动底盘坐标系 {b}，单位：m
    // ------------------------------------------------------------

    static const Vector3d LEFT_WS_MIN(0.2, 0.05, 0.55);
    static const Vector3d LEFT_WS_MAX(0.8, 0.3, 0.85);
    static const Vector3d RIGHT_WS_MIN(0.2, -0.5, 0.55);
    static const Vector3d RIGHT_WS_MAX(0.8, -0.05, 0.85);

    // ------------------------------------------------------------
    // 1.2 PSG预测参数
    // ------------------------------------------------------------

    constexpr double PSG_PREDICTION_HORIZON = 0.5; // 向未来预测多长时间，单位s
    constexpr double PSG_CONTROL_PERIOD = 0.02;    // PSG 多久计算一次预测和 QP，单位s， 50Hz
    constexpr double PSG_MU = 1e7;                 // QP松弛变量惩罚系数

    // 12个工作空间边界的预测安全裕度，单位m
    static const Eigen::Matrix<double, 12, 1> PSG_DELTA = Eigen::Matrix<double, 12, 1>::Constant(0.02);

    // QP恢复输入权重矩阵
    static const Eigen::Matrix3d PSG_W = Eigen::Matrix3d::Identity();

    // QP底盘恢复输入上下限：[Fx, Fy, Mz]，单位：N、N、Nm
    static const Vector3d BASE_INPUT_MIN(-20.0, -20.0, -5.0);
    static const Vector3d BASE_INPUT_MAX(20.0, 20.0, 5.0);

    // ------------------------------------------------------------
    // 1.3 底盘导纳参数
    // ------------------------------------------------------------

    static const Eigen::Matrix3d BASE_M_ADM = (Vector3d(7.5, 7.5, 12)).asDiagonal();
    static const Eigen::Matrix3d BASE_D_ADM = (Vector3d(24.0, 24.0, 40.0)).asDiagonal();

    // 底盘速度限幅：[vx, vy, wz]，单位：m/s、m/s、rad/s
    static const Vector3d BASE_VEL_LIMIT(0.5, 0.5, 0.10);

    // ------------------------------------------------------------
    // 1.4 底盘通信参数
    // ------------------------------------------------------------

    static const std::string BASE_IP = "192.168.6.120";
    constexpr int BASE_PORT = 8888;

    // ------------------------------------------------------------
    // 1.5 实验参数
    // ------------------------------------------------------------

    // 定点拖拽模式沿用原20 s时长；自动轨迹模式使用下方完整分段时间表。
    constexpr double FIXED_POINT_EXPERIMENT_TIME = 20.0;
    constexpr double TRAJECTORY_X_OFFSET = 0.25;                                                                                   // 双臂X正向终点偏移：+250 mm；X负向终点为-250 mm
    constexpr double TRAJECTORY_Y_OFFSET = 0.15;                                                                                   // 单臂Y方向运动幅度：150 mm
    constexpr double TRAJECTORY_MOVE_TIME = 3;                                                                                     // 常规运动段：2.5 s
    constexpr double TRAJECTORY_LONG_MOVE_TIME = 6.0;                                                                              // 双臂X负向500 mm：5 s
    constexpr double TRAJECTORY_DWELL_TIME = 2.0;                                                                                  // 每个指定终点停留2 s
    constexpr double TRAJECTORY_TOTAL_TIME = 6.0 * TRAJECTORY_MOVE_TIME + TRAJECTORY_LONG_MOVE_TIME + 6.0 * TRAJECTORY_DWELL_TIME; // 32 s
    constexpr int PSG_LOG_MAX_ROWS = 60000;
    constexpr int PSG_LOG_COLS = 98;

    // 现有CPP中已经实现的三组同步运动函数
    int CustomMoveA(robjoint *rjoint0, speed *rspeed0, robjoint *rjoint1, speed *rspeed1, robjoint *rjoint2, speed *rspeed2);

    // ============================================================
    // 2. 工作空间边界计算
    // ============================================================

    /**
     * @brief 检查工作空间边界和PSG参数
     * @return 0：参数有效；负数：参数未配置或不合法
     */
    static int validatePSGParameters()
    {
        if (!LEFT_WS_MIN.allFinite() || !LEFT_WS_MAX.allFinite() || !RIGHT_WS_MIN.allFinite() || !RIGHT_WS_MAX.allFinite())
            return -301;

        if ((LEFT_WS_MAX.array() <= LEFT_WS_MIN.array()).any() || (RIGHT_WS_MAX.array() <= RIGHT_WS_MIN.array()).any())
        {
            std::cerr << "PSG: workspace boundaries are not configured." << std::endl;
            std::cerr << "Please configure LEFT_WS_MIN/MAX and RIGHT_WS_MIN/MAX." << std::endl;
            return -301;
        }

        if (PSG_PREDICTION_HORIZON <= 0.0 || PSG_CONTROL_PERIOD <= 0.0 || PSG_MU <= 0.0 || !PSG_DELTA.allFinite() || (PSG_DELTA.array() < 0.0).any())
            return -302;

        if ((BASE_M_ADM.diagonal().array() <= 0.0).any() || (BASE_D_ADM.diagonal().array() <= 0.0).any())
            return -303;

        if ((BASE_INPUT_MAX.array() <= BASE_INPUT_MIN.array()).any() || (BASE_VEL_LIMIT.array() <= 0.0).any())
            return -304;

        return 0;
    }

    /**
     * @brief 计算12个工作空间边界函数
     * 边界排列顺序：
     * Left:  Xmax, Xmin, Ymax, Ymin, Zmax, Zmin
     * Right: Xmax, Xmin, Ymax, Ymin, Zmax, Zmin
     * h >= 0表示处于工作空间内部。
     */
    static Eigen::Matrix<double, 12, 1> computeWorkspaceMargins(const Eigen::Matrix<double, 6, 1> &z)
    {
        Eigen::Matrix<double, 12, 1> h = Eigen::Matrix<double, 12, 1>::Zero();

        for (int arm = 0; arm < 2; ++arm)
        {
            const Vector3d p = z.segment<3>(arm * 3);
            const Vector3d &p_min = (arm == 0) ? LEFT_WS_MIN : RIGHT_WS_MIN;
            const Vector3d &p_max = (arm == 0) ? LEFT_WS_MAX : RIGHT_WS_MAX;

            const int offset = arm * 6;

            h[offset + 0] = p_max.x() - p.x();
            h[offset + 1] = p.x() - p_min.x();
            h[offset + 2] = p_max.y() - p.y();
            h[offset + 3] = p.y() - p_min.y();
            h[offset + 4] = p_max.z() - p.z();
            h[offset + 5] = p.z() - p_min.z();
        }

        return h;
    }

    /**
     * @brief 计算第j个边界函数对任务状态z的梯度,后续预测末端运动时，利用梯度计算工作空间裕度将如何变化。
     * @param j 边界编号，0~11
     * @return 1x6边界梯度
     */
    static Eigen::Matrix<double, 1, 6> computeWorkspaceGradient(int j)
    {
        Eigen::Matrix<double, 1, 6> grad = Eigen::Matrix<double, 1, 6>::Zero();

        const int arm = j / 6;
        const int local_id = j % 6;
        const int offset = arm * 3;

        if (local_id == 0)
            grad(offset + 0) = -1.0;
        if (local_id == 1)
            grad(offset + 0) = 1.0;
        if (local_id == 2)
            grad(offset + 1) = -1.0;
        if (local_id == 3)
            grad(offset + 1) = 1.0;
        if (local_id == 4)
            grad(offset + 2) = -1.0;
        if (local_id == 5)
            grad(offset + 2) = 1.0;

        return grad;
    }

    // ============================================================
    // 3. PSG数据结构
    // ============================================================

    struct PSGResult
    {
        Eigen::Matrix<double, 6, 1> z_current = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 1> z_nominal = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 1> z_bar = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 1> z_corrected = Eigen::Matrix<double, 6, 1>::Zero();

        Eigen::Matrix<double, 12, 1> h_current = Eigen::Matrix<double, 12, 1>::Zero();
        Eigen::Matrix<double, 12, 1> h_nominal = Eigen::Matrix<double, 12, 1>::Zero();
        Eigen::Matrix<double, 12, 1> h_bar = Eigen::Matrix<double, 12, 1>::Zero();
        Eigen::Matrix<double, 12, 1> h_corrected = Eigen::Matrix<double, 12, 1>::Zero();
        Eigen::Matrix<double, 12, 1> slack = Eigen::Matrix<double, 12, 1>::Zero();

        Vector3d tau = Vector3d::Zero();

        Eigen::Matrix3d Ab = Eigen::Matrix3d::Identity();
        Eigen::Matrix3d Bb = Eigen::Matrix3d::Zero();

        double rho_current = 0.0;
        double rho_left = 0.0;
        double rho_right = 0.0;
        double rho_nominal = 0.0;
        double rho_bar = 0.0;
        double rho_corrected = 0.0;

        int qp_exit_code = -1;
    };

    // ============================================================
    // 4. 构造任务状态、Jacobian和底盘灵敏度矩阵
    // ============================================================

    /**
     * @brief 根据FDCC虚拟关节状态计算双臂任务状态及Jacobian
     */
    static int computeTaskStateAndJacobian(FDCCContext &sys, Eigen::Matrix<double, 6, 1> &z, Eigen::Matrix<double, 6, 17> &Jz, Vector17d &dq_active)
    {
        const pinocchio::SE3 T_left_base = fkineRelativeBase(sys.model, *sys.data, sys.qv, sys.idx.left_ee_frame_id);
        const pinocchio::SE3 T_right_base = fkineRelativeBase(sys.model, *sys.data, sys.qv, sys.idx.right_ee_frame_id);

        z.head<3>() = T_left_base.translation();
        z.tail<3>() = T_right_base.translation();

        const Eigen::MatrixXd J_left_full = jacobWorldAlignedFull(sys.model, *sys.data, sys.qv, sys.idx.left_ee_frame_id);
        const Eigen::MatrixXd J_right_full = jacobWorldAlignedFull(sys.model, *sys.data, sys.qv, sys.idx.right_ee_frame_id);

        Jz.setZero();

        for (int i = 0; i < 17; ++i)
        {
            Jz.block<3, 1>(0, i) = J_left_full.block<3, 1>(0, sys.idx.active_v_idx[i]);
            Jz.block<3, 1>(3, i) = J_right_full.block<3, 1>(0, sys.idx.active_v_idx[i]);
            dq_active[i] = sys.dqv[sys.idx.active_v_idx[i]];
        }

        if (!z.allFinite() || !Jz.allFinite() || !dq_active.allFinite())
            return -310;

        return 0;
    }
    /**
     * @brief 计算底盘平面运动对双臂工作空间状态的灵敏度矩阵
     * 底盘速度采用底盘坐标系表达：[vx, vy, wz]
     * p_dot_base = -v_base - wz * ez x p_base
     */
    static Eigen::Matrix<double, 6, 3> computeBaseSensitivity(const Eigen::Matrix<double, 6, 1> &z)
    {
        Eigen::Matrix<double, 6, 3> Gz = Eigen::Matrix<double, 6, 3>::Zero();

        const Vector3d p_left = z.head<3>();
        const Vector3d p_right = z.tail<3>();

        Gz.block<3, 3>(0, 0) << -1.0, 0.0, p_left.y(),
            0.0, -1.0, -p_left.x(),
            0.0, 0.0, 0.0;

        Gz.block<3, 3>(3, 0) << -1.0, 0.0, p_right.y(),
            0.0, -1.0, -p_right.x(),
            0.0, 0.0, 0.0;

        return Gz;
    }

    // ============================================================
    // 5. QP求解
    // ============================================================

    /**
     * @brief 使用qpSWIFT计算最小底盘恢复输入
     * 决策变量：x = [tau_x, tau_y, tau_yaw, epsilon_1 ... epsilon_12]
     * QP目标： min 0.5 * tau' * W * tau + 0.5 * mu * epsilon' * epsilon
     * 约束：h_j(z_bar) + a_j' * tau + epsilon_j >= Delta_j
     * tau_min <= tau <= tau_max
     * epsilon >= 0
     */
    static int solvePSGQP(const Eigen::Matrix<double, 12, 1> &h_bar, const Eigen::Matrix<double, 6, 3> &Hb, PSGResult &result, double mu)
    {
        constexpr int QP_N = 15;
        constexpr int QP_M = 30;

        Eigen::Matrix<qp_real, QP_N, QP_N> P = Eigen::Matrix<qp_real, QP_N, QP_N>::Zero();
        Eigen::Matrix<qp_real, QP_M, QP_N> G = Eigen::Matrix<qp_real, QP_M, QP_N>::Zero();
        Eigen::Matrix<qp_real, QP_N, 1> c = Eigen::Matrix<qp_real, QP_N, 1>::Zero();
        Eigen::Matrix<qp_real, QP_M, 1> h = Eigen::Matrix<qp_real, QP_M, 1>::Zero();

        // 目标函数二次项
        P.block<3, 3>(0, 0) = PSG_W.cast<qp_real>();
        P.block<12, 12>(3, 3) = static_cast<qp_real>(mu) * Eigen::Matrix<qp_real, 12, 12>::Identity();

        // --------------------------------------------------------
        // 1. 工作空间预测安全约束
        //
        // h_j(z_bar) + a_j' * tau + epsilon_j >= Delta_j
        //
        // 转换为：
        // -a_j' * tau - epsilon_j <= h_j(z_bar) - Delta_j
        // --------------------------------------------------------

        for (int j = 0; j < 12; ++j)
        {
            const Eigen::Matrix<double, 1, 6> grad = computeWorkspaceGradient(j);
            const Eigen::Matrix<double, 1, 3> a = grad * Hb;

            G.block<1, 3>(j, 0) = -a.cast<qp_real>();
            G(j, 3 + j) = -1.0;
            h(j) = static_cast<qp_real>(h_bar[j] - PSG_DELTA[j]);
        }

        // --------------------------------------------------------
        // 2. 底盘恢复输入上限
        // tau <= tau_max
        // --------------------------------------------------------

        for (int i = 0; i < 3; ++i)
        {
            G(12 + i, i) = 1.0;
            h(12 + i) = static_cast<qp_real>(BASE_INPUT_MAX[i]);
        }

        // --------------------------------------------------------
        // 3. 底盘恢复输入下限
        // -tau <= -tau_min
        // --------------------------------------------------------

        for (int i = 0; i < 3; ++i)
        {
            G(15 + i, i) = -1.0;
            h(15 + i) = static_cast<qp_real>(-BASE_INPUT_MIN[i]);
        }

        // --------------------------------------------------------
        // 4. 松弛变量非负
        // -epsilon <= 0
        // --------------------------------------------------------

        for (int i = 0; i < 12; ++i)
        {
            G(18 + i, 3 + i) = -1.0;
            h(18 + i) = 0.0;
        }

        if (!P.allFinite() || !G.allFinite() || !h.allFinite())
            return -311;

        // --------------------------------------------------------
        // 5. 初始化qpSWIFT
        // --------------------------------------------------------

        QP *qp = QP_SETUP_dense(QP_N, QP_M, 0, P.data(), nullptr, G.data(), c.data(), h.data(), nullptr, nullptr, COLUMN_MAJOR_ORDERING);

        if (qp == nullptr)
            return -312;

        qp->options->verbose = 0;
        qp->options->maxit = 100;
        qp->options->abstol = 1e-6;
        qp->options->reltol = 1e-6;

        // --------------------------------------------------------
        // 6. 求解QP
        // --------------------------------------------------------

        const qp_int exit_code = QP_SOLVE(qp);
        result.qp_exit_code = static_cast<int>(exit_code);

        if (exit_code != QP_OPTIMAL)
        {
            std::cerr << "PSG QP failed, exit_code = " << exit_code << std::endl;
            QP_CLEANUP_dense(qp);
            return -313;
        }

        // --------------------------------------------------------
        // 7. 读取QP最优解
        // --------------------------------------------------------

        for (int i = 0; i < 3; ++i)
            result.tau[i] = qp->x[i];

        for (int i = 0; i < 12; ++i)
            result.slack[i] = qp->x[3 + i];

        QP_CLEANUP_dense(qp);

        if (!result.tau.allFinite() || !result.slack.allFinite())
            return -314;

        result.z_corrected = result.z_bar + Hb * result.tau;
        result.h_corrected = computeWorkspaceMargins(result.z_corrected);
        result.rho_corrected = result.h_corrected.minCoeff();

        return 0;
    }

    /**
     * @brief PSG预测核心，不依赖真机状态，可用于离线测试
     */
    static int computePSGFromTaskState(const Eigen::Matrix<double, 6, 1> &z, const Eigen::Matrix<double, 6, 1> &zdot, const Vector3d &vd, double dt_psg, PSGResult &result, double mu = PSG_MU)
    {
        if (!z.allFinite() || !zdot.allFinite() || !vd.allFinite() || !std::isfinite(dt_psg) || dt_psg <= 0.0)
            return -319;

        result.z_current = z;
        result.h_current = computeWorkspaceMargins(z);
        result.rho_current = result.h_current.minCoeff();
        result.rho_left = result.h_current.head<6>().minCoeff();
        result.rho_right = result.h_current.tail<6>().minCoeff();

        result.z_nominal = z + PSG_PREDICTION_HORIZON * zdot;
        result.h_nominal = computeWorkspaceMargins(result.z_nominal);
        result.rho_nominal = result.h_nominal.minCoeff();

        const Eigen::Matrix3d M_inv = BASE_M_ADM.inverse();
        result.Ab = Eigen::Matrix3d::Identity() - dt_psg * M_inv * BASE_D_ADM;
        result.Bb = dt_psg * M_inv;

        const Eigen::Matrix<double, 6, 3> Gz = computeBaseSensitivity(z);
        result.z_bar = result.z_nominal + PSG_PREDICTION_HORIZON * Gz * result.Ab * vd;
        const Eigen::Matrix<double, 6, 3> Hb = PSG_PREDICTION_HORIZON * Gz * result.Bb;
        result.h_bar = computeWorkspaceMargins(result.z_bar);
        result.rho_bar = result.h_bar.minCoeff();

        return solvePSGQP(result.h_bar, Hb, result, mu);
    }

    /**
     * @brief 真机PSG入口，提取运动学状态后调用预测核心
     */
    static int computePSG(FDCCContext &sys, const Vector3d &vd, double dt_psg, PSGResult &result)
    {
        Eigen::Matrix<double, 6, 1> z = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 6, 17> Jz = Eigen::Matrix<double, 6, 17>::Zero();
        Vector17d dq_active = Vector17d::Zero();

        const int state_ret = computeTaskStateAndJacobian(sys, z, Jz, dq_active);
        if (state_ret != 0)
            return state_ret;

        const Eigen::Matrix<double, 6, 1> zdot = Jz * dq_active;
        return computePSGFromTaskState(z, zdot, vd, dt_psg, result);
    }

    /**
     * @brief 仅根据当前FDCC虚拟状态计算双臂工作空间状态，不执行预测和QP
     */
    static int computeCurrentWorkspaceState(FDCCContext &sys, PSGResult &result)
    {
        const pinocchio::SE3 T_left_base = fkineRelativeBase(sys.model, *sys.data, sys.qv, sys.idx.left_ee_frame_id);
        const pinocchio::SE3 T_right_base = fkineRelativeBase(sys.model, *sys.data, sys.qv, sys.idx.right_ee_frame_id);
        result.z_current.head<3>() = T_left_base.translation();
        result.z_current.tail<3>() = T_right_base.translation();
        if (!result.z_current.allFinite())
            return -310;

        result.h_current = computeWorkspaceMargins(result.z_current);
        result.z_nominal = result.z_current;
        result.z_bar = result.z_current;
        result.z_corrected = result.z_current;
        result.h_nominal = result.h_current;
        result.h_bar = result.h_current;
        result.h_corrected = result.h_current;
        result.rho_left = result.h_current.head<6>().minCoeff();
        result.rho_right = result.h_current.tail<6>().minCoeff();
        result.rho_current = result.h_current.minCoeff();
        result.rho_nominal = result.rho_current;
        result.rho_bar = result.rho_current;
        result.rho_corrected = result.rho_current;
        result.tau.setZero();
        result.slack.setZero();
        result.Ab.setIdentity();
        result.Bb.setZero();
        result.qp_exit_code = -2; // -2表示本周期未执行QP
        return 0;
    }

    /**
     * @brief Reactive基线：只根据当前工作空间状态触发，不预测上肢末端速度
     *
     * QP仍考虑底盘导纳在预测时域内的响应，但不包含上肢末端速度项。
     */
    static int computeReactiveRecovery(FDCCContext &sys, const Vector3d &vd, double dt_psg, PSGResult &result)
    {
        if (!vd.allFinite() || !std::isfinite(dt_psg) || dt_psg <= 0.0)
            return -319;

        const int state_ret = computeCurrentWorkspaceState(sys, result);
        if (state_ret != 0)
            return state_ret;

        const Eigen::Matrix3d M_inv = BASE_M_ADM.inverse();
        result.Ab = Eigen::Matrix3d::Identity() - dt_psg * M_inv * BASE_D_ADM;
        result.Bb = dt_psg * M_inv;

        const Eigen::Matrix<double, 6, 3> Gz = computeBaseSensitivity(result.z_current);
        result.z_bar = result.z_current + PSG_PREDICTION_HORIZON * Gz * result.Ab * vd;
        const Eigen::Matrix<double, 6, 3> Hb = PSG_PREDICTION_HORIZON * Gz * result.Bb;
        result.h_bar = computeWorkspaceMargins(result.z_bar);
        result.rho_bar = result.h_bar.minCoeff();

        return solvePSGQP(result.h_bar, Hb, result, PSG_MU);
    }

    // ============================================================
    // 7. 底盘导纳与位姿积分
    // ============================================================

    /**
     * @brief 限制底盘导纳速度
     */
    static void clampBaseVelocity(Vector3d &vd)
    {
        for (int i = 0; i < 3; ++i)
            vd[i] = std::clamp(vd[i], -BASE_VEL_LIMIT[i], BASE_VEL_LIMIT[i]);
    }

    /**
     * @brief 根据QP恢复输入更新底盘导纳速度
     *
     * vd(k+1) = Ab * vd(k) + Bb * tau(k)
     */
    static void updateBaseAdmittance(const PSGResult &result, Vector3d &vd)
    {
        vd = result.Ab * vd + result.Bb * result.tau;
        clampBaseVelocity(vd);
    }
    /**
     * @brief PSG参数及算法离线测试，不连接机器人
     */
    static int testPSGParameters()
    {
        int failures = 0;
        auto check = [&failures](bool ok, const char *name)
        { if (ok) std::cout << "[PASS] " << name << std::endl; else { std::cerr << "[FAIL] " << name << std::endl; ++failures; } };

        std::cout << "\n========== PSG Parameter Test ==========\n";
        std::cout << "Tp=" << PSG_PREDICTION_HORIZON << ", dt=" << PSG_CONTROL_PERIOD << ", mu=" << PSG_MU << std::endl;
        std::cout << "W:\n"
                  << PSG_W << std::endl;

        check(validatePSGParameters() == 0, "PSG parameter validation");
        if (failures > 0)
            return -320;

        const double dt = PSG_CONTROL_PERIOD;
        const Vector3d vd_zero = Vector3d::Zero();

        // 场景A：双臂位于当前工作空间内部，末端静止。
        Eigen::Matrix<double, 6, 1> z_safe;
        z_safe << 0.5, 0.18, 0.70, 0.5, -0.25, 0.70;
        const Eigen::Matrix<double, 6, 1> zdot_safe = Eigen::Matrix<double, 6, 1>::Zero();

        PSGResult safe;
        int ret = computePSGFromTaskState(z_safe, zdot_safe, vd_zero, dt, safe);
        if (ret != 0)
        {
            std::cerr << "Safe scenario failed: " << ret << std::endl;
            return ret;
        }

        std::cout << "\n========== Scenario A: Safe Workspace ==========\n";
        std::cout << "Current margin: " << safe.rho_current << std::endl;
        std::cout << "Predicted margin: " << safe.rho_nominal << std::endl;
        std::cout << "QP tau: " << safe.tau.transpose() << std::endl;
        std::cout << "QP slack max: " << safe.slack.maxCoeff() << std::endl;

        check(safe.qp_exit_code == QP_OPTIMAL, "Safe scenario QP convergence");
        check(safe.tau.norm() < 1e-5, "No unnecessary base recovery");
        check(safe.slack.maxCoeff() < 1e-5, "No unnecessary QP slack");

        // 场景B：左末端沿X正方向运动，接近Xmax
        Eigen::Matrix<double, 6, 1> z_risk = z_safe;
        z_risk[0] = 0.74;
        Eigen::Matrix<double, 6, 1> zdot_risk = Eigen::Matrix<double, 6, 1>::Zero();
        zdot_risk[0] = 0.1;

        PSGResult risk;
        ret = computePSGFromTaskState(z_risk, zdot_risk, vd_zero, dt, risk);
        if (ret != 0)
        {
            std::cerr << "Risk scenario failed: " << ret << std::endl;
            return ret;
        }

        std::cout << "\n========== Scenario B: Approaching Xmax ==========\n";
        std::cout << "Current left X: " << risk.z_current[0] << std::endl;
        std::cout << "Predicted left X: " << risk.z_nominal[0] << std::endl;
        std::cout << "Current Xmax margin: " << risk.h_current[0] << std::endl;
        std::cout << "Predicted Xmax margin: " << risk.h_nominal[0] << std::endl;
        std::cout << "Required margin: " << PSG_DELTA[0] << std::endl;
        std::cout << "QP recovery input: " << risk.tau.transpose() << std::endl;
        std::cout << "QP slack[0]: " << risk.slack[0] << std::endl;
        std::cout << "Corrected Xmax margin: " << risk.h_corrected[0] << std::endl;

        check(risk.qp_exit_code == QP_OPTIMAL, "Risk scenario QP convergence");
        check(std::abs(risk.z_nominal[0] - 0.79) < 1e-8, "Prediction horizon calculation");
        check(std::abs(risk.h_nominal[0] - 0.01) < 1e-8, "Predicted workspace margin");
        check(risk.tau[0] > 0.0, "Correct X-direction recovery input");
        check((risk.tau.array() >= BASE_INPUT_MIN.array() - 1e-6).all() && (risk.tau.array() <= BASE_INPUT_MAX.array() + 1e-6).all(), "QP input bounds");
        check(risk.slack.minCoeff() >= -1e-8, "QP slack non-negativity");
        check((risk.h_corrected + risk.slack - PSG_DELTA).minCoeff() >= -1e-5, "QP workspace constraints");

        // 检查QP松弛变量是否承担了过多的安全裕度缺口
        const double gap = PSG_DELTA[0] - risk.h_bar[0];
        const double slack_ratio = gap > 1e-9 ? risk.slack[0] / gap : 0.0;
        std::cout << "Slack ratio: " << slack_ratio * 100.0 << "%" << std::endl;
        if (slack_ratio > 0.8)
            std::cout << "[WARN] QP主要依赖松弛变量，建议检查PSG_MU和PSG_W的权重尺度。" << std::endl;
        // 扫描不同PSG_MU，观察QP恢复输入与松弛变量变化
        const double mu_values[] = {1e7, 1e8, 1e9};
        std::cout << "\n========== PSG_MU Parameter Sweep ==========\n";
        for (double mu : mu_values)
        {
            PSGResult scan;
            ret = computePSGFromTaskState(z_risk, zdot_risk, vd_zero, dt, scan, mu);
            if (ret != 0)
            {
                std::cerr << "QP failed, mu=" << mu << ", ret=" << ret << std::endl;
                ++failures;
                continue;
            }
            const double gap = PSG_DELTA[0] - scan.h_bar[0];
            const double slack_ratio = gap > 1e-9 ? scan.slack[0] / gap : 0.0;
            std::cout << "mu=" << mu << ", tau=" << scan.tau.transpose() << ", slack=" << scan.slack[0] << ", slack_ratio=" << slack_ratio * 100.0 << "%" << std::endl;
        }
        // 检查当前底盘导纳参数对应的离散模型：Ab=I-dt*M^{-1}*D，Bb=dt*M^{-1}。
        Eigen::Matrix3d Ab_expected = Eigen::Matrix3d::Zero();
        Eigen::Matrix3d Bb_expected = Eigen::Matrix3d::Zero();
        Ab_expected.diagonal() << 1.0 - dt * 24.0 / 7.5,
            1.0 - dt * 24.0 / 7.5,
            1.0 - dt * 40.0 / 12.0;
        Bb_expected.diagonal() << dt / 7.5, dt / 7.5, dt / 12.0;

        check(risk.Ab.isApprox(Ab_expected, 1e-10), "Admittance discrete matrix Ab");
        check(risk.Bb.isApprox(Bb_expected, 1e-10), "Admittance discrete matrix Bb");

        // 检查底盘导纳速度更新
        Vector3d vd_test = Vector3d::Zero();
        updateBaseAdmittance(risk, vd_test);
        Vector3d vd_expected = risk.Bb * risk.tau;
        clampBaseVelocity(vd_expected);

        check(vd_test.isApprox(vd_expected, 1e-10), "Base admittance velocity update");
        check((vd_test.cwiseAbs().array() <= BASE_VEL_LIMIT.array() + 1e-10).all(), "Base velocity limits");

        // 单独检查速度限幅
        Vector3d v_limit(1.0, -1.0, 1.0);
        clampBaseVelocity(v_limit);
        check(v_limit.isApprox(Vector3d(0.5, -0.5, 0.10), 1e-12), "Base velocity saturation");

        std::cout << "\n========== PSG TEST RESULT: " << (failures == 0 ? "PASS" : "FAIL") << ", failures = " << failures << " ==========\n";
        return failures == 0 ? 0 : -321;
    }
    /**
     * @brief 根据底盘速度指令积分底盘世界位姿
     */
    static void integrateBasePose(pinocchio::SE3 &T_world_base, const Vector3d &vd, double dt)
    {
        const double yaw = std::atan2(T_world_base.rotation()(1, 0), T_world_base.rotation()(0, 0));
        const Eigen::Rotation2Dd R(yaw);

        const Eigen::Vector2d v_world = R * vd.head<2>();

        T_world_base.translation().x() += v_world.x() * dt;
        T_world_base.translation().y() += v_world.y() * dt;

        const double yaw_new = std::remainder(yaw + vd[2] * dt, 2.0 * M_PI);

        T_world_base.rotation() = Eigen::AngleAxisd(yaw_new, Vector3d::UnitZ()).toRotationMatrix();
    }

    /**
     * @brief 向底盘下发速度指令
     */
    static int sendBaseVelocity(const Vector3d &vd)
    {
        double cmd_vel[3] = {vd[0], vd[1], vd[2]};
        return OmniSpeed(cmd_vel);
    }

    // ============================================================
    // 8. 实验3主循环
    // ============================================================

    static const char *recoveryModeName(RecoveryMode mode)
    {
        if (mode == RecoveryMode::FixedBase)
            return "Fixed-base";
        if (mode == RecoveryMode::Reactive)
            return "Reactive Recovery";
        return "PSG-FDCC";
    }

    static const char *interactionModeName(InteractionMode mode)
    {
        return mode == InteractionMode::Trajectory ? "Scheduled bimanual XY trajectory" : "Fixed-point human-guided dragging";
    }

    // 两种交互模式分别设置完整的六维阻抗参数；旋转参数均沿用实验2。
    static void configureInteractionImpedance(FDCCContext &sys, InteractionMode mode)
    {
        const double kt = (mode == InteractionMode::Trajectory) ? 625.0 : 80.0;
        const double dt = (mode == InteractionMode::Trajectory) ? 50.0 : 18.0;
        sys.K_left.setZero();
        sys.D_left.setZero();
        sys.K_left.diagonal() << kt, kt, kt, 150.0, 150.0, 150.0;
        sys.D_left.diagonal() << dt, dt, dt, 30.0, 30.0, 30.0;
        sys.K_right = sys.K_left;
        sys.D_right = sys.D_left;
    }

    static double quinticBlend(double s)
    {
        s = std::clamp(s, 0.0, 1.0);
        return s * s * s * (10.0 + s * (-15.0 + 6.0 * s));
    }

    struct TrajectorySegment
    {
        const char *name;
        double duration;
        bool is_dwell;
        Eigen::Vector2d left_start;
        Eigen::Vector2d left_end;
        Eigen::Vector2d right_start;
        Eigen::Vector2d right_end;
    };

    struct TrajectorySample
    {
        Eigen::Vector2d left_offset = Eigen::Vector2d::Zero();
        Eigen::Vector2d right_offset = Eigen::Vector2d::Zero();
        int segment_index = -1;
        double segment_duration = 0.0;
        bool is_dwell = false;
        bool finished = false;
        const char *segment_name = "Not started";
    };

    /**
     * @brief Experiment 3 trajectory schedule.
     * All offsets are expressed in the initial world frame relative to each arm's initial EE pose.
     * Sequence:
     *  1) Both arms +X 250 mm; hold 2 s.
     *  2) Both arms -X 500 mm (passing the initial point without stopping); hold 2 s.
     *  3) Both arms +X 250 mm back to the initial point; hold 2 s.
     *  4) Right arm -Y 150 mm; hold 2 s; return; hold 2 s.
     *  5) Left arm +Y 150 mm; hold 2 s; return to the initial point.
     * Each moving segment uses quintic time scaling.
     */
    static const std::array<TrajectorySegment, 13> &experiment3TrajectorySchedule()
    {
        static const std::array<TrajectorySegment, 13> schedule = {{{"Both arms: X+ 250 mm", TRAJECTORY_MOVE_TIME, false,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0)},
                                                                    {"Hold: both arms at X+ 250 mm", TRAJECTORY_DWELL_TIME, true,
                                                                     Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0),
                                                                     Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0)},
                                                                    {"Both arms: X- 500 mm", TRAJECTORY_LONG_MOVE_TIME, false,
                                                                     Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0),
                                                                     Eigen::Vector2d(TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0)},
                                                                    {"Hold: both arms at X- 250 mm", TRAJECTORY_DWELL_TIME, true,
                                                                     Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0),
                                                                     Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0)},
                                                                    {"Both arms: X+ 250 mm return", TRAJECTORY_MOVE_TIME, false,
                                                                     Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(-TRAJECTORY_X_OFFSET, 0.0), Eigen::Vector2d(0.0, 0.0)},
                                                                    {"Hold: both arms at initial X/Y position", TRAJECTORY_DWELL_TIME, true,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0)},
                                                                    {"Right arm: Y- 150 mm", TRAJECTORY_MOVE_TIME, false,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, -TRAJECTORY_Y_OFFSET)},
                                                                    {"Hold: right arm at Y- 150 mm", TRAJECTORY_DWELL_TIME, true,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(0.0, -TRAJECTORY_Y_OFFSET), Eigen::Vector2d(0.0, -TRAJECTORY_Y_OFFSET)},
                                                                    {"Right arm: return to initial position", TRAJECTORY_MOVE_TIME, false,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(0.0, -TRAJECTORY_Y_OFFSET), Eigen::Vector2d(0.0, 0.0)},
                                                                    {"Hold: right arm at initial position", TRAJECTORY_DWELL_TIME, true,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0)},
                                                                    {"Left arm: Y+ 150 mm", TRAJECTORY_MOVE_TIME, false,
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, TRAJECTORY_Y_OFFSET),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0)},
                                                                    {"Hold: left arm at Y+ 150 mm", TRAJECTORY_DWELL_TIME, true,
                                                                     Eigen::Vector2d(0.0, TRAJECTORY_Y_OFFSET), Eigen::Vector2d(0.0, TRAJECTORY_Y_OFFSET),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0)},
                                                                    {"Left arm: return to initial position", TRAJECTORY_MOVE_TIME, false,
                                                                     Eigen::Vector2d(0.0, TRAJECTORY_Y_OFFSET), Eigen::Vector2d(0.0, 0.0),
                                                                     Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0)}}};
        return schedule;
    }

    /**
     * @brief Evaluate the piecewise bimanual trajectory at the given experiment time.
     * @param elapsed Time since experiment start, seconds.
     * @return Independent left/right XY offsets and current schedule segment.
     */
    static TrajectorySample evaluateExperiment3Trajectory(double elapsed)
    {
        const auto &schedule = experiment3TrajectorySchedule();
        TrajectorySample sample;
        double segment_start_time = 0.0;
        const double t = std::max(0.0, elapsed);

        for (std::size_t i = 0; i < schedule.size(); ++i)
        {
            const auto &segment = schedule[i];
            const double segment_end_time = segment_start_time + segment.duration;
            if (t < segment_end_time)
            {
                const double u = (t - segment_start_time) / segment.duration;
                const double blend = quinticBlend(u);
                sample.left_offset = (1.0 - blend) * segment.left_start + blend * segment.left_end;
                sample.right_offset = (1.0 - blend) * segment.right_start + blend * segment.right_end;
                sample.segment_index = static_cast<int>(i);
                sample.segment_duration = segment.duration;
                sample.is_dwell = segment.is_dwell;
                sample.finished = false;
                sample.segment_name = segment.name;
                return sample;
            }
            segment_start_time = segment_end_time;
        }

        const auto &last_segment = schedule.back();
        sample.left_offset = last_segment.left_end;
        sample.right_offset = last_segment.right_end;
        sample.segment_index = static_cast<int>(schedule.size());
        sample.segment_duration = 0.0;
        sample.is_dwell = false;
        sample.finished = true;
        sample.segment_name = "Trajectory completed";
        return sample;
    }

    static int runExperiment3(FDCCContext &sys, RecoveryMode mode, InteractionMode interaction_mode)
    {
        const bool use_base = (mode != RecoveryMode::FixedBase);
        const int config_ret = validatePSGParameters();
        if (config_ret != 0)
            return config_ret;

        configureInteractionImpedance(sys, interaction_mode);

        FDCCStepInput input;
        input.T_world_base = pinocchio::SE3::Identity();
        input.F_des_left.setZero();
        input.F_des_right.setZero();

        // 实验开始时以当前底盘位置作为局部世界坐标原点
        pinocchio::SE3 T_world_base = pinocchio::SE3::Identity();
        const pinocchio::SE3 T_left_start = fkineRelativeBase(sys.model, *sys.data, sys.qv, sys.idx.left_ee_frame_id);
        const pinocchio::SE3 T_right_start = fkineRelativeBase(sys.model, *sys.data, sys.qv, sys.idx.right_ee_frame_id);
        std::cout.precision(8);
        std::cout << "\n========== Initial EE Position ==========\n";
        std::cout << "Left EE  (base): " << T_left_start.translation().transpose() << " m\n";
        std::cout << "Right EE (base): " << T_right_start.translation().transpose() << " m\n";
        std::cout << "Left WS min: " << LEFT_WS_MIN.transpose() << " m\n";
        std::cout << "Left WS max: " << LEFT_WS_MAX.transpose() << " m\n";
        std::cout << "Right WS min: " << RIGHT_WS_MIN.transpose() << " m\n";
        std::cout << "Right WS max: " << RIGHT_WS_MAX.transpose() << " m\n";
        const pinocchio::SE3 T_left_ref = T_world_base * T_left_start;
        const pinocchio::SE3 T_right_ref = T_world_base * T_right_start;

        // 参考位姿以实验初始末端位姿为基准；轨迹模式在控制循环中更新目标位置。
        input.Td_left = T_left_ref;
        input.Td_right = T_right_ref;

        Vector3d vd = Vector3d::Zero();
        Vector3d base_cmd = Vector3d::Zero();
        const int psg_divider = static_cast<int>(std::round(PSG_CONTROL_PERIOD / sys.dt));
        if (psg_divider <= 0 || std::abs(psg_divider * sys.dt - PSG_CONTROL_PERIOD) > 1e-6)
        {
            std::cerr << "Experiment 3: control period is incompatible with FDCC dt." << std::endl;
            return -315;
        }

        const double dt_psg = psg_divider * sys.dt;
        PSGResult psg;
        int ret = computeCurrentWorkspaceState(sys, psg);
        if (ret != 0)
            return ret;

        bool reactive_active = false; // Reactive采用10 mm触发、30 mm退出的滞回逻辑

        // 仅PSG模式在实验开始时执行一次预测；两个Baseline从零底盘速度开始
        if (mode == RecoveryMode::PSG)
        {
            ret = computePSG(sys, vd, dt_psg, psg);
            if (ret != 0)
                return ret;
            updateBaseAdmittance(psg, vd);
            base_cmd = vd;
        }

        if (use_base)
        {
            ret = sendBaseVelocity(base_cmd);
            if (ret != 0)
                return -316;
        }

        auto timer = CreateUserTimer();
        const auto start_time = std::chrono::steady_clock::now();
        sys.run_time = 0.0;
        int experiment_ret = 0;
        int cycle_count = 0;
        int last_trajectory_segment = -1;

        std::cout << "\n========== FDCC Experiment 3: " << recoveryModeName(mode) << " ==========\n";
        std::cout << "Upper-body FDCC: 1 kHz\n";
        std::cout << "Recovery update: 50 Hz\n";
        std::cout << "Interaction: " << interactionModeName(interaction_mode) << "\n";
        std::cout << "Workspace: left/right XYZ rectangular regions\n";
        std::cout << "K diag [N/m, Nm/rad]: " << sys.K_left.diagonal().transpose() << "\n";
        std::cout << "D diag [Ns/m, Nms/rad]: " << sys.D_left.diagonal().transpose() << "\n";
        const double experiment_max_time = (interaction_mode == InteractionMode::Trajectory)
                                               ? TRAJECTORY_TOTAL_TIME
                                               : FIXED_POINT_EXPERIMENT_TIME;
        if (interaction_mode == InteractionMode::Trajectory)
        {
            std::cout << "Trajectory schedule: both arms X+250 mm, X-500 mm, X+250 mm; "
                         "right arm Y-150 mm and return; left arm Y+150 mm and return.\n";
            std::cout << "Move duration: " << TRAJECTORY_MOVE_TIME << " s (standard), "
                      << TRAJECTORY_LONG_MOVE_TIME << " s (500 mm segment); dwell: "
                      << TRAJECTORY_DWELL_TIME << " s.\n";
        }
        if (mode == RecoveryMode::Reactive)
        {
            std::cout << "Reactive trigger/release margin: " << REACTIVE_TRIGGER_MARGIN * 1000.0
                      << "/" << REACTIVE_RELEASE_MARGIN * 1000.0 << " mm\n";
            std::cout << "Reactive stop velocity threshold: " << REACTIVE_STOP_LINEAR_VEL
                      << " m/s, " << REACTIVE_STOP_ANGULAR_VEL << " rad/s\n";
        }
        std::cout << "Experiment duration: " << experiment_max_time << " s\n";

        while (robot_ok())
        {
            timer->Wait();
            ++cycle_count;
            const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
            if (elapsed >= experiment_max_time)
                break;

            sys.run_time += sys.dt;

            // 每20个FDCC周期更新一次底盘恢复策略
            if (cycle_count % psg_divider == 0)
            {
                if (mode == RecoveryMode::PSG)
                {
                    ret = computePSG(sys, vd, dt_psg, psg);
                    if (ret == 0)
                    {
                        updateBaseAdmittance(psg, vd);
                        base_cmd = vd;
                    }
                }
                else if (mode == RecoveryMode::Reactive)
                {
                    ret = computeCurrentWorkspaceState(sys, psg);
                    if (ret == 0 && !reactive_active && psg.rho_current <= REACTIVE_TRIGGER_MARGIN)
                    {
                        reactive_active = true;
                        std::cout << "[Reactive] Triggered at t=" << elapsed
                                  << " s, current margin=" << psg.rho_current * 1000.0 << " mm" << std::endl;
                    }

                    // 裕度恢复到30 mm且底盘速度足够小时退出，避免在触发阈值附近反复启停
                    if (ret == 0 && reactive_active &&
                        psg.rho_current >= REACTIVE_RELEASE_MARGIN &&
                        vd.head<2>().norm() <= REACTIVE_STOP_LINEAR_VEL &&
                        std::abs(vd[2]) <= REACTIVE_STOP_ANGULAR_VEL)
                    {
                        reactive_active = false;
                        vd.setZero();
                        base_cmd.setZero();
                        std::cout << "[Reactive] Deactivated at t=" << elapsed
                                  << " s, current margin=" << psg.rho_current * 1000.0 << " mm" << std::endl;
                    }

                    if (ret == 0 && reactive_active)
                    {
                        ret = computeReactiveRecovery(sys, vd, dt_psg, psg);
                        if (ret == 0)
                        {
                            updateBaseAdmittance(psg, vd);
                            base_cmd = vd;
                        }
                    }
                    else if (ret == 0)
                    {
                        // Reactive未触发或已经退出，底盘保持静止
                        vd.setZero();
                        base_cmd.setZero();
                    }
                }
                else
                {
                    // Fixed-base：仅更新当前裕度用于记录，底盘始终保持静止
                    ret = computeCurrentWorkspaceState(sys, psg);
                    vd.setZero();
                    base_cmd.setZero();
                }

                if (ret != 0)
                {
                    std::cerr << recoveryModeName(mode) << " computation failed: " << ret << std::endl;
                    experiment_ret = ret;
                    break;
                }

                if (use_base)
                {
                    ret = sendBaseVelocity(base_cmd);
                    if (ret != 0)
                    {
                        std::cerr << "OmniSpeed failed: " << ret << std::endl;
                        experiment_ret = -317;
                        break;
                    }
                }

                if (cycle_count % (psg_divider * 50) == 0)
                {
                    static const char *boundary_names[12] = {
                        "L-Xmax", "L-Xmin", "L-Ymax", "L-Ymin", "L-Zmax", "L-Zmin",
                        "R-Xmax", "R-Xmin", "R-Ymax", "R-Ymin", "R-Zmax", "R-Zmin"};

                    Eigen::Index min_idx = 0;
                    psg.h_current.minCoeff(&min_idx);

                    std::cout << "[Reactive] t=" << elapsed
                              << " s | rho=" << psg.rho_current * 1000.0
                              << " mm (" << boundary_names[min_idx] << ")"
                              << " | L/R=" << psg.rho_left * 1000.0
                              << "/" << psg.rho_right * 1000.0 << " mm"
                              << " | tau=" << psg.tau.transpose()
                              << " | v_adm=" << vd.transpose()
                              << " | v_cmd=" << base_cmd.transpose()
                              << " | rho_bar/corr=" << psg.rho_bar * 1000.0
                              << "/" << psg.rho_corrected * 1000.0 << " mm"
                              << " | max_slack=" << psg.slack.maxCoeff()
                              << " | QP=" << psg.qp_exit_code
                              << std::endl;
                }
            }

            // 更新底盘世界位姿；Fixed-base和未触发的Reactive模式保持零速度
            integrateBasePose(T_world_base, base_cmd, sys.dt);
            input.T_world_base = T_world_base;

            // 自动轨迹模式：按预定时间表独立更新左右末端世界坐标系参考；拖拽模式保持初始定点参考。
            if (interaction_mode == InteractionMode::Trajectory)
            {
                const TrajectorySample trajectory = evaluateExperiment3Trajectory(elapsed);
                if (trajectory.segment_index != last_trajectory_segment)
                {
                    if (!trajectory.finished)
                    {
                        std::cout << "[Trajectory] Step " << (trajectory.segment_index + 1)
                                  << "/" << experiment3TrajectorySchedule().size()
                                  << (trajectory.is_dwell ? " HOLD: " : " MOVE: ")
                                  << trajectory.segment_name
                                  << " | duration=" << trajectory.segment_duration << " s"
                                  << std::endl;
                    }
                    else
                    {
                        std::cout << "[Trajectory] Schedule completed." << std::endl;
                    }
                    // 右臂Y-先执行，用于验证在不触发工作空间恢复的情况下，单臂轨迹能否正常完成。
                    // 在该段开始时，按当前底盘位姿预估右臂终点Ymin裕度。
                    if (trajectory.segment_index == 6)
                    {
                        pinocchio::SE3 T_right_y_target_world = T_right_ref;
                        T_right_y_target_world.translation().y() -= TRAJECTORY_Y_OFFSET;
                        const pinocchio::SE3 T_right_y_target_base = T_world_base.inverse() * T_right_y_target_world;
                        const double predicted_right_ymin_margin = T_right_y_target_base.translation().y() - RIGHT_WS_MIN.y();
                        std::cout << "[Trajectory][Check] Right Y- endpoint predicted Ymin margin="
                                  << predicted_right_ymin_margin * 1000.0 << " mm"
                                  << " (Reactive trigger=" << REACTIVE_TRIGGER_MARGIN * 1000.0
                                  << " mm, PSG margin=" << PSG_DELTA[9] * 1000.0 << " mm)"
                                  << " | base_cmd=" << base_cmd.transpose();
                        if (mode == RecoveryMode::Reactive)
                            std::cout << " | reactive_active=" << (reactive_active ? "true" : "false");
                        std::cout << std::endl;
                        if (predicted_right_ymin_margin <= REACTIVE_TRIGGER_MARGIN)
                            std::cout << "[Trajectory][WARN] Right Y- endpoint is within the Reactive trigger margin; base recovery may activate." << std::endl;
                        else if (predicted_right_ymin_margin <= PSG_DELTA[9])
                            std::cout << "[Trajectory][WARN] Right Y- endpoint is within the PSG prediction margin; predictive recovery may activate." << std::endl;
                        if (base_cmd.head<2>().norm() > REACTIVE_STOP_LINEAR_VEL || std::abs(base_cmd[2]) > REACTIVE_STOP_ANGULAR_VEL)
                            std::cout << "[Trajectory][WARN] The base is still moving at the start of the right-arm Y- segment; the predicted margin may change during the motion." << std::endl;
                    }
                    // 右臂Y-返回并停顿后，再执行左臂Y+；该段用于主动触发工作空间恢复。
                    if (trajectory.segment_index == 10)
                    {
                        pinocchio::SE3 T_left_y_target_world = T_left_ref;
                        T_left_y_target_world.translation().y() += TRAJECTORY_Y_OFFSET;
                        const pinocchio::SE3 T_left_y_target_base = T_world_base.inverse() * T_left_y_target_world;
                        const double predicted_left_ymax_margin = LEFT_WS_MAX.y() - T_left_y_target_base.translation().y();
                        std::cout << "[Trajectory][Check] Left Y+ endpoint predicted Ymax margin="
                                  << predicted_left_ymax_margin * 1000.0 << " mm"
                                  << " (Reactive trigger=" << REACTIVE_TRIGGER_MARGIN * 1000.0
                                  << " mm, PSG margin=" << PSG_DELTA[2] * 1000.0 << " mm)"
                                  << " | base_cmd=" << base_cmd.transpose();
                        if (mode == RecoveryMode::Reactive)
                            std::cout << " | reactive_active=" << (reactive_active ? "true" : "false");
                        std::cout << std::endl;
                        if (predicted_left_ymax_margin <= REACTIVE_TRIGGER_MARGIN)
                            std::cout << "[Trajectory] Left Y+ endpoint is expected to activate Reactive recovery." << std::endl;
                        else if (predicted_left_ymax_margin <= PSG_DELTA[2])
                            std::cout << "[Trajectory][WARN] Left Y+ endpoint is within the PSG prediction margin; predictive recovery may activate." << std::endl;
                    }
                    last_trajectory_segment = trajectory.segment_index;
                }

                input.Td_left = T_left_ref;
                input.Td_right = T_right_ref;
                input.Td_left.translation().x() += trajectory.left_offset.x();
                input.Td_left.translation().y() += trajectory.left_offset.y();
                input.Td_right.translation().x() += trajectory.right_offset.x();
                input.Td_right.translation().y() += trajectory.right_offset.y();
            }

            FDCCStepOutput output;
            ret = fdccControlStep(sys, input, output);
            if (ret != 0)
            {
                std::cerr << "FDCC control failed: " << ret << std::endl;
                experiment_ret = ret;
                break;
            }

            const pinocchio::SE3 T_left_base = T_world_base.inverse() * output.T_left;
            const pinocchio::SE3 T_right_base = T_world_base.inverse() * output.T_right;
            const Vector3d p_left_base = T_left_base.translation();
            const Vector3d p_right_base = T_right_base.translation();

            const Vector3d left_disp_local = T_left_ref.rotation().transpose() * (output.T_left.translation() - T_left_ref.translation());
            const Vector3d right_disp_local = T_right_ref.rotation().transpose() * (output.T_right.translation() - T_right_ref.translation());
            const double base_yaw = std::atan2(T_world_base.rotation()(1, 0), T_world_base.rotation()(0, 0));

            // 数据记录：沿用原有98通道格式，三个策略分别使用独立数据名称
            double record[PSG_LOG_COLS] = {0.0};
            record[0] = sys.run_time;
            std::copy(output.F_sensor_left_local.data(), output.F_sensor_left_local.data() + 6, record + 1);
            std::copy(output.F_sensor_right_local.data(), output.F_sensor_right_local.data() + 6, record + 7);
            std::copy(left_disp_local.data(), left_disp_local.data() + 3, record + 13);
            std::copy(right_disp_local.data(), right_disp_local.data() + 3, record + 16);
            record[19] = output.xerr_left.head<3>().norm();
            record[20] = output.xerr_right.head<3>().norm();
            record[21] = output.xerr_left.tail<3>().norm();
            record[22] = output.xerr_right.tail<3>().norm();

            for (int i = 0; i < 17; ++i)
                record[23 + i] = sys.q_real[i];

            std::copy(p_left_base.data(), p_left_base.data() + 3, record + 40);
            std::copy(p_right_base.data(), p_right_base.data() + 3, record + 43);
            std::copy(base_cmd.data(), base_cmd.data() + 3, record + 46);
            record[49] = T_world_base.translation().x();
            record[50] = T_world_base.translation().y();
            record[51] = base_yaw;

            record[52] = psg.rho_left;
            record[53] = psg.rho_right;
            record[54] = psg.rho_current;
            record[55] = psg.rho_nominal;
            record[56] = psg.rho_bar;
            record[57] = psg.rho_corrected;
            std::copy(psg.tau.data(), psg.tau.data() + 3, record + 58);
            std::copy(psg.h_current.data(), psg.h_current.data() + 12, record + 61);
            std::copy(psg.h_corrected.data(), psg.h_corrected.data() + 12, record + 73);
            std::copy(psg.slack.data(), psg.slack.data() + 12, record + 85);
            record[97] = psg.qp_exit_code;

            if (mode == RecoveryMode::FixedBase)
            {
                if (interaction_mode == InteractionMode::Trajectory)
                    RSaveDataFast1("fdcc_hri_exp3_fixed_traj", 1, PSG_LOG_MAX_ROWS, PSG_LOG_COLS, record);
                else
                    RSaveDataFast1("fdcc_hri_exp3_fixed_drag", 1, PSG_LOG_MAX_ROWS, PSG_LOG_COLS, record);
            }
            else if (mode == RecoveryMode::Reactive)
            {
                if (interaction_mode == InteractionMode::Trajectory)
                    RSaveDataFast1("fdcc_hri_exp3_reactive_traj", 1, PSG_LOG_MAX_ROWS, PSG_LOG_COLS, record);
                else
                    RSaveDataFast1("fdcc_hri_exp3_reactive_drag", 1, PSG_LOG_MAX_ROWS, PSG_LOG_COLS, record);
            }
            else
            {
                if (interaction_mode == InteractionMode::Trajectory)
                    RSaveDataFast1("fdcc_hri_exp3_psg_traj", 1, PSG_LOG_MAX_ROWS, PSG_LOG_COLS, record);
                else
                    RSaveDataFast1("fdcc_hri_exp3_psg_drag", 1, PSG_LOG_MAX_ROWS, PSG_LOG_COLS, record);
            }
        }

        const Vector3d zero_vel = Vector3d::Zero();
        const int stop_ret = use_base ? sendBaseVelocity(zero_vel) : 0;
        std::cout << "FDCC Experiment 3 (" << recoveryModeName(mode)
                  << ") stopped. Return = " << experiment_ret << std::endl;
        return experiment_ret != 0 ? experiment_ret : (stop_ret == 0 ? 0 : -318);
    }

    // ============================================================
    // 9. 实验3对外启动接口
    // ============================================================

    /**
     * @brief 三种实验策略共用的机器人初始化流程
     */

    static int startExperiment3(RecoveryMode mode, InteractionMode interaction_mode)
    {
        int ret = validatePSGParameters();
        if (ret != 0)
            return ret;

        const bool use_base = (mode != RecoveryMode::FixedBase);
        const Vector3d zero_vel = Vector3d::Zero();

        ClearDeviceError();
        IMPORTJOINT(R0_FTS);
        IMPORTJOINT(R1_FTS);
        IMPORTJOINT(R2_PTEST);
        IMPORTSPEED(v1);

        // 仅Reactive和PSG模式连接底盘
        if (use_base)
        {
            ret = OmniBaseConnect(BASE_IP, BASE_PORT);
            if (ret != 0)
                return ret;

            ret = sendBaseVelocity(zero_vel);
            if (ret != 0)
            {
                OmniBaseClose();
                return -318;
            }
        }

        RobotPower(0);
        RobotPower(1);
        RobotPower(2);

        ret = CustomMoveA(R0_FTS, v1, R1_FTS, v1, R2_PTEST, v1);
        if (ret != 0)
        {
            if (use_base)
            {
                sendBaseVelocity(zero_vel);
                OmniBaseClose();
            }
            return ret;
        }

        FDCCContext sys;
        ret = initFDCC(sys);
        if (ret != 0)
        {
            if (use_base)
            {
                sendBaseVelocity(zero_vel);
                OmniBaseClose();
            }
            return ret;
        }

        ret = runExperiment3(sys, mode, interaction_mode);

        if (use_base)
        {
            sendBaseVelocity(zero_vel);
            OmniBaseClose();
        }

        return ret;
    }

    int fdccPSGParameterTest()
    {
        return testPSGParameters();
    }

    // 兼容旧调用：无参数时默认人工定点拖拽模式。
    int fdccFixedBaseExperiment3Start()
    {
        return startExperiment3(RecoveryMode::FixedBase, InteractionMode::FixedPointDrag);
    }

    int fdccReactiveExperiment3Start()
    {
        return startExperiment3(RecoveryMode::Reactive, InteractionMode::FixedPointDrag);
    }

    int fdccPSGExperiment3Start()
    {
        return startExperiment3(RecoveryMode::PSG, InteractionMode::FixedPointDrag);
    }

    // interaction_mode: 0-人工定点拖拽，1-自动轨迹。
    int fdccFixedBaseExperiment3Start(int interaction_mode)
    {
        if (interaction_mode != 0 && interaction_mode != 1)
            return -305;
        return startExperiment3(RecoveryMode::FixedBase, static_cast<InteractionMode>(interaction_mode));
    }

    int fdccReactiveExperiment3Start(int interaction_mode)
    {
        if (interaction_mode != 0 && interaction_mode != 1)
            return -305;
        return startExperiment3(RecoveryMode::Reactive, static_cast<InteractionMode>(interaction_mode));
    }

    int fdccPSGExperiment3Start(int interaction_mode)
    {
        if (interaction_mode != 0 && interaction_mode != 1)
            return -305;
        return startExperiment3(RecoveryMode::PSG, static_cast<InteractionMode>(interaction_mode));
    }

} // namespace fdcc
