/*
 * OB_GINS: An Optimization-Based GNSS/INS Integrated Navigation System
 *
 * Copyright (C) 2022 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef PREINTEGRATION_BASE_H
#define PREINTEGRATION_BASE_H

#include "src/common/rotation.h"
#include "src/common/types.h"

#include "integration_state.h"

#include <memory>
#include <vector>

/**
 * @brief 预积分基类，提供IMU数据预积分的基本框架和接口
 * 实现了IMU数据的预积分计算，用于因子图优化中的惯性约束构建
 */
class PreintegrationBase {

public:
    /**
     * @brief 构造函数，初始化预积分对象
     * @param parameters 积分参数共享指针，包含IMU噪声模型等参数
     * @param imu0 初始IMU测量值，用于初始化预积分
     * @param state 初始状态，包含位置、姿态、速度等信息
     */
    PreintegrationBase(std::shared_ptr<IntegrationParameters> parameters, const IMU &imu0, IntegrationState state);

    virtual ~PreintegrationBase() = default;

    /**
     * @brief 获取当前积分状态
     * @return 当前积分状态的常量引用
     */
    const IntegrationState &currentState() {
        return current_state_;
    }

    /**
     * @brief 获取预积分增量状态
     * @return 预积分增量状态的常量引用
     */
    const IntegrationState &deltaState() {
        return delta_state_;
    }

    /**
     * @brief 获取总积分时间
     * @return 从开始到当前的总积分时间
     */
    double deltaTime() const {
        return delta_time_;
    }

    /**
     * @brief 获取预积分开始时间
     * @return 预积分的起始时间
     */
    double startTime() const {
        return start_time_;
    }

    /**
     * @brief 获取预积分结束时间
     * @return 预积分的结束时间
     */
    double endTime() const {
        return end_time_;
    }

    /**
     * @brief 获取重力向量
     * @return 重力向量的常量引用
     */
    const Vector3d &gravity() {
        return gravity_;
    }
    // 获取预积分过程中使用的IMU数据缓冲区，用于存储预积分过程中使用的IMU数据
    const vector<IMU> &imuBuffer() {
        return imu_buffer_;
    }

    /**
     * @brief 添加新的IMU测量值并更新预积分
     * @param imu 新的IMU测量值
     */
    void addNewImu(const IMU &imu);
    /**
     * @brief 重新进行积分计算，通常在状态更新后调用
     * @param state 新的状态值，用于重新初始化积分
     */
    void reintegration(IntegrationState &state);

public:
    /**
     * @brief 计算预积分残差
     * @param state0 起始状态
     * @param state1 结束状态
     * @param residuals 输出的残差向量
     * @return 协方差矩阵
     */
    virtual Eigen::MatrixXd evaluate(const IntegrationState &state0, const IntegrationState &state1,
                                     double *residuals) = 0;

    /**
     * @brief 计算相对于起始姿态的雅可比矩阵
     * @param state0 起始状态
     * @param state1 结束状态
     * @param jacobian 输出的雅可比矩阵
     * @return 雅可比矩阵
     */
    virtual Eigen::MatrixXd residualJacobianPose0(const IntegrationState &state0, const IntegrationState &state1,
                                                  double *jacobian) = 0;
    /**
     * @brief 计算相对于结束姿态的雅可比矩阵
     * @param state0 起始状态
     * @param state1 结束状态
     * @param jacobian 输出的雅可比矩阵
     * @return 雅可比矩阵
     */
    virtual Eigen::MatrixXd residualJacobianPose1(const IntegrationState &state0, const IntegrationState &state1,
                                                  double *jacobian) = 0;
    /**
     * @brief 计算相对于起始混合状态的雅可比矩阵（速度、陀螺仪偏置、加速度计偏置）
     * @param state0 起始状态
     * @param state1 结束状态
     * @param jacobian 输出的雅可比矩阵
     * @return 雅可比矩阵
     */
    virtual Eigen::MatrixXd residualJacobianMix0(const IntegrationState &state0, const IntegrationState &state1,
                                                 double *jacobian)  = 0;
    /**
     * @brief 计算相对于结束混合状态的雅可比矩阵（速度、陀螺仪偏置、加速度计偏置）
     * @param state0 起始状态
     * @param state1 结束状态
     * @param jacobian 输出的雅可比矩阵
     * @return 雅可比矩阵
     */
    virtual Eigen::MatrixXd residualJacobianMix1(const IntegrationState &state0, const IntegrationState &state1,
                                                 double *jacobian)  = 0;

    /**
     * @brief 获取残差维数
     * @return 残差向量的维数
     */
    virtual int numResiduals()                     = 0;
    /**
     * @brief 获取参数块的维数组成
     * @return 参数块维数的向量
     */
    virtual std::vector<int> numBlocksParameters() = 0;

    /**
     * @brief 从参数指针构建状态
     * @param parameters 参数指针数组
     * @param state0 输出的起始状态
     * @param state1 输出的结束状态
     */
    virtual void constructState(const double *const *parameters, IntegrationState &state0,
                                IntegrationState &state1) = 0;

    /**
     * @brief 获取IMU误差的残差维数
     * @return IMU误差残差的维数
     */
    virtual int imuErrorNumResiduals()                     = 0;
    /**
     * @brief 获取IMU误差参数块的维数组成
     * @return IMU误差参数块维数的向量
     */
    virtual std::vector<int> imuErrorNumBlocksParameters() = 0;

    /**
     * @brief 计算IMU误差
     * @param parameters 参数指针数组
     * @param residuals 输出的误差向量
     */
    virtual void imuErrorEvaluate(const double *const *parameters, double *residuals) = 0;

    /**
     * @brief 计算IMU误差的雅可比矩阵
     * @param jacobian 输出的雅可比矩阵
     */
    virtual void imuErrorJacobian(double *jacobian) = 0;

protected:
    // need compensate bias
    virtual void updateJacobianAndCovariance(const IMU &imu_pre, const IMU &imu_cur) = 0;

    /**
     * @brief 重置积分状态
     * @param state 用于重置的新状态
     */
    virtual void resetState(const IntegrationState &state) = 0;
    /**
     * @brief 执行具体的积分过程
     * @param index IMU数据在缓冲区中的索引
     */
    virtual void integrationProcess(unsigned long index)   = 0;

    /**
     * @brief 将积分状态转换为数据格式
     * @param state 输入的积分状态
     * @param data 输出的状态数据
     */
    static void stateToData(const IntegrationState &state, IntegrationStateData &data);
    /**
     * @brief 从数据格式恢复积分状态
     * @param data 输入的状态数据
     * @param state 输出的积分状态
     */
    static void stateFromData(const IntegrationStateData &data, IntegrationState &state);

    /**
     * @brief 执行两帧IMU数据间的积分计算
     * @param imu_pre 前一帧IMU数据
     * @param imu_cur 当前帧IMU数据
     */
    void integration(const IMU &imu_pre, const IMU &imu_cur);

    /**
     * @brief 补偿IMU数据中的偏置误差
     * @param imu 输入的IMU数据
     * @return 补偿偏置后的IMU数据
     */
    IMU compensationBias(const IMU &imu) const;

    /**
     * @brief 补偿IMU数据中的尺度因子误差
     * @param imu 输入的IMU数据
     * @return 补偿尺度因子后的IMU数据
     */
    IMU compensationScale(const IMU &imu) const;

public:
    static constexpr int NUM_POSE = 7;  // 位姿参数维度，位置3维+姿态四元数4维

protected:
    // TODO: You can set these parameters according to your IMU
    static constexpr double IMU_GRY_BIAS_STD = 7200 / 3600.0 * M_PI / 180.0; // 陀螺仪偏置标准差，7200 deg/hr 转换为 rad/s
    static constexpr double IMU_ACC_BIAS_STD = 2.0e4 * 1.0e-5;               // 加速度计偏置标准差，20000 mGal 转换为 m/s^2
    static constexpr double IMU_SCALE_STD    = 5.0e3 * 1.0e-6;               // 尺度因子标准差，5000 PPM
    static constexpr double IMU_ACC_Z_SCALE  = 100;                          // Z轴加速度计尺度因子
    static constexpr double ODO_SCALE_STD    = 2.0e4 * 1.0e-6;              // 里程计尺度因子标准差，0.02

    const std::shared_ptr<IntegrationParameters> parameters_;  // 积分参数，包含IMU噪声模型等

    IntegrationState current_state_;  // 当前积分状态
    IntegrationState delta_state_;    // 预积分增量状态

    vector<IMU> imu_buffer_;          // IMU数据缓冲区，存储用于预积分的IMU测量值
    double delta_time_{0};            // 总积分时间
    double start_time_;               // 预积分开始时间
    double end_time_;                 // 预积分结束时间

    Vector3d gravity_;                // 重力向量

    Eigen::MatrixXd jacobian_, covariance_;  // 雅可比矩阵和协方差矩阵
    Eigen::MatrixXd noise_;                  // 噪声矩阵
    Eigen::MatrixXd sqrt_information_;       // 信息矩阵平方根

    Quaterniond corrected_q_;         // 校正后的姿态四元数
    Vector3d corrected_p_, corrected_v_;  // 校正后的位置和速度
};

#endif // PREINTEGRATION_BASE_H