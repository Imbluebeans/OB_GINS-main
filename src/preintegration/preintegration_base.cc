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

#include "preintegration_base.h"

/**
 * @brief 预积分基类构造函数
 * 初始化预积分对象的基本参数和状态
 * @param parameters 积分参数，包含IMU噪声模型等
 * @param imu0 初始IMU测量值
 * @param state 初始积分状态
 */
PreintegrationBase::PreintegrationBase(std::shared_ptr<IntegrationParameters> parameters, const IMU &imu0,
                                       IntegrationState state)
    : parameters_(std::move(parameters))  // 移动语义传递参数指针
    , current_state_(std::move(state)) {  // 移动语义传递初始状态

    start_time_ = imu0.time;  // 设置预积分开始时间
    end_time_   = imu0.time;  // 设置预积分结束时间（初始为相同）

    imu_buffer_.clear();      // 清空IMU缓冲区
    imu_buffer_.push_back(imu0);  // 将初始IMU数据加入缓冲区

    // 设置重力向量，按照z轴向下约定
    gravity_ = Vector3d(0, 0, parameters_->gravity);
}

/**
 * @brief 执行两帧IMU数据间的积分计算
 * 实现连续状态积分和预积分计算
 * @param imu_pre 前一帧IMU数据（包含角增量和速度增量）
 * @param imu_cur 当前帧IMU数据（包含角增量和速度增量）
 */
void PreintegrationBase::integration(const IMU &imu_pre, const IMU &imu_cur) {
    // 累积区间时间
    double dt = imu_cur.dt;
    delta_time_ += dt;  // 累加积分时间

    end_time_           = imu_cur.time;  // 更新结束时间
    current_state_.time = imu_cur.time;  // 更新当前状态时间

    // 连续状态积分，先计算位置速度再计算姿态

    // 位置速度积分
    // 计算考虑交叉项的速度增量（二阶龙格-库塔法）
    Vector3d dvfb = imu_cur.dvel + 0.5 * imu_cur.dtheta.cross(imu_cur.dvel) +
                    1.0 / 12.0 * (imu_pre.dtheta.cross(imu_cur.dvel) + imu_pre.dvel.cross(imu_cur.dtheta));
    // 将体坐标系下的速度增量转换到导航坐标系，并加上重力影响
    Vector3d dvel = current_state_.q.toRotationMatrix() * dvfb + gravity_ * dt;

    // 更新位置和速度
    current_state_.p += dt * current_state_.v + 0.5 * dt * dvel;  // 位置积分
    current_state_.v += dvel;  // 速度积分

    // 姿态积分
    // 计算考虑交叉项的角度增量（二阶龙格-库塔法）
    Vector3d dtheta = imu_cur.dtheta + 1.0 / 12.0 * imu_pre.dtheta.cross(imu_cur.dtheta);
    // 将角度增量转换为四元数并更新姿态
    current_state_.q *= Rotation::rotvec2quaternion(dtheta);
    current_state_.q.normalize();  // 归一化四元数保持单位长度
//————————————————————————————————————————————————————————————————————————————————  
    // 预积分计算（相对于参考状态的增量）
    // 将体坐标系下的速度增量转换到参考坐标系
    dvel = delta_state_.q.toRotationMatrix() * dvfb;
    // 预积分位置和速度增量
    delta_state_.p += dt * delta_state_.v + 0.5 * dt * dvel;  // 预积分位置增量
    delta_state_.v += dvel;  // 预积分速度增量

    // 预积分姿态增量
    delta_state_.q *= Rotation::rotvec2quaternion(dtheta);
    delta_state_.q.normalize();  // 归一化四元数保持单位长度
}

/**
 * @brief 添加新的IMU测量值并更新预积分
 * 将新的IMU数据加入缓冲区并执行积分处理
 * @param imu 新的IMU测量值
 */
void PreintegrationBase::addNewImu(const IMU &imu) {
    imu_buffer_.push_back(imu);  // 将新的IMU数据添加到缓冲区
    integrationProcess(imu_buffer_.size() - 1);  // 执行积分处理（由派生类实现具体逻辑）
}

/**
 * @brief 重新进行积分计算
 * 当状态发生变化时，使用现有IMU数据重新积分
 * @param state 新的状态值，用于重新初始化积分
 */
void PreintegrationBase::reintegration(IntegrationState &state) {
    current_state_ = std::move(state);  // 更新当前状态
    resetState(current_state_);  // 重置积分状态（由派生类实现）

    // 对缓冲区中的所有IMU数据重新执行积分过程
    for (size_t k = 1; k < imu_buffer_.size(); k++) {
        integrationProcess(k);  // 执行积分处理（由派生类实现具体逻辑）
    }
}

/**
 * @brief 补偿IMU数据中的偏置误差
 * 对IMU数据进行零偏校正
 * @param imu 输入的IMU数据
 * @return 补偿零偏后的IMU数据
 */
IMU PreintegrationBase::compensationBias(const IMU &imu) const {
    IMU imu_calib = imu;  // 复制原始IMU数据
    
    // 补偿陀螺仪零偏（角增量减去零偏*dt）
    imu_calib.dtheta -= imu_calib.dt * delta_state_.bg;
    // 补偿加速度计零偏（速度增量减去零偏*dt）
    imu_calib.dvel -= imu_calib.dt * delta_state_.ba;

    return imu_calib;  // 返回补偿后的IMU数据
}

/**
 * @brief 补偿IMU数据中的尺度因子误差
 * 对IMU数据进行刻度因子校正
 * @param imu 输入的IMU数据
 * @return 补偿刻度因子后的IMU数据
 */
IMU PreintegrationBase::compensationScale(const IMU &imu) const {
    IMU imu_calib = imu;  // 复制原始IMU数据

    // 对三个轴分别补偿刻度因子误差
    for (int k = 0; k < 3; k++) {
        // 角增量补偿刻度因子误差
        imu_calib.dtheta[k] *= (1.0 - delta_state_.sg[k]);
        // 速度增量补偿刻度因子误差
        imu_calib.dvel[k] *= (1.0 - delta_state_.sa[k]);
    }
    return imu_calib;  // 返回补偿后的IMU数据
}

/**
 * @brief 将积分状态转换为数据格式
 * 将状态结构体转换为连续内存布局的数据格式
 * @param state 输入的积分状态
 * @param data 输出的状态数据
 */
void PreintegrationBase::stateToData(const IntegrationState &state, IntegrationStateData &data) {
    data.time = state.time;  // 复制时间

    // 复制姿态信息（位置3维+四元数4维）
    memcpy(data.pose, state.p.data(), sizeof(double) * 3);  // 位置
    memcpy(data.pose + 3, state.q.coeffs().data(), sizeof(double) * 4);  // 四元数姿态

    // 复制混合状态信息（速度3维+陀螺仪零偏3维+加速度计零偏3维）
    memcpy(data.mix, state.v.data(), sizeof(double) * 3);  // 速度
    memcpy(data.mix + 3, state.bg.data(), sizeof(double) * 3);  // 陀螺仪零偏
    memcpy(data.mix + 6, state.ba.data(), sizeof(double) * 3);  // 加速度计零偏
}

/**
 * @brief 从数据格式恢复积分状态
 * 从连续内存布局的数据格式恢复为状态结构体
 * @param data 输入的状态数据
 * @param state 输出的积分状态
 */
void PreintegrationBase::stateFromData(const IntegrationStateData &data, IntegrationState &state) {
    state.time = data.time;  // 复制时间

    // 恢复姿态信息（位置3维+四元数4维）
    memcpy(state.p.data(), data.pose, sizeof(double) * 3);  // 位置
    memcpy(state.q.coeffs().data(), data.pose + 3, sizeof(double) * 4);  // 四元数姿态
    state.q.normalize();  // 归一化四元数

    // 恢复混合状态信息（速度3维+陀螺仪零偏3维+加速度计零偏3维）
    memcpy(state.v.data(), data.mix, sizeof(double) * 3);  // 速度
    memcpy(state.bg.data(), data.mix + 3, sizeof(double) * 3);  // 陀螺仪零偏
    memcpy(state.ba.data(), data.mix + 6, sizeof(double) * 3);  // 加速度计零偏
}