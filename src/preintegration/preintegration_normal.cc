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

#include "preintegration_normal.h"

#include "src/common/logging.h"

/**
 * @brief 普通预积分构造函数，初始化预积分对象
 * @param parameters 积分参数，包含IMU噪声模型等信息
 * @param imu0 初始IMU测量值
 * @param state 初始积分状态
 */
PreintegrationNormal::PreintegrationNormal(std::shared_ptr<IntegrationParameters> parameters, const IMU &imu0,
                                           IntegrationState state)
    : PreintegrationBase(std::move(parameters), imu0, std::move(state)) {

    // 重置状态，设置预积分的初始状态和雅可比矩阵
    resetState(current_state_, NUM_STATE);

    // 设置噪声矩阵，根据IMU参数初始化噪声协方差
    setNoiseMatrix();
}

/**
 * @brief 计算预积分残差
 * 计算当前状态与预积分预测之间的差异，形成残差向量
 * @param state0 起始状态
 * @param state1 结束状态
 * @param residuals 输出的残差向量
 * @return 信息矩阵乘以残差的结果
 */
Eigen::MatrixXd PreintegrationNormal::evaluate(const IntegrationState &state0, const IntegrationState &state1,
                                               double *residuals) {
    // 计算信息矩阵（协方差矩阵的逆的平方根）
    sqrt_information_ =
        Eigen::LLT<Eigen::Matrix<double, NUM_STATE, NUM_STATE>>(covariance_.inverse()).matrixL().transpose();

    // 映射残差向量为Eigen矩阵形式
    Eigen::Map<Eigen::Matrix<double, NUM_STATE, 1>> residual(residuals);

    // 从雅可比矩阵中提取偏导数项
    Matrix3d dp_dbg = jacobian_.block<3, 3>(0, 9);  // 位置对陀螺仪偏置的偏导
    Matrix3d dp_dba = jacobian_.block<3, 3>(0, 12); // 位置对加速度计偏置的偏导
    Matrix3d dv_dbg = jacobian_.block<3, 3>(3, 9);  // 速度对陀螺仪偏置的偏导
    Matrix3d dv_dba = jacobian_.block<3, 3>(3, 12); // 速度对加速度计偏置的偏导
    Matrix3d dq_dbg = jacobian_.block<3, 3>(6, 9);  // 姿态对陀螺仪偏置的偏导

    // 计算零偏误差
    Vector3d dbg = state0.bg - delta_state_.bg;  // 陀螺仪零偏误差
    Vector3d dba = state0.ba - delta_state_.ba;  // 加速度计零偏误差

    // 应用零偏校正，获得校正后的状态增量
    corrected_p_ = delta_state_.p + dp_dba * dba + dp_dbg * dbg;  // 校正后的位置增量
    corrected_v_ = delta_state_.v + dv_dba * dba + dv_dbg * dbg;  // 校正后的速度增量
    corrected_q_ = delta_state_.q * Rotation::rotvec2quaternion(dq_dbg * dbg);  // 校正后的姿态增量

    // 计算残差向量
    // 位置残差：理论位置变化 - 预积分预测位置
    residual.block<3, 1>(0, 0) = state0.q.inverse() * (state1.p - state0.p - state0.v * delta_time_ -
                                                       0.5 * gravity_ * delta_time_ * delta_time_) -
                                 corrected_p_;
    // 速度残差：理论速度变化 - 预积分预测速度
    residual.block<3, 1>(3, 0)  = state0.q.inverse() * (state1.v - state0.v - gravity_ * delta_time_) - corrected_v_;
    // 姿态残差：理论姿态变化 - 预积分预测姿态
    residual.block<3, 1>(6, 0)  = 2 * (corrected_q_.inverse() * state0.q.inverse() * state1.q).vec();
    // 陀螺仪零偏残差：结束时刻零偏 - 起始时刻零偏
    residual.block<3, 1>(9, 0)  = state1.bg - state0.bg;
    // 加速度计零偏残差：结束时刻零偏 - 起始时刻零偏
    residual.block<3, 1>(12, 0) = state1.ba - state0.ba;

    // 应用信息矩阵权重
    residual = sqrt_information_ * residual;
    return residual;
}

/**
 * @brief 计算相对于起始姿态的雅可比矩阵
 * @param state0 起始状态
 * @param state1 结束状态
 * @param jacobian 输出的雅可比矩阵
 * @return 加权后的雅可比矩阵
 */
Eigen::MatrixXd PreintegrationNormal::residualJacobianPose0(const IntegrationState &state0,
                                                            const IntegrationState &state1, double *jacobian) {
    // 映射雅可比矩阵为Eigen矩阵形式
    Eigen::Map<Eigen::Matrix<double, NUM_STATE, NUM_POSE, Eigen::RowMajor>> jaco(jacobian);
    jaco.setZero();

    // 位置对起始姿态的偏导
    jaco.block(0, 0, 3, 3) = -state0.q.inverse().toRotationMatrix();
    // 位置对起始姿态角度的偏导
    jaco.block(0, 3, 3, 3) =
        Rotation::skewSymmetric(state0.q.inverse() * (state1.p - state0.p - state0.v * delta_time_ -
                                                      0.5 * gravity_ * delta_time_ * delta_time_));
    // 速度对起始姿态角度的偏导
    jaco.block(3, 3, 3, 3) =
        Rotation::skewSymmetric(state0.q.inverse() * (state1.v - state0.v - gravity_ * delta_time_));
    // 姿态对起始姿态角度的偏导
    jaco.block(6, 3, 3, 3) =
        -(Rotation::quaternionleft(state1.q.inverse() * state0.q) * Rotation::quaternionright(corrected_q_))
             .bottomRightCorner<3, 3>();

    // 应用信息矩阵权重
    jaco = sqrt_information_ * jaco;
    return jaco;
}

/**
 * @brief 计算相对于结束姿态的雅可比矩阵
 * @param state0 起始状态
 * @param state1 结束状态
 * @param jacobian 输出的雅可比矩阵
 * @return 加权后的雅可比矩阵
 */
Eigen::MatrixXd PreintegrationNormal::residualJacobianPose1(const IntegrationState &state0,
                                                            const IntegrationState &state1, double *jacobian) {
    // 映射雅可比矩阵为Eigen矩阵形式
    Eigen::Map<Eigen::Matrix<double, NUM_STATE, NUM_POSE, Eigen::RowMajor>> jaco(jacobian);
    jaco.setZero();

    // 位置对结束姿态的偏导
    jaco.block(0, 0, 3, 3) = state0.q.inverse().toRotationMatrix();
    // 姿态对结束姿态角度的偏导
    jaco.block(6, 3, 3, 3) =
        Rotation::quaternionleft(corrected_q_.inverse() * state0.q.inverse() * state1.q).bottomRightCorner<3, 3>();

    // 应用信息矩阵权重
    jaco = sqrt_information_ * jaco;
    return jaco;
}

/**
 * @brief 计算相对于起始混合状态（速度、零偏）的雅可比矩阵
 * @param state0 起始状态
 * @param state1 结束状态
 * @param jacobian 输出的雅可比矩阵
 * @return 加权后的雅可比矩阵
 */
Eigen::MatrixXd PreintegrationNormal::residualJacobianMix0(const IntegrationState &state0,
                                                           const IntegrationState &state1, double *jacobian) {
    // 映射雅可比矩阵为Eigen矩阵形式
    Eigen::Map<Eigen::Matrix<double, NUM_STATE, NUM_MIX, Eigen::RowMajor>> jaco(jacobian);
    jaco.setZero();

    // 从雅可比矩阵中提取偏导数项
    Eigen::Matrix3d dp_dbg = jacobian_.block<3, 3>(0, 9);
    Eigen::Matrix3d dp_dba = jacobian_.block<3, 3>(0, 12);
    Eigen::Matrix3d dv_dbg = jacobian_.block<3, 3>(3, 9);
    Eigen::Matrix3d dv_dba = jacobian_.block<3, 3>(3, 12);
    Eigen::Matrix3d dq_dbg = jacobian_.block<3, 3>(6, 9);

    // 位置对起始速度的偏导
    jaco.block(0, 0, 3, 3) = -state0.q.inverse().toRotationMatrix() * delta_time_;
    // 位置对陀螺仪零偏的偏导
    jaco.block(0, 3, 3, 3) = -dp_dbg;
    // 位置对加速度计零偏的偏导
    jaco.block(0, 6, 3, 3) = -dp_dba;
    // 速度对起始速度的偏导
    jaco.block(3, 0, 3, 3) = -state0.q.inverse().toRotationMatrix();
    // 速度对陀螺仪零偏的偏导
    jaco.block(3, 3, 3, 3) = -dv_dbg;
    // 速度对加速度计零偏的偏导
    jaco.block(3, 6, 3, 3) = -dv_dba;
    // 姿态对陀螺仪零偏的偏导
    jaco.block(6, 3, 3, 3) =
        -Rotation::quaternionleft(state1.q.inverse() * state0.q * delta_state_.q).bottomRightCorner<3, 3>() * dq_dbg;
    // 陀螺仪零偏对自身变化的偏导
    jaco.block(9, 3, 3, 3)  = -Eigen::Matrix3d::Identity();
    // 加速度计零偏对自身变化的偏导
    jaco.block(12, 6, 3, 3) = -Eigen::Matrix3d::Identity();

    // 应用信息矩阵权重
    jaco = sqrt_information_ * jaco;
    return jaco;
}

/**
 * @brief 计算相对于结束混合状态（速度、零偏）的雅可比矩阵
 * @param state0 起始状态
 * @param state1 结束状态
 * @param jacobian 输出的雅可比矩阵
 * @return 加权后的雅可比矩阵
 */
Eigen::MatrixXd PreintegrationNormal::residualJacobianMix1(const IntegrationState &state0,
                                                           const IntegrationState &state1, double *jacobian) {
    // 映射雅可比矩阵为Eigen矩阵形式
    Eigen::Map<Eigen::Matrix<double, NUM_STATE, NUM_MIX, Eigen::RowMajor>> jaco(jacobian);
    jaco.setZero();

    // 速度对结束速度的偏导
    jaco.block(3, 0, 3, 3)  = state0.q.inverse().toRotationMatrix();
    // 陀螺仪零偏对自身变化的偏导
    jaco.block(9, 3, 3, 3)  = Eigen::Matrix3d::Identity();
    // 加速度计零偏对自身变化的偏导
    jaco.block(12, 6, 3, 3) = Eigen::Matrix3d::Identity();

    // 应用信息矩阵权重
    jaco = sqrt_information_ * jaco;
    return jaco;
}

/**
 * @brief 获取残差维数
 * @return 残差向量的维数（15维：位置3+速度3+姿态3+陀螺仪零偏3+加速度计零偏3）
 */
int PreintegrationNormal::numResiduals() {
    return NUM_STATE;
}

/**
 * @brief 获取参数块的维数组成
 * @return 参数块维数的向量，表示每个参数块的维度
 */
vector<int> PreintegrationNormal::numBlocksParameters() {
    return std::vector<int>{NUM_POSE, NUM_MIX, NUM_POSE, NUM_MIX};  // 起始姿态+起始混合状态+结束姿态+结束混合状态
}

/**
 * @brief 将积分状态转换为数据格式
 * @param state 输入的积分状态
 * @return 转换后的状态数据
 */
IntegrationStateData PreintegrationNormal::stateToData(const IntegrationState &state) {
    IntegrationStateData data;
    PreintegrationBase::stateToData(state, data);  // 调用基类的转换方法
    return data;
}

/**
 * @brief 从数据格式恢复积分状态
 * @param data 输入的状态数据
 * @return 恢复后的积分状态
 */
IntegrationState PreintegrationNormal::stateFromData(const IntegrationStateData &data) {
    IntegrationState state;
    PreintegrationBase::stateFromData(data, state);  // 调用基类的恢复方法
    return state;
}

/**
 * @brief 从参数指针构建状态
 * 从优化变量中重构起始和结束状态
 * @param parameters 参数指针数组
 * @param state0 输出的起始状态
 * @param state1 输出的结束状态
 */
void PreintegrationNormal::constructState(const double *const *parameters, IntegrationState &state0,
                                          IntegrationState &state1) {
    // 从参数中构建起始状态
    state0 = IntegrationState{
        .p  = {parameters[0][0], parameters[0][1], parameters[0][2]},      // 位置 (x, y, z)
        .q  = {parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]},  // 四元数姿态 (w, x, y, z)
        .v  = {parameters[1][0], parameters[1][1], parameters[1][2]},      // 速度 (vx, vy, vz)
        .bg = {parameters[1][3], parameters[1][4], parameters[1][5]},      // 陀螺仪零偏 (bgx, bgy, bgz)
        .ba = {parameters[1][6], parameters[1][7], parameters[1][8]},      // 加速度计零偏 (bax, bay, baz)
    };

    // 从参数中构建结束状态
    state1 = IntegrationState{
        .p  = {parameters[2][0], parameters[2][1], parameters[2][2]},      // 位置 (x, y, z)
        .q  = {parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]},  // 四元数姿态 (w, x, y, z)
        .v  = {parameters[3][0], parameters[3][1], parameters[3][2]},      // 速度 (vx, vy, vz)
        .bg = {parameters[3][3], parameters[3][4], parameters[3][5]},      // 陀螺仪零偏 (bgx, bgy, bgz)
        .ba = {parameters[3][6], parameters[3][7], parameters[3][8]},      // 加速度计零偏 (bax, bay, baz)
    };
}

/**
 * @brief 执行具体的积分过程
 * 对缓冲区中的IMU数据进行积分计算，并更新雅可比矩阵和协方差矩阵
 * @param index IMU数据在缓冲区中的索引
 */
void PreintegrationNormal::integrationProcess(unsigned long index) {
    // 补偿前一帧和当前帧的IMU数据中的零偏
    IMU imu_pre = compensationBias(imu_buffer_[index - 1]);  // 前一帧IMU数据
    IMU imu_cur = compensationBias(imu_buffer_[index]);      // 当前帧IMU数据

    // 执行连续状态积分和预积分计算
    integration(imu_pre, imu_cur);

    // 更新系统状态雅可比矩阵和协方差矩阵
    updateJacobianAndCovariance(imu_pre, imu_cur);
}

/**
 * @brief 重置积分状态
 * @param state 用于重置的新状态
 */
void PreintegrationNormal::resetState(const IntegrationState &state) {
    resetState(state, NUM_STATE);  // 调用带维数参数的重置函数
}

/**
 * @brief 更新雅可比矩阵和协方差矩阵
 * 基于IMU测量值更新预积分的不确定性传播
 * @param imu_pre 前一帧IMU数据
 * @param imu_cur 当前帧IMU数据
 */
void PreintegrationNormal::updateJacobianAndCovariance(const IMU &imu_pre, const IMU &imu_cur) {
    // 状态向量: [dp, dv, dq, dbg, dba]
    // 噪声向量: [nw, na, nbg, nba]

    // 初始化状态转移矩阵
    Eigen::MatrixXd phi = Eigen::MatrixXd::Zero(NUM_STATE, NUM_STATE);

    double dt = imu_cur.dt;  // 时间步长

    // 构建状态转移矩阵phi = I + F * dt
    phi.block<3, 3>(0, 0)   = Matrix3d::Identity();  // dp对dp的偏导
    phi.block<3, 3>(0, 3)   = Matrix3d::Identity() * dt;  // dp对dv的偏导
    phi.block<3, 3>(3, 3)   = Matrix3d::Identity();  // dv对dv的偏导
    phi.block<3, 3>(3, 6)   = -delta_state_.q.toRotationMatrix() * Rotation::skewSymmetric(imu_cur.dvel);  // dv对dq的偏导
    phi.block<3, 3>(3, 12)  = -delta_state_.q.toRotationMatrix() * dt;  // dv对dba的偏导
    phi.block<3, 3>(6, 6)   = Matrix3d::Identity() - Rotation::skewSymmetric(imu_cur.dtheta);  // dq对dq的偏导
    phi.block<3, 3>(6, 9)   = -Matrix3d::Identity() * dt;  // dq对dbg的偏导
    phi.block<3, 3>(9, 9)   = Matrix3d::Identity() * (1 - dt / parameters_->corr_time);  // dbg对dbg的偏导
    phi.block<3, 3>(12, 12) = Matrix3d::Identity() * (1 - dt / parameters_->corr_time);  // dba对dba的偏导

    // 更新雅可比矩阵: J = phi * J
    jacobian_ = phi * jacobian_;

    // 构建噪声驱动矩阵G
    Eigen::MatrixXd gt = Eigen::MatrixXd::Zero(NUM_STATE, NUM_NOISE);

    gt.block<3, 3>(3, 3)  = delta_state_.q.toRotationMatrix();  // 速度对加速度噪声的影响
    gt.block<3, 3>(6, 0)  = Matrix3d::Identity();  // 姿态对角速度噪声的影响
    gt.block<3, 3>(9, 6)  = Matrix3d::Identity();  // 陀螺仪零偏对陀螺仪零偏噪声的影响
    gt.block<3, 3>(12, 9) = Matrix3d::Identity();  // 加速度计零偏对加速度计零偏噪声的影响

    // 计算离散化的噪声协方差矩阵Qk
    Eigen::MatrixXd Qk =
        0.5 * dt * (phi * gt * noise_ * gt.transpose() + gt * noise_ * gt.transpose() * phi.transpose());
    // 更新协方差矩阵: P = phi * P * phi^T + Qk
    covariance_ = phi * covariance_ * phi.transpose() + Qk;
}

/**
 * @brief 重置积分状态（带维数参数）
 * @param state 用于重置的状态
 * @param num 状态向量的维数
 */
void PreintegrationNormal::resetState(const IntegrationState &state, int num) {
    delta_time_ = 0;  // 重置积分时间
    delta_state_.p.setZero();  // 重置位置增量
    delta_state_.q.setIdentity();  // 重置姿态增量
    delta_state_.v.setZero();  // 重置速度增量
    delta_state_.bg = state.bg;  // 初始化陀螺仪零偏
    delta_state_.ba = state.ba;  // 初始化加速度计零偏

    jacobian_.setIdentity(num, num);  // 初始化雅可比矩阵为单位阵
    covariance_.setZero(num, num);    // 初始化协方差矩阵为零矩阵
}

/**
 * @brief 设置噪声矩阵
 * 根据IMU参数设置噪声协方差矩阵
 */
void PreintegrationNormal::setNoiseMatrix() {
    noise_.setIdentity(NUM_NOISE, NUM_NOISE);  // 初始化噪声矩阵为单位阵
    // 角速度白噪声
    noise_.block<3, 3>(0, 0) *= parameters_->gyr_arw * parameters_->gyr_arw; // 陀螺仪角度随机游走系数的平方
    // 加速度白噪声
    noise_.block<3, 3>(3, 3) *= parameters_->acc_vrw * parameters_->acc_vrw; // 加速度计速度随机游走系数的平方
    // 陀螺仪零偏随机游走
    noise_.block<3, 3>(6, 6) *=
        2 * parameters_->gyr_bias_std * parameters_->gyr_bias_std / parameters_->corr_time; // 陀螺仪零偏标准差的平方
    // 加速度计零偏随机游走
    noise_.block<3, 3>(9, 9) *=
        2 * parameters_->acc_bias_std * parameters_->acc_bias_std / parameters_->corr_time; // 加速度计零偏标准差的平方
}

/**
 * @brief 获取IMU误差的残差维数
 * @return IMU误差残差的维数（6维：3维陀螺仪零偏+3维加速度计零偏）
 */
int PreintegrationNormal::imuErrorNumResiduals() {
    return 6;
}

/**
 * @brief 获取IMU误差参数块的维数组成
 * @return IMU误差参数块维数的向量
 */
vector<int> PreintegrationNormal::imuErrorNumBlocksParameters() {
    return std::vector<int>{NUM_MIX};  // 混合状态参数块（速度+零偏）
}

/**
 * @brief 计算IMU误差
 * @param parameters 参数指针数组
 * @param residuals 输出的误差向量
 */
void PreintegrationNormal::imuErrorEvaluate(const double *const *parameters) {
    // 计算IMU零偏的误差，使用先验约束
    residuals[0] = parameters[0][3] / IMU_GRY_BIAS_STD;  // x轴陀螺仪零偏
    residuals[1] = parameters[0][4] / IMU_GRY_BIAS_STD;  // y轴陀螺仪零偏
    residuals[2] = parameters[0][5] / IMU_GRY_BIAS_STD;  // z轴陀螺仪零偏
    residuals[3] = parameters[0][6] / IMU_ACC_BIAS_STD;  // x轴加速度计零偏
    residuals[4] = parameters[0][7] / IMU_ACC_BIAS_STD;  // y轴加速度计零偏
    residuals[5] = parameters[0][8] / IMU_ACC_BIAS_STD;  // z轴加速度计零偏
}

/**
 * @brief 计算IMU误差的雅可比矩阵
 * @param jacobian 输出的雅可比矩阵
 */
void PreintegrationNormal::imuErrorJacobian(double *jacobian) {
    // 映射雅可比矩阵为Eigen矩阵形式
    Eigen::Map<Eigen::Matrix<double, 6, NUM_MIX, Eigen::RowMajor>> jaco(jacobian);

    jaco.setZero();

    // 设置对陀螺仪零偏的偏导
    jaco(0, 3) = 1.0 / IMU_GRY_BIAS_STD;  // x轴陀螺仪零偏
    jaco(1, 4) = 1.0 / IMU_GRY_BIAS_STD;  // y轴陀螺仪零偏
    jaco(2, 5) = 1.0 / IMU_GRY_BIAS_STD;  // z轴陀螺仪零偏
    // 设置对加速度计零偏的偏导
    jaco(3, 6) = 1.0 / IMU_ACC_BIAS_STD;  // x轴加速度计零偏
    jaco(4, 7) = 1.0 / IMU_ACC_BIAS_STD;  // y轴加速度计零偏
    jaco(5, 8) = 1.0 / IMU_ACC_BIAS_STD;  // z轴加速度计零偏
}