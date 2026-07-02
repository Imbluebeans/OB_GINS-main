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

#ifndef PREINTEGRATION_H
#define PREINTEGRATION_H

#include "preintegration_base.h"
#include "preintegration_earth.h"
#include "preintegration_earth_odo.h"
#include "preintegration_normal.h"
#include "preintegration_odo.h"

/**
 * @brief 预积分工厂类，提供创建不同类型预积分对象的接口
 * 该类实现了工厂模式，根据配置选项创建相应类型的预积分对象
 * 支持普通预积分、里程计辅助预积分、考虑地球自转的预积分及其组合
 */
class Preintegration {

public:
    Preintegration() = default;

    /**
     * @brief 预积分选项枚举，定义了可用的预积分类型
     * 通过位运算组合实现不同预积分功能的灵活配置
     */
    enum PreintegrationOptions {
        PREINTEGRATION_NORMAL    = 0,  // 普通预积分，仅考虑基本IMU误差模型
        PREINTEGRATION_ODO       = 1,  // 里程计辅助预积分，在普通预积分基础上增加里程计信息
        PREINTEGRATION_EARTH     = 2,  // 地球自转补偿预积分，考虑地球自转效应
        PREINTEGRATION_EARTH_ODO = 3,  // 组合预积分，同时包含里程计辅助和地球自转补偿
    };

    /**
     * @brief 根据功能开关获取预积分选项
     * @param isuseodo 是否使用里程计辅助
     * @param isearth 是否考虑地球自转效应
     * @return 对应的预积分选项枚举值
     */
    static PreintegrationOptions getOptions(bool isuseodo, bool isearth) {
        int options = PREINTEGRATION_NORMAL;

        if (isuseodo) {
            options += PREINTEGRATION_ODO;
        }
        if (isearth) {
            options += PREINTEGRATION_EARTH;
        }

        return static_cast<PreintegrationOptions>(options);
    }

    /**
     * @brief 创建预积分对象的工厂方法
     * 根据预积分选项创建相应类型的预积分实例
     * @param parameters 积分参数，包含IMU噪声模型等
     * @param imu0 初始IMU测量值
     * @param state 初始状态
     * @param options 预积分选项
     * @return 预积分对象的智能指针
     */
    static std::shared_ptr<PreintegrationBase>
        createPreintegration(const std::shared_ptr<IntegrationParameters> &parameters, const IMU &imu0,
                             const IntegrationState &state, PreintegrationOptions options) {
        std::shared_ptr<PreintegrationBase> preintegration;

        if (options == PREINTEGRATION_NORMAL) {
            preintegration = std::make_shared<PreintegrationNormal>(parameters, imu0, state);
        } else if (options == PREINTEGRATION_ODO) {
            preintegration = std::make_shared<PreintegrationOdo>(parameters, imu0, state);
        } else if (options == PREINTEGRATION_EARTH) {
            preintegration = std::make_shared<PreintegrationEarth>(parameters, imu0, state);
        } else if (options == PREINTEGRATION_EARTH_ODO) {
            preintegration = std::make_shared<PreintegrationEarthOdo>(parameters, imu0, state);
        }

        return preintegration;
    }

    /**
     * @brief 获取姿态参数的数量
     * @return 姿态参数维度（位置3维+姿态四元数4维=7维）
     */
    static int numPoseParameter() {
        return PreintegrationBase::NUM_POSE;
    }

    /**
     * @brief 将积分状态转换为数据格式
     * 根据预积分选项调用相应的转换方法
     * @param state 输入的积分状态
     * @param options 预积分选项
     * @return 转换后的状态数据
     */
    static IntegrationStateData stateToData(const IntegrationState &state, PreintegrationOptions options) {
        if (options == PREINTEGRATION_NORMAL) {
            return PreintegrationNormal::stateToData(state);
        } else if (options == PREINTEGRATION_ODO) {
            return PreintegrationOdo::stateToData(state);
        } else if (options == PREINTEGRATION_EARTH) {
            return PreintegrationEarth::stateToData(state);
        } else if (options == PREINTEGRATION_EARTH_ODO) {
            return PreintegrationEarthOdo::stateToData(state);
        }
        return {};
    }

    /**
     * @brief 从数据格式恢复积分状态
     * 根据预积分选项调用相应的恢复方法
     * @param data 输入的状态数据
     * @param options 预积分选项
     * @return 恢复后的积分状态
     */
    static IntegrationState stateFromData(const IntegrationStateData &data, PreintegrationOptions options) {
        if (options == PREINTEGRATION_NORMAL) {
            return PreintegrationNormal::stateFromData(data);
        } else if (options == PREINTEGRATION_ODO) {
            return PreintegrationOdo::stateFromData(data);
        } else if (options == PREINTEGRATION_EARTH) {
            return PreintegrationEarth::stateFromData(data);
        } else if (options == PREINTEGRATION_EARTH_ODO) {
            return PreintegrationEarthOdo::stateFromData(data);
        }

        return {};
    }

    /**
     * @brief 获取混合参数的数量（速度、陀螺仪偏置、加速度计偏置等）
     * 根据预积分选项返回对应的混合参数维度
     * @param options 预积分选项
     * @return 混合参数的维度
     */
    static int numMixParameter(PreintegrationOptions options) {
        int num = 0;
        if (options == PREINTEGRATION_NORMAL) {
            num = PreintegrationNormal::NUM_MIX;
        } else if (options == PREINTEGRATION_ODO) {
            num = PreintegrationOdo::NUM_MIX;
        } else if (options == PREINTEGRATION_EARTH) {
            num = PreintegrationEarth::NUM_MIX;
        } else if (options == PREINTEGRATION_EARTH_ODO) {
            num = PreintegrationEarthOdo::NUM_MIX;
        }
        return num;
    }
};

#endif // PREINTEGRATION_H