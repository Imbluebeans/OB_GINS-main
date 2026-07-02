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

#ifndef IMUFILELOADER_H
#define IMUFILELOADER_H

#include "fileloader.h"
#include "src/common/types.h"

class ImuFileLoader : public FileLoader {

public:
    // 禁用默认构造函数，强制要求提供文件名和列数
    ImuFileLoader() = delete;
    
    // 构造函数：初始化IMU文件加载器
    // @param filename IMU数据文件名
    // @param columns 数据列数
    // @param rate IMU采样率(Hz)，用于计算默认时间间隔dt，默认为200Hz
    ImuFileLoader(const string &filename, int columns, int rate = 200) {
        open(filename, columns, FileLoader::TEXT);

        // 计算标称时间间隔
        dt_ = 1.0 / (double) rate;

        imu_.time = 0;
    }

    // 读取下一行IMU数据并解析为IMU结构体
    // @return 包含时间、角增量、速度增量和时间间隔的IMU数据结构引用
    const IMU &next() {
        // 保存上一时刻的IMU数据，用于计算时间差
        imu_pre_ = imu_;

        data_ = load();

        imu_.time = data_[0];
        // 解析角增量 (dtheta)
        memcpy(imu_.dtheta.data(), &data_[1], 3 * sizeof(double));
        // 解析速度增量 (dvel)
        memcpy(imu_.dvel.data(), &data_[4], 3 * sizeof(double));

        // 计算实际时间间隔 dt
        double dt = imu_.time - imu_pre_.time;
        // 如果时间跳变过大（如重启或数据缺失），使用标称dt，否则使用实际计算值
        if (dt < 0.1) {
            imu_.dt = dt;
        } else {
            imu_.dt = dt_;
        }

        // 解析里程计速度增量 (odovel)
        // 8列格式: ..., odo_vel_left
        // 9列格式: ..., odo_vel_left, odo_vel_right (取平均)
        if (columns_ == 8) {
            imu_.odovel = data_[7] * imu_.dt;
        } else if (columns_ == 9) {
            imu_.odovel = 0.5 * (data_[7] + data_[8]) * imu_.dt;
        }

        return imu_;
    }

private:
    // 标称时间间隔 (1/rate)
    double dt_;

    // 当前IMU数据结构和前一时刻IMU数据结构
    IMU imu_, imu_pre_;
    
    // 缓存从文件读取的原始数据行
    vector<double> data_;
};

#endif // IMUFILELOADER_H
