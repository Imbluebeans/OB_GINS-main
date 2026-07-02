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

#ifndef GNSSFILELOADER_H
#define GNSSFILELOADER_H

#include "fileloader.h"
#include "src/common/angle.h"
#include "src/common/types.h"

class GnssFileLoader : public FileLoader {

public:
    // 禁用默认构造函数，强制要求提供文件名
    GnssFileLoader() = delete;
    
    // 构造函数：初始化GNSS文件加载器
    // @param filename GNSS数据文件名
    // @param columns 数据列数，默认为7 (时间, 纬度, 经度, 高度, std_lat, std_lon, std_alt)
    explicit GnssFileLoader(const string &filename, int columns = 7) {
        open(filename, columns, FileLoader::TEXT);
    }

    // 读取下一行GNSS数据并解析为GNSS结构体
    // @return 包含时间、位置(BLH)和标准差的GNSS数据结构引用
    const GNSS &next() {
        data_ = load();

        gnss_.time = data_[0];
        memcpy(gnss_.blh.data(), &data_[1], 3 * sizeof(double));

        // 根据列数判断是否包含速度信息或不同的标准差布局
        // 7列: 时间, lat, lon, alt, std_lat, std_lon, std_alt
        // 13列或其他: 可能包含速度或其他字段，标准差偏移量不同
        if (data_.size() == 7) {
            memcpy(gnss_.std.data(), &data_[4], 3 * sizeof(double));
        } else {
            memcpy(gnss_.std.data(), &data_[7], 3 * sizeof(double));
        }
        
        // 将纬度(B)和经度(L)从度转换为弧度
        gnss_.blh[0] *= D2R;
        gnss_.blh[1] *= D2R;

        return gnss_;
    }

private:
    // 缓存当前解析的GNSS数据
    GNSS gnss_;
    
    // 缓存从文件读取的原始数据行
    vector<double> data_;
};

#endif // GNSSFILELOADER_H
