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

#ifndef FILESAVER_H
#define FILESAVER_H

#include <fstream>
#include <string>
#include <vector>

#include <absl/strings/string_view.h>

#include "filebase.h"

class FileSaver : public FileBase {

public:
    // 默认构造函数
    FileSaver() = default;
    
    // 构造函数：初始化文件保存器
    // @param filename 文件名
    // @param columns 数据列数
    // @param filetype 文件类型，默认为文本模式 (TEXT)
    FileSaver(const string &filename, int columns, int filetype = TEXT);

    // 打开文件以进行写入操作
    // @param filename 文件名
    // @param columns 数据列数
    // @param filetype 文件类型，默认为文本模式 (TEXT)
    // @return 如果成功打开文件则返回 true，否则返回 false
    bool open(const string &filename, int columns, int filetype = TEXT);

    // 将单行数据写入文件
    // @param data 包含一行数据的向量
    void dump(const vector<double> &data);
    
    // 将多行数据写入文件
    // @param data 包含多行数据的二维向量
    void dumpn(const vector<vector<double>> &data);

private:
    // 内部辅助函数：执行实际的数据写入操作
    // @param data 要写入的数据向量
    void dump_(const vector<double> &data);
};

#endif // FILESAVER_H
