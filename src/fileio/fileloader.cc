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

#include "fileloader.h"

#include <absl/strings/str_split.h>
#include <iostream>

// 构造函数：初始化文件加载器并尝试打开文件
// @param filename 文件名
// @param columns 数据列数
// @param filetype 文件类型，默认为文本模式 (TEXT)
FileLoader::FileLoader(const string &filename, int columns, int filetype) {
    open(filename, columns, filetype);
}

// 打开文件以进行读取操作
// @param filename 文件名
// @param columns 数据列数
// @param filetype 文件类型，默认为文本模式 (TEXT)
// @return 如果成功打开文件则返回 true，否则返回 false
bool FileLoader::open(const string &filename, int columns, int filetype) {
    // 根据文件类型设置打开模式：文本模式仅输入，二进制模式输入且二进制
    auto type = filetype == TEXT ? std::ios_base::in : (std::ios_base::in | std::ios_base::binary);
    filefp_.open(filename, type);

    columns_  = columns;
    filetype_ = filetype;
    return isOpen();
}

// 从文件中加载单行数据
// @return 包含一行数据的向量
vector<double> FileLoader::load() {
    load_();

    return data_;
}

// 从文件中加载指定行数（epochs）的数据
// @param epochs 要加载的行数
// @return 包含多行数据的二维向量
vector<vector<double>> FileLoader::loadn(int epochs) {
    vector<vector<double>> datas;
    datas.clear();

    for (int k = 0; k < epochs; k++) {
        if (load_()) {
            datas.push_back(std::move(data_));
        } else {
            break;
        }
    }

    return datas;
}

// 从文件中加载单行数据到引用变量中
// @param data 用于存储读取数据的向量引用
// @return 如果成功读取数据则返回 true，否则返回 false
bool FileLoader::load(vector<double> &data) {
    if (load_()) {
        data = std::move(data_);
        return true;
    }

    return false;
}

// 从文件中加载指定行数（epochs）的数据到引用变量中
// @param data 用于存储读取数据的二维向量引用
// @param epochs 要加载的行数
// @return 如果成功读取数据则返回 true，否则返回 false
bool FileLoader::loadn(vector<vector<double>> &datas, int epochs) {
    datas.clear();

    for (int k = 0; k < epochs; k++) {
        if (load_()) {
            datas.push_back(std::move(data_));
        } else {
            break;
        }
    }

    return !datas.empty();
}

// 内部辅助函数：执行实际的数据读取操作
// @return 如果成功读取数据则返回 true，否则返回 false
bool FileLoader::load_() {
    // 检查是否到达文件末尾
    if (isEof())
        return false;

    // 预分配数据空间
    data_.resize(columns_);

    if (filetype_ == TEXT) {
        string line;
        // 读取一行文本
        std::getline(filefp_, line);
        if (line.empty())
            return false;

        // 使用 absl 分割字符串，支持逗号、空格、制表符作为分隔符，并跳过空白
        vector<string> splits = absl::StrSplit(line, absl::ByAnyChar(", \t"), absl::SkipWhitespace());

        data_.clear();
        // 将分割后的字符串转换为 double 并存入 data_
        for (auto &split : splits) {
            data_.push_back(strtod(split.data(), nullptr));
        }
    } else {
        // 二进制模式：直接读取原始 double 数据
        filefp_.read((char *) data_.data(), sizeof(double) * columns_);
    }

    return true;
}
