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

#include "filesaver.h"

#include <absl/strings/str_format.h>

// 构造函数：初始化文件保存器并尝试打开文件
// @param filename 文件名
// @param columns 数据列数
// @param filetype 文件类型，默认为文本模式 (TEXT)
FileSaver::FileSaver(const string &filename, int columns, int filetype) {
    open(filename, columns, filetype);
}

// 打开文件以进行写入操作
// @param filename 文件名
// @param columns 数据列数
// @param filetype 文件类型，默认为文本模式 (TEXT)
// @return 如果成功打开文件则返回 true，否则返回 false
bool FileSaver::open(const string &filename, int columns, int filetype) {
    // 根据文件类型设置打开模式：文本模式仅输出，二进制模式输出且二进制
    auto type = filetype == TEXT ? std::ios_base::out : (std::ios_base::out | std::ios_base::binary);
    filefp_.open(filename, type);

    columns_  = columns;
    filetype_ = filetype;

    return isOpen();
}

// 将单行数据写入文件
// @param data 包含一行数据的向量
void FileSaver::dump(const vector<double> &data) {
    dump_(data);
}

// 将多行数据写入文件
// @param data 包含多行数据的二维向量
void FileSaver::dumpn(const vector<vector<double>> &data) {
    for (const auto &k : data) {
        dump_(k);
    }
}

// 内部辅助函数：执行实际的数据写入操作
// @param data 要写入的数据向量
void FileSaver::dump_(const vector<double> &data) {
    if (filetype_ == TEXT) {
        string line;

        // 定义格式化字符串：固定宽度15，保留9位小数，左对齐
        constexpr absl::string_view format = "%-15.9lf ";

        // 格式化第一个元素
        line = absl::StrFormat(format, data[0]);
        // 格式化剩余元素并追加到行字符串
        for (size_t k = 1; k < data.size(); k++) {
            absl::StrAppendFormat(&line, format, data[k]);
        }

        // 写入行数据并换行
        filefp_ << line << "\n";
    } else {
        // 二进制模式：直接写入原始 double 数据
        filefp_.write(reinterpret_cast<const char *>(data.data()), sizeof(double) * data.size());
    }
}
