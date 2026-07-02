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

#ifndef FILEBASE_H
#define FILEBASE_H

#include <fstream>
#include <vector>

using std::string;
using std::vector;

// 文件操作基类，封装了基本的文件流操作和状态管理
class FileBase {

public:
    // 文件类型常量：文本模式
    static const int TEXT   = 0;
    // 文件类型常量：二进制模式
    static const int BINARY = 1;

    // 默认构造函数
    FileBase() = default;
    
    // 析构函数：确保在对象销毁时关闭已打开的文件流
    ~FileBase() {
        if (isOpen())
            filefp_.close();
    }

    // 关闭文件流
    void close() {
        filefp_.close();
    }

    // 检查文件是否已打开
    bool isOpen() {
        return filefp_.is_open();
    }

    // 检查是否到达文件末尾 (EOF)
    bool isEof() {
        return filefp_.eof();
    }

    // 获取底层的 fstream 对象引用，用于更高级的文件操作
    std::fstream &fstream() {
        return filefp_;
    }

    // 获取文件的列数（通常用于格式化数据文件）
    int columns() const {
        return columns_;
    }

protected:
    // 文件流对象
    std::fstream filefp_;
    
    // 文件类型标识 (TEXT 或 BINARY)
    int filetype_ = TEXT;

    // 数据列数
    int columns_ = 0;
};

#endif // FILEBASE_H