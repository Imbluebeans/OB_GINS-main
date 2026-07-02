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

#ifndef FILELOADER_H
#define FILELOADER_H

#include "filebase.h"

class FileLoader : public FileBase {

public:
    // 默认构造函数
    FileLoader() = default;
    
    // 构造函数：初始化文件加载器
    // @param filename 文件名
    // @param columns 数据列数
    // @param filetype 文件类型，默认为文本模式 (TEXT)
    FileLoader(const string &filename, int columns, int filetype = TEXT);

    // 打开文件以进行读取操作
    // @param filename 文件名
    // @param columns 数据列数
    // @param filetype 文件类型，默认为文本模式 (TEXT)
    // @return 如果成功打开文件则返回 true，否则返回 false
    bool open(const string &filename, int columns, int filetype = TEXT);

    // 从文件中加载单行数据
    // @return 包含一行数据的向量
    vector<double> load();
    
    // 从文件中加载指定行数（epochs）的数据
    // @param epochs 要加载的行数
    // @return 包含多行数据的二维向量
    vector<vector<double>> loadn(int epochs);

    // 从文件中加载单行数据到引用变量中
    // @param data 用于存储读取数据的向量引用
    // @return 如果成功读取数据则返回 true，否则返回 false
    bool load(vector<double> &data);
    
    // 从文件中加载指定行数（epochs）的数据到引用变量中
    // @param data 用于存储读取数据的二维向量引用
    // @param epochs 要加载的行数
    // @return 如果成功读取数据则返回 true，否则返回 false
    bool loadn(vector<vector<double>> &data, int epochs);

private:
    // 缓存最近一次读取的单行数据
    vector<double> data_;

    // 内部辅助函数：执行实际的数据读取操作
    // @return 如果成功读取数据则返回 true，否则返回 false
    bool load_();
};

#endif // FILELOADER_H