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

#ifndef EARTH_H
#define EARTH_H

#include "types.h"

#include <Eigen/Geometry>

using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

const double WGS84_WIE = 7.2921151467E-5;       // 地球自转角速度
const double WGS84_F   = 0.0033528106647474805; // 扁率
const double WGS84_RA  = 6378137.0000000000;    // 长半轴a
const double WGS84_RB  = 6356752.3142451793;    // 短半轴b
const double WGS84_GM0 = 398600441800000.00;    // 地球引力常数
const double WGS84_E1  = 0.0066943799901413156; // 第一偏心率平方
const double WGS84_E2  = 0.0067394967422764341; // 第二偏心率平方

class Earth {

public:
    /**
     * @brief 计算给定点的重力加速度
     * 
     * 该函数根据Somigliana重力公式计算给定地理坐标点的重力加速度
     * 
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @return 该点的重力加速度值(m/s²)
     */
    static double gravity(const Vector3d &blh) {

        double sin2 = sin(blh[0]);
        sin2 *= sin2;

        return 9.7803267715 * (1 + 0.0052790414 * sin2 + 0.0000232718 * sin2 * sin2) +
               blh[2] * (0.0000000043977311 * sin2 - 0.0000030876910891) + 0.0000000000007211 * blh[2] * blh[2];
    }

    /**
     * @brief 计算子午圈和卯酉圈的曲率半径
     * 
     * 该函数计算给定纬度处的子午圈曲率半径和卯酉圈曲率半径
     * 
     * @param lat 纬度值(弧度)
     * @return 包含子午圈曲率半径和卯酉圈曲率半径的二维向量
     */
    static Eigen::Vector2d meridianPrimeVerticalRadius(double lat) {
        double tmp, sqrttmp;

        tmp = sin(lat);
        tmp *= tmp;
        tmp     = 1 - WGS84_E1 * tmp;
        sqrttmp = sqrt(tmp);

        return {WGS84_RA * (1 - WGS84_E1) / (sqrttmp * tmp), WGS84_RA / sqrttmp};
    }

    /**
     * @brief 计算卯酉圈曲率半径
     * 
     * 该函数计算给定纬度处的卯酉圈曲率半径(N)
     * 
     * @param lat 纬度值(弧度)
     * @return 卯酉圈曲率半径(米)
     */
    static double RN(double lat) {
        double sinlat = sin(lat);
        return WGS84_RA / sqrt(1.0 - WGS84_E1 * sinlat * sinlat);
    }

    /**
     * @brief 计算导航坐标系到地心地固坐标系的方向余弦矩阵
     * 
     * 该函数根据给定的地理坐标计算从导航坐标系(n系，东北天坐标系)到地心地固坐标系(e系)的转换矩阵
     * 
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @return 导航坐标系到地心地固坐标系的转换矩阵
     */
    static Matrix3d cne(const Vector3d &blh) {
        double coslon, sinlon, coslat, sinlat;

        sinlat = sin(blh[0]);
        sinlon = sin(blh[1]);
        coslat = cos(blh[0]);
        coslon = cos(blh[1]);

        Matrix3d dcm;
        dcm(0, 0) = -sinlat * coslon;
        dcm(0, 1) = -sinlon;
        dcm(0, 2) = -coslat * coslon;

        dcm(1, 0) = -sinlat * sinlon;
        dcm(1, 1) = coslon;
        dcm(1, 2) = -coslat * sinlon;

        dcm(2, 0) = coslat;
        dcm(2, 1) = 0;
        dcm(2, 2) = -sinlat;

        return dcm;
    }

    /**
     * @brief 计算导航坐标系到地心地固坐标系的四元数表示
     * 
     * 该函数根据给定的地理坐标计算从导航坐标系(n系，东北天坐标系)到地心地固坐标系(e系)的四元数
     * 
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @return 导航坐标系到地心地固坐标系的四元数表示
     */
    static Quaterniond qne(const Vector3d &blh) {
        Quaterniond quat;

        double coslon, sinlon, coslat, sinlat;

        coslon = cos(blh[1] * 0.5);
        sinlon = sin(blh[1] * 0.5);
        coslat = cos(-M_PI * 0.25 - blh[0] * 0.5);
        sinlat = sin(-M_PI * 0.25 - blh[0] * 0.5);

        quat.w() = coslat * coslon;
        quat.x() = -sinlat * sinlon;
        quat.y() = sinlat * coslon;
        quat.z() = coslat * sinlon;

        return quat;
    }

    /**
     * @brief 从四元数和高度恢复地理坐标
     * 
     * 该函数根据给定的四元数和高度值计算对应的地理坐标(BLH)
     * 
     * @param qne 四元数表示的导航坐标系到地心地固坐标系的转换
     * @param height 高度值(米)
     * @return 对应的地理坐标(BLH - [纬度, 经度, 高度])
     */
    static Vector3d blh(const Quaterniond &qne, double height) {
        return {-2 * atan(qne.y() / qne.w()) - M_PI * 0.5, 2 * atan2(qne.z(), qne.w()), height};
    }

    /**
     * @brief 地理坐标(BLH)到地心地固坐标(ECEF)的转换
     * 
     * 该函数将地理坐标(纬度、经度、高度)转换为地心地固坐标(X,Y,Z)
     * 
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @return 对应的地心地固坐标(ECEF - [X, Y, Z])
     */
    static Vector3d blh2ecef(const Vector3d &blh) {
        double coslat, sinlat, coslon, sinlon;
        double rnh, rn;

        coslat = cos(blh[0]);
        sinlat = sin(blh[0]);
        coslon = cos(blh[1]);
        sinlon = sin(blh[1]);

        rn  = RN(blh[0]);
        rnh = rn + blh[2];

        return {rnh * coslat * coslon, rnh * coslat * sinlon, (rnh - rn * WGS84_E1) * sinlat};
    }

    /**
     * @brief 地心地固坐标(ECEF)到地理坐标(BLH)的转换
     * 
     * 该函数将地心地固坐标(X,Y,Z)转换为地理坐标(纬度、经度、高度)，使用迭代算法实现
     * 
     * @param ecef 地心地固坐标(ECEF - [X, Y, Z])
     * @return 对应的地理坐标(BLH - [纬度, 经度, 高度])
     */
    static Vector3d ecef2blh(const Vector3d &ecef) {
        double p = sqrt(ecef[0] * ecef[0] + ecef[1] * ecef[1]);
        double rn;
        double lat, lon;
        double h = 0, h2;

        // 初始状态
        lat = atan(ecef[2] / (p * (1.0 - WGS84_E1)));
        lon = 2.0 * atan2(ecef[1], ecef[0] + p);

        do {
            h2  = h;
            rn  = RN(lat);
            h   = p / cos(lat) - rn;
            lat = atan(ecef[2] / (p * (1.0 - WGS84_E1 * rn / (rn + h))));
        } while (fabs(h - h2) > 1.0e-4);

        return {lat, lon, h};
    }

    /**
     * @brief 计算地理坐标微分到局部坐标微分的转换矩阵的逆矩阵
     * 
     * 该函数计算从地理坐标微分([d纬度, d经度, d高度])到局部坐标微分([dx, dy, dz])转换矩阵的逆矩阵
     * 
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @return 地理坐标微分到局部坐标微分转换矩阵的逆矩阵
     */
    static Matrix3d DRi(const Vector3d &blh) {
        Matrix3d dri = Matrix3d::Zero();

        Eigen::Vector2d rmn = meridianPrimeVerticalRadius(blh[0]);

        dri(0, 0) = 1.0 / (rmn[0] + blh[2]);
        dri(1, 1) = 1.0 / ((rmn[1] + blh[2]) * cos(blh[0]));
        dri(2, 2) = -1;
        return dri;
    }

    /**
     * @brief 计算地理坐标微分到局部坐标微分的转换矩阵
     * 
     * 该函数计算从地理坐标微分([d纬度, d经度, d高度])到局部坐标微分([dx, dy, dz])的转换矩阵
     * 
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @return 地理坐标微分到局部坐标微分的转换矩阵
     */
    static Matrix3d DR(const Vector3d &blh) {
        Matrix3d dr = Matrix3d::Zero();

        Eigen::Vector2d rmn = meridianPrimeVerticalRadius(blh[0]);

        dr(0, 0) = rmn[0] + blh[2];
        dr(1, 1) = (rmn[1] + blh[2]) * cos(blh[0]);
        dr(2, 2) = -1;
        return dr;
    }

    /**
     * @brief 将局部坐标系中的位置转换到全局地理坐标系(BLH)
     * 
     * 该函数将相对于给定原点的局部坐标(local)转换为全局地理坐标(BLH - 纬度、经度、高度)。
     * 转换过程通过以下步骤实现：
     * 1. 将原点从BLH坐标转换为ECEF坐标
     * 2. 计算原点处的导航坐标系到ECEF坐标系的方向余弦矩阵
     * 3. 在ECEF坐标系中进行坐标变换
     * 4. 将结果从ECEF坐标转换回BLH坐标
     * 
     * @param origin 原点的全局地理坐标(BLH - [纬度, 经度, 高度])
     * @param local 局部坐标系中的相对位置向量([x, y, z])
     * @return 转换后的全局地理坐标(BLH - [纬度, 经度, 高度])
     */
    static Vector3d local2global(const Vector3d &origin, const Vector3d &local) {

        // 将原点从BLH坐标转换为ECEF坐标
        Vector3d ecef0 = blh2ecef(origin);
        
        // 计算原点处的导航坐标系到ECEF坐标系的方向余弦矩阵
        Matrix3d cn0e  = cne(origin);

        // 在ECEF坐标系中进行坐标变换：将局部坐标转换到ECEF坐标系
        Vector3d ecef1 = ecef0 + cn0e * local;
        
        // 将ECEF坐标转换回BLH坐标
        Vector3d blh1  = ecef2blh(ecef1);

        return blh1;
    }

    /**
     * @brief 将全局地理坐标系(BLH)转换到局部坐标系
     * 
     * 该函数将全局地理坐标(global)转换为相对于给定原点的局部坐标(local)
     * 
     * @param origin 原点的全局地理坐标(BLH - [纬度, 经度, 高度])
     * @param global 全局地理坐标(BLH - [纬度, 经度, 高度])
     * @return 相对于原点的局部坐标向量([x, y, z])
     */
    static Vector3d global2local(const Vector3d &origin, const Vector3d &global) {
        Vector3d ecef0 = blh2ecef(origin);
        Matrix3d cn0e  = cne(origin);

        Vector3d ecef1 = blh2ecef(global);

        return cn0e.transpose() * (ecef1 - ecef0);
    }

    /**
     * @brief 将局部坐标系中的位姿转换到全局地理坐标系
     * 
     * 该函数将相对于给定原点的局部位姿(local)转换为全局位姿
     * 
     * @param origin 原点的全局地理坐标(BLH - [纬度, 经度, 高度])
     * @param local 局部坐标系中的位姿(包含位置和旋转矩阵)
     * @return 转换后的全局位姿
     */
    static Pose local2global(const Vector3d &origin, const Pose &local) {
        Pose global;

        Vector3d ecef0 = blh2ecef(origin);
        Matrix3d cn0e  = cne(origin);

        Vector3d ecef1 = ecef0 + cn0e * local.t;
        Vector3d blh1  = ecef2blh(ecef1);
        Matrix3d cn1e  = cne(blh1);

        global.t = blh1;
        global.R = cn1e.transpose() * cn0e * local.R;

        return global;
    }

    /**
     * @brief 将全局地理坐标系中的位姿转换到局部坐标系
     * 
     * 该函数将全局位姿(global)转换为相对于给定原点的局部位姿
     * 
     * @param origin 原点的全局地理坐标(BLH - [纬度, 经度, 高度])
     * @param global 全局位姿(包含位置和旋转矩阵)
     * @return 相对于原点的局部位姿
     */
    static Pose global2local(const Vector3d &origin, const Pose &global) {
        Pose local;

        Vector3d ecef0 = blh2ecef(origin);
        Matrix3d cn0e  = cne(origin);

        Vector3d ecef1 = blh2ecef(global.t);
        Matrix3d cn1e  = cne(global.t);

        local.t = cn0e.transpose() * (ecef1 - ecef0);
        local.R = cn0e.transpose() * cn1e * global.R;

        return local;
    }

    /**
     * @brief 获取地球自转角速度在地心惯性坐标系中的表示
     * 
     * 该函数返回地球自转角速度在地心惯性坐标系中的三维向量表示
     * 
     * @return 地球自转角速度在地心惯性坐标系中的表示([0, 0, WGS84_WIE])
     */
    static Vector3d iewe() {
        return {0, 0, WGS84_WIE};
    }

    /**
     * @brief 获取地球自转角速度在导航坐标系中的表示
     * 
     * 该函数根据给定纬度计算地球自转角速度在导航坐标系中的表示
     * 
     * @param lat 纬度值(弧度)
     * @return 地球自转角速度在导航坐标系中的表示
     */
    static Vector3d iewn(double lat) {
        return {WGS84_WIE * cos(lat), 0, -WGS84_WIE * sin(lat)};
    }

    /**
     * @brief 获取地球自转角速度在导航坐标系中的表示（基于局部坐标）
     * 
     * 该函数根据给定原点和局部坐标计算目标点处地球自转角速度在导航坐标系中的表示
     * 
     * @param origin 原点的全局地理坐标(BLH - [纬度, 经度, 高度])
     * @param local 局部坐标系中的相对位置向量([x, y, z])
     * @return 目标点处地球自转角速度在导航坐标系中的表示
     */
    static Vector3d iewn(const Vector3d &origin, const Vector3d &local) {
        Vector3d global = local2global(origin, local);

        return iewn(global[0]);
    }

    /**
     * @brief 计算地理坐标系中由于载体运动引起的地理坐标系转动角速度
     * 
     * 该函数根据曲率半径、地理坐标和速度计算地理坐标系转动角速度
     *  
     * @param rmn 子午圈和卯酉圈曲率半径
     * @param blh 地理坐标(BLH - [纬度, 经度, 高度])
     * @param vel 速度向量([v_north, v_east, v_up])
     * @return 地理坐标系转动角速度
     */
    static Vector3d enwn(const Eigen::Vector2d &rmn, const Vector3d &blh, const Vector3d &vel) {
        return {vel[1] / (rmn[1] + blh[2]), -vel[0] / (rmn[0] + blh[2]), -vel[1] * tan(blh[0]) / (rmn[1] + blh[2])};
    }

    /**
     * @brief 计算地理坐标系中由于载体运动引起的地理坐标系转动角速度（基于局部坐标）
     * 
     * 该函数根据给定原点、局部坐标和速度计算地理坐标系转动角速度
     * 
     * @param origin 原点的全局地理坐标(BLH - [纬度, 经度, 高度])
     * @param local 局部坐标系中的相对位置向量([x, y, z])
     * @param vel 速度向量([v_north, v_east, v_up])
     * @return 地理坐标系转动角速度
     */
    static Vector3d enwn(const Vector3d &origin, const Vector3d &local, const Vector3d &vel) {
        Vector3d global     = local2global(origin, local);
        Eigen::Vector2d rmn = meridianPrimeVerticalRadius(global[0]);

        return enwn(rmn, global, vel);
    }
};

#endif // EARTH_H