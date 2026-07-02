OB_GINS-main/
├── config/ob_gins.yaml          # 配置文件
├── dataset/                     # 测试数据集
├── src/
│   ├── ob_gins.cc               # ★ 主入口，核心流程
│   ├── common/                   # 基础工具类
│   │   ├── types.h              # 数据类型定义 (GNSS, IMU, Pose)
│   │   ├── earth.h              # 地球模型 (坐标转换、重力计算)
│   │   ├── rotation.h           # 旋转/四元数/欧拉角转换
│   │   └── angle.h              # 角度常量
│   ├── fileio/                   # 文件读写
│   │   ├── imufileloader.h      # IMU数据加载
│   │   ├── gnssfileloader.h     # GNSS数据加载
│   │   └── filesaver.h/cc       # 结果保存
│   ├── preintegration/           # ★ IMU预积分核心
│   │   ├── preintegration_base.h/cc    # 预积分基类
│   │   ├── preintegration_normal.h/cc  # 普通预积分
│   │   ├── preintegration_earth.h/cc   # 考虑地球自转的预积分
│   │   ├── preintegration_odo.h/cc     # 含里程计的预积分
│   │   ├── preintegration_earth_odo.h/cc # 地球自转+里程计
│   │   ├── preintegration_factor.h     # 预积分残差因子
│   │   ├── imu_error_factor.h          # IMU误差约束因子
│   │   └── integration_state.h         # 状态定义
│   ├── factors/                  # ★ Ceres优化因子
│   │   ├── gnss_factor.h        # GNSS位置残差因子
│   │   ├── marginalization_factor.h    # 边缘化先验因子
│   │   ├── marginalization_info.h      # 边缘化信息管理
│   │   ├── pose_manifold.h/cc   # 位姿流形 (过参数化处理)
│   │   └── residual_block_info.h       # 残差块信息
│   └── thirdparty/abseil-cpp/   # Google Abseil库