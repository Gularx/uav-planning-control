#pragma once

#include <string>
#include <vector>

#include "uav_pc/common/math_types.hpp"

namespace uav_pc {

// RMUC 2027 4Wh 微型自主无人机物理参数 (默认按 ~220g 全防护 2S 540mAh 级别建模)
struct MicroUavParams {
  double mass_kg{0.22};                  // 整机起飞重量 (含4Wh电池、桨保、航行灯、轻量算力板)
  Vec3 inertia_diag{3.2e-4, 3.2e-4, 5.5e-4};  // 转动惯量 [Ixx, Iyy, Izz] (kg*m^2)
  double arm_length_m{0.075};            // 电机到质心臂长 (m), 约150mm对角轴距
  double drag_coeff_xy{0.12};            // 水平线性气动阻力系数 (N/(m/s))
  double drag_coeff_z{0.18};             // 垂直线性气动阻力系数 (N/(m/s))
  double torque_thrust_ratio{0.016};     // 反扭系数 k_m / k_f (m)

  // 动力与安全限幅
  double max_thrust_n{6.5};              // 最大总推力 (~3.0 推重比, 满足高机动碰撞打击需求)
  double min_thrust_n{0.35};             // 最小怠速推力 (防止空中停桨失控)
  double max_tilt_rad{0.785};            // 最大倾角 45 deg
  double max_body_rate_rad_s{8.0};       // 最大机体角速度 (rad/s)

  // RMUC 2027 4Wh 能源模型 (单机最大供电总容量 <= 4Wh, 标称电压计)
  double battery_capacity_wh{4.0};       // 电池总能量上限 (Wh)
  double nominal_voltage_v{7.4};         // 2S 标称电压 (V)
  double full_voltage_v{8.4};            // 满电电压 (V)
  double empty_voltage_v{6.8};           // 截止电压 (V)
  double avionics_power_w{3.5};          // 飞控 + 视觉/算力板 + 航行灯基础功耗 (W)
  double hover_elec_power_w{24.0};       // 悬停时的动力电功率 (W), 满电约 8.5 分钟理论续航
};

// 6-DoF 无人机状态 (ENU 世界坐标系: X东/前, Y北/左, Z上)
struct UavState {
  double timestamp_s{0.0};
  Vec3 pos{0.0, 0.0, 0.0};          // 世界系位置 (m)
  Vec3 vel{0.0, 0.0, 0.0};          // 世界系速度 (m/s)
  Quat quat{};                      // 机体系到世界系姿态 R_wb
  Vec3 omega{0.0, 0.0, 0.0};        // 机体系角速度 (rad/s)

  double remaining_wh{4.0};         // 剩余电量 (Wh)
  double voltage_v{8.4};            // 当前电池端电压 (V)
  bool motors_armed{false};         // 电机解锁状态
  bool emergency_stopped{false};    // RMUC 2027 安全员一键紧急停桨标志
};

// 微分平坦参考量 (规划模块 -> 控制器标准接口)
struct FlatReference {
  Vec3 pos{0.0, 0.0, 0.0};
  Vec3 vel{0.0, 0.0, 0.0};
  Vec3 acc{0.0, 0.0, 0.0};
  Vec3 jerk{0.0, 0.0, 0.0};
  double yaw{0.0};
  double yaw_rate{0.0};
};

// 控制器输出 (兼容 PX4 ATTITUDE_TARGET / Betaflight MSP 推力+角速度模式)
struct BodyRateCommand {
  double collective_thrust_n{0.0};  // 期望总推力 (N)
  double normalized_thrust{0.0};    // [0, 1] 归一化油门 (已做电池电压压降补偿)
  Quat desired_quat{};              // 期望姿态 (供监控或姿态模式使用)
  Vec3 body_rate_rad_s{};           // 期望机体系角速度 [p, q, r] (rad/s)
};

// 3D 轴对齐包围盒障碍物 (场地图立柱、高地、隧道顶部、能量机关立柱等)
struct BoxObstacle {
  std::string name;
  Vec3 min_pt;
  Vec3 max_pt;
};

// 动目标真值/估计状态 (敌方装甲板 / 飞镖 / 移动靶)
struct TargetState {
  Vec3 pos{0.0, 0.0, 0.0};
  Vec3 vel{0.0, 0.0, 0.0};
  bool valid{false};
};

}  // namespace uav_pc
