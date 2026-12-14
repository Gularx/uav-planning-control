#pragma once

#include "uav_pc/common/types.hpp"

namespace uav_pc {

struct TerminalGuidanceConfig {
  double nav_gain_n{3.8};          // 3D 比例导引系数 N (经典值 3~5)
  double closing_speed_m_s{7.5};   // 末段期望接近速度 (m/s, 兼顾撞击速度与可控性)
  double max_accel_m_s2{12.0};     // 末段最大制导加速度 (m/s^2)
  double hit_radius_m{0.25};       // 命中判定半径 (m)
  double min_altitude_m{0.30};     // 最低防触地高度保护 (m)
};

// RMUC 2027 特色模块: 3D 真比例导引 (True PNG) + 前置拦截点制导
// 适用于算力受限的 4Wh 微型机末段追踪撞击敌方装甲板或反制飞镖
class TerminalGuidance {
 public:
  explicit TerminalGuidance(
      const TerminalGuidanceConfig& cfg = TerminalGuidanceConfig{});

  // 计算末制导参考量 (直接输出给 SE(3) 控制器，兼顾速度追踪与法向拦截加速度)
  FlatReference ComputeGuidance(const UavState& uav, const TargetState& target,
                                double dt_lookahead = 0.08) const;

  bool IsHit(const UavState& uav, const TargetState& target) const;

  const TerminalGuidanceConfig& config() const { return cfg_; }

 private:
  TerminalGuidanceConfig cfg_;
};

}  // namespace uav_pc
