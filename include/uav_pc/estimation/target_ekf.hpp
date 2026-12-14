#pragma once

#include <array>

#include "uav_pc/common/types.hpp"

namespace uav_pc {

// 6状态常速度 (CV) 卡尔曼滤波器: [px, py, pz, vx, vy, vz]
// 用于估计敌方地面机器人装甲板或飞镖的 3D 位置与速度，支持超前预测
class TargetEKF {
 public:
  TargetEKF(double process_noise_acc = 2.5, double meas_noise_pos = 0.06);

  void Reset(const Vec3& init_pos, const Vec3& init_vel = Vec3::Zero());
  void Predict(double dt);
  void UpdatePosition(const Vec3& measured_pos);

  TargetState Estimate() const;
  Vec3 PredictPosition(double horizon_s) const;
  bool initialized() const { return initialized_; }

 private:
  bool initialized_{false};
  double q_acc_{2.5};
  double r_pos_{0.06};
  std::array<double, 6> x_{};
  std::array<std::array<double, 6>, 6> P_{};
};

}  // namespace uav_pc
