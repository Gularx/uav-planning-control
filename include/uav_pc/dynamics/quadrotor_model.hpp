#pragma once

#include <array>

#include "uav_pc/common/types.hpp"

namespace uav_pc {

// 6-DoF 微型四旋翼非线性动力学仿真模型
// 包含: 推力/力矩饱和、气动线性阻力、风扰、4Wh 电池消耗与电压压降、地面接触约束、一键停桨
class QuadrotorModel {
 public:
  explicit QuadrotorModel(const MicroUavParams& params = MicroUavParams{});

  void Reset(const Vec3& init_pos, double init_yaw = 0.0,
             double init_wh = -1.0);

  // 施加机库辅助弹射初速度 (RMUC 2027 规则允许竖直法线 15° 张角内提供初始动力)
  bool ApplyHangarLaunchImpulse(const Vec3& launch_vel);

  // RMUC 2027 安全员一键紧急停桨
  void TriggerEmergencyStop();

  void Arm(bool armed);

  // 使用四阶龙格库塔 (RK4) 步进仿真: 输入总推力 (N) 和机体三轴力矩 (N*m)
  void Step(double collective_thrust_n, const Vec3& body_torque_nm, double dt,
            const Vec3& wind_accel_world = Vec3::Zero());

  const UavState& state() const { return state_; }
  const MicroUavParams& params() const { return params_; }

 private:
  struct Derivative {
    Vec3 dpos;
    Vec3 dvel;
    Quat dquat;
    Vec3 domega;
  };

  Derivative ComputeDerivative(const UavState& s, double thrust_n,
                               const Vec3& torque_nm,
                               const Vec3& wind_accel) const;

  MicroUavParams params_;
  UavState state_;
};

}  // namespace uav_pc
