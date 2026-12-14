#pragma once

#include "uav_pc/common/types.hpp"

namespace uav_pc {

struct RateControllerGains {
  Vec3 kp_rate{26.0, 26.0, 14.0};  // 机体系角速度跟踪增益 (1/s)
  Vec3 kd_rate{0.4, 0.4, 0.2};     // 角加速度阻尼
};

// 底层角速度跟踪控制器 (模拟 PX4/Betaflight 飞控内环)
// 输入 BodyRateCommand (总推力 + 期望角速度), 输出 3D 机体力矩 (N*m)
class InnerRateController {
 public:
  InnerRateController(const MicroUavParams& params = MicroUavParams{},
                      const RateControllerGains& gains = RateControllerGains{});

  void Reset();

  Vec3 ComputeBodyTorque(const UavState& state, const BodyRateCommand& cmd,
                         double dt);

 private:
  MicroUavParams params_;
  RateControllerGains gains_;
  Vec3 prev_omega_err_{0.0, 0.0, 0.0};
  bool has_prev_{false};
};

}  // namespace uav_pc
