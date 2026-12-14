#pragma once

#include "uav_pc/common/types.hpp"

namespace uav_pc {

struct Se3ControllerGains {
  Vec3 kp{5.5, 5.5, 7.5};        // 位置比例增益 (1/s^2)
  Vec3 kv{3.8, 3.8, 4.8};        // 速度阻尼增益 (1/s)
  Vec3 kr_att{6.5, 6.5, 3.5};    // 姿态角误差 -> 期望角速度增益 (1/s)
  double hover_throttle{0.35};   // 标称电压下的悬停归一化油门
};

// 基于微分平坦 + SE(3) 几何控制的轨迹跟踪控制器 (核心思路对标 ZJU-FAST-Lab px4ctrl)
// 特点:
// 1. 位置/速度反馈 + 加速度前馈 + 气动阻力前馈
// 2. 由参考 Jerk 解析计算期望角速度前馈 (Hopf Fibration / 微分平坦映射)
// 3. 倾角与推力饱和保护 + RMUC 2027 4Wh 电池电压压降油门补偿
class Se3DfbcController {
 public:
  Se3DfbcController(const MicroUavParams& params = MicroUavParams{},
                    const Se3ControllerGains& gains = Se3ControllerGains{});

  BodyRateCommand ComputeControl(const UavState& state,
                                 const FlatReference& ref) const;

  void SetGains(const Se3ControllerGains& gains) { gains_ = gains; }
  const Se3ControllerGains& gains() const { return gains_; }

 private:
  MicroUavParams params_;
  Se3ControllerGains gains_;
};

}  // namespace uav_pc
