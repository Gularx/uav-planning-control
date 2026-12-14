#pragma once

#include <array>
#include <vector>

#include "uav_pc/common/types.hpp"

namespace uav_pc {

struct MinSnapConfig {
  double max_vel_m_s{4.5};       // 巡航最大速度上限 (m/s)
  double max_acc_m_s2{6.0};      // 巡航最大加速度上限 (m/s^2)
  double min_seg_time_s{0.35};   // 单段最小时间 (s)
  int max_time_scale_iters{8};   // 动力学可行性时间缩放最大迭代次数
};

// 分段 7 阶多项式 Minimum Snap 轨迹生成器 (C^4 连续: pos/vel/acc/jerk/snap)
// 使用归一化时间 tau = t / T 求解，避免高次幂数值病态，零外部依赖
class MinSnapTrajectory {
 public:
  bool Generate(const std::vector<Vec3>& waypoints,
                const Vec3& start_vel = Vec3::Zero(),
                const Vec3& start_acc = Vec3::Zero(),
                const Vec3& end_vel = Vec3::Zero(),
                const Vec3& end_acc = Vec3::Zero(),
                const MinSnapConfig& cfg = MinSnapConfig{});

  // 采样轨迹微分平坦参考量 (含切线航向 Yaw 与角速度 YawRate)
  FlatReference Sample(double t_s, double default_yaw = 0.0) const;

  double TotalDuration() const { return total_duration_; }
  bool valid() const { return !segments_.empty(); }
  std::size_t NumSegments() const { return segments_.size(); }

  // 计算整条轨迹的最大速度与最大加速度幅值 (用于动力学可行性检验)
  void ComputeExtrema(double& max_vel, double& max_acc,
                      double sample_dt = 0.02) const;

 private:
  // 每段多项式存储 3 个轴各 8 个系数: p(tau) = sum_{k=0..7} c_k * tau^k, tau in [0, 1]
  struct Segment {
    double duration_s{1.0};
    std::array<std::array<double, 8>, 3> coeffs{};
  };

  bool SolveAxis(int axis, const std::vector<Vec3>& waypoints,
                 const std::vector<double>& durations, double v0, double a0,
                 double vf, double af);

  std::vector<Segment> segments_;
  std::vector<double> cum_times_;
  double total_duration_{0.0};
};

}  // namespace uav_pc
