#pragma once

#include <vector>

#include "uav_pc/mapping/voxel_grid.hpp"
#include "uav_pc/planning/min_snap_traj.hpp"

namespace uav_pc {

// 单架机任务规格 (由机库端在起飞前通过有线/NFC近场通信一次性注入)
struct DroneMissionSpec {
  int drone_id{0};
  Vec3 hangar_slot_pos;       // 机库内停机位
  Vec3 target_pos;            // 分配目标点
  double cruise_altitude_m{2.0};
};

// 机库端预规划结果: 起飞延迟 + 无碰撞时空轨迹
struct SwarmDronePlan {
  int drone_id{0};
  double launch_delay_s{0.0};
  double assigned_altitude_m{2.0};
  std::vector<Vec3> waypoints;
  MinSnapTrajectory trajectory;
  bool valid{false};
};

struct SwarmPlanConfig {
  double min_inter_drone_dist_m{0.85};  // 多机最小安全间距 (m)
  double base_altitude_m{1.8};          // 基准巡航高度 (m)
  double altitude_layer_step_m{0.65};   // 高度分层步进 (m, 4机分层防撞)
  double stagger_step_s{0.8};           // 起飞错峰步长 (s)
  double max_stagger_s{8.0};            // 最大起飞错峰时间 (s)
  MinSnapConfig traj_cfg{};
};

// RMUC 2027 机库端多机协调器 (最多 4 架微型无人机)
// 针对规则「起飞离库后禁止 WiFi/蓝牙/UWB 等射频通信」设计:
// 起飞前在机库内完成「高度分层 + 3D A* + MinSnap + 时空碰撞校验与错峰起飞」预规划
class SwarmCoordinator {
 public:
  explicit SwarmCoordinator(const SwarmPlanConfig& cfg = SwarmPlanConfig{});

  bool PlanSwarmBeforeLaunch(const VoxelGrid& grid,
                             const std::vector<DroneMissionSpec>& specs,
                             std::vector<SwarmDronePlan>& out_plans) const;

  // 校验一组预规划轨迹在任意时刻的最小机间距离
  static double ComputeMinInterDroneDistance(
      const std::vector<SwarmDronePlan>& plans, double sample_dt = 0.05);

 private:
  SwarmPlanConfig cfg_;
};

}  // namespace uav_pc
