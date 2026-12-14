#pragma once

#include <string>

#include "uav_pc/estimation/target_ekf.hpp"
#include "uav_pc/mapping/voxel_grid.hpp"
#include "uav_pc/planning/astar_3d.hpp"
#include "uav_pc/planning/min_snap_traj.hpp"
#include "uav_pc/planning/terminal_guidance.hpp"

namespace uav_pc {

enum class MissionMode {
  IDLE_IN_HANGAR = 0,
  TAKEOFF = 1,
  CRUISE_PLAN = 2,
  TERMINAL_INTERCEPT = 3,
  RETURN_TO_HANGAR = 4,
  PRECISION_LAND = 5,
  LANDED_IN_HANGAR = 6,
  EMERGENCY_STOP = 7
};

std::string MissionModeToString(MissionMode mode);

struct RmucMissionConfig {
  Vec3 hangar_pad_pos{1.5, 1.5, 0.05};     // 机库停机坪中心位置 (m)
  double takeoff_altitude_m{2.0};          // 起飞悬停高度 (m)
  double intercept_engage_dist_m{4.5};     // 切入末制导拦截距离阈值 (m)
  double low_battery_rtl_wh{1.25};         // 4Wh 电池触发自动返航充电/换电阈值 (Wh)
  double land_descent_vel_m_s{0.65};       // 精准降落回机库下降速度 (m/s)
  double land_xy_tolerance_m{0.18};        // 机库对准水平误差容限 (m)
  MinSnapConfig cruise_traj_cfg{};
  TerminalGuidanceConfig guidance_cfg{};
};

// RMUC 2027 自主空中机器人全任务状态机
// 覆盖: 机库起飞 -> 3D A*+MinSnap 绕障巡航 -> EKF+PNG 末制导打击 -> 低电/任务完成返航 -> 精准降落回机库
class Rmuc2027Fsm {
 public:
  Rmuc2027Fsm(const VoxelGrid& grid, const RmucMissionConfig& cfg);

  void StartMission(double now_s, const Vec3& initial_target_hint);
  void TriggerEmergencyStop();

  // 更新状态机并输出当前时刻的微分平坦参考量给 SE(3) 控制器
  FlatReference Update(double now_s, double dt, const UavState& state,
                       const TargetState& target_meas);

  MissionMode mode() const { return mode_; }
  bool target_struck() const { return target_struck_; }
  int sortie_count() const { return sortie_count_; }

 private:
  bool PlanTrajectoryTo(double now_s, const Vec3& start_pos,
                        const Vec3& start_vel, const Vec3& goal_pos);

  const VoxelGrid& grid_;
  RmucMissionConfig cfg_;
  AStar3D astar_;
  MinSnapTrajectory active_traj_;
  TerminalGuidance guidance_;
  TargetEKF target_ekf_;

  MissionMode mode_{MissionMode::IDLE_IN_HANGAR};
  double traj_start_time_s_{0.0};
  Vec3 target_hint_{0.0, 0.0, 1.0};
  bool target_struck_{false};
  int sortie_count_{0};
};

}  // namespace uav_pc
