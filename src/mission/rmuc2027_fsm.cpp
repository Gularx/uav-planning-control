#include "uav_pc/mission/rmuc2027_fsm.hpp"

#include <cmath>

namespace uav_pc {

std::string MissionModeToString(MissionMode mode) {
  switch (mode) {
    case MissionMode::IDLE_IN_HANGAR:
      return "IDLE_IN_HANGAR";
    case MissionMode::TAKEOFF:
      return "TAKEOFF";
    case MissionMode::CRUISE_PLAN:
      return "CRUISE_PLAN";
    case MissionMode::TERMINAL_INTERCEPT:
      return "TERMINAL_INTERCEPT";
    case MissionMode::RETURN_TO_HANGAR:
      return "RETURN_TO_HANGAR";
    case MissionMode::PRECISION_LAND:
      return "PRECISION_LAND";
    case MissionMode::LANDED_IN_HANGAR:
      return "LANDED_IN_HANGAR";
    case MissionMode::EMERGENCY_STOP:
      return "EMERGENCY_STOP";
  }
  return "UNKNOWN";
}

Rmuc2027Fsm::Rmuc2027Fsm(const VoxelGrid& grid, const RmucMissionConfig& cfg)
    : grid_(grid), cfg_(cfg), guidance_(cfg.guidance_cfg) {}

void Rmuc2027Fsm::StartMission(double now_s, const Vec3& initial_target_hint) {
  if (mode_ == MissionMode::EMERGENCY_STOP) return;
  target_hint_ = initial_target_hint;
  target_struck_ = false;
  ++sortie_count_;

  // 起飞爬升到机库正上方安全高度
  const Vec3 start_pt = cfg_.hangar_pad_pos;
  const Vec3 hover_pt{cfg_.hangar_pad_pos.x, cfg_.hangar_pad_pos.y,
                      cfg_.takeoff_altitude_m};
  active_traj_.Generate({start_pt, hover_pt}, Vec3::Zero(), Vec3::Zero(),
                        Vec3::Zero(), Vec3::Zero(), cfg_.cruise_traj_cfg);
  traj_start_time_s_ = now_s;
  mode_ = MissionMode::TAKEOFF;
}

void Rmuc2027Fsm::TriggerEmergencyStop() { mode_ = MissionMode::EMERGENCY_STOP; }

bool Rmuc2027Fsm::PlanTrajectoryTo(double now_s, const Vec3& start_pos,
                                   const Vec3& start_vel,
                                   const Vec3& goal_pos) {
  std::vector<Vec3> raw_path;
  if (!astar_.Plan(grid_, start_pos, goal_pos, raw_path)) {
    return false;
  }
  const std::vector<Vec3> sparse = AStar3D::SimplifyPath(grid_, raw_path, 4.0);
  if (!active_traj_.Generate(sparse, start_vel, Vec3::Zero(), Vec3::Zero(),
                             Vec3::Zero(), cfg_.cruise_traj_cfg)) {
    return false;
  }
  traj_start_time_s_ = now_s;
  return true;
}

FlatReference Rmuc2027Fsm::Update(double now_s, double dt,
                                  const UavState& state,
                                  const TargetState& target_meas) {
  FlatReference ref;
  ref.pos = state.pos;
  ref.yaw = state.quat.ToEulerZYX().z;

  if (state.emergency_stopped || mode_ == MissionMode::EMERGENCY_STOP) {
    mode_ = MissionMode::EMERGENCY_STOP;
    return ref;
  }

  // 更新动目标 EKF (机载视觉检测观测或机库可见光更新)
  if (target_ekf_.initialized()) {
    target_ekf_.Predict(dt);
  }
  if (target_meas.valid) {
    target_ekf_.UpdatePosition(target_meas.pos);
    target_hint_ = target_ekf_.Estimate().pos;
  }

  // 4Wh 低电量自动返航保护 (仅在未开始返航/降落时触发)
  if ((mode_ == MissionMode::CRUISE_PLAN ||
       mode_ == MissionMode::TERMINAL_INTERCEPT) &&
      state.remaining_wh <= cfg_.low_battery_rtl_wh) {
    const Vec3 rtl_hover{cfg_.hangar_pad_pos.x, cfg_.hangar_pad_pos.y,
                         cfg_.takeoff_altitude_m};
    PlanTrajectoryTo(now_s, state.pos, state.vel, rtl_hover);
    mode_ = MissionMode::RETURN_TO_HANGAR;
  }

  switch (mode_) {
    case MissionMode::IDLE_IN_HANGAR:
    case MissionMode::LANDED_IN_HANGAR: {
      ref.pos = cfg_.hangar_pad_pos;
      ref.vel = Vec3::Zero();
      ref.acc = Vec3::Zero();
      return ref;
    }

    case MissionMode::TAKEOFF: {
      const double t_rel = now_s - traj_start_time_s_;
      ref = active_traj_.Sample(t_rel, 0.0);
      if (t_rel >= active_traj_.TotalDuration() + 0.15) {
        // 起飞完成 -> 规划绕障巡航轨迹飞向目标区上方
        Vec3 approach_goal = target_hint_;
        approach_goal.z =
            Clamp(cfg_.takeoff_altitude_m, 1.4, grid_.max_bound().z - 0.5);
        if (PlanTrajectoryTo(now_s, state.pos, state.vel, approach_goal)) {
          mode_ = MissionMode::CRUISE_PLAN;
        } else {
          mode_ = MissionMode::RETURN_TO_HANGAR;
        }
      }
      return ref;
    }

    case MissionMode::CRUISE_PLAN: {
      const double t_rel = now_s - traj_start_time_s_;
      ref = active_traj_.Sample(t_rel, state.quat.ToEulerZYX().z);

      const TargetState est = target_ekf_.Estimate();
      const double dist_to_target =
          est.valid ? (est.pos - state.pos).Norm()
                    : (target_hint_ - state.pos).Norm();

      if (est.valid && dist_to_target <= cfg_.intercept_engage_dist_m) {
        mode_ = MissionMode::TERMINAL_INTERCEPT;
      } else if (t_rel >= active_traj_.TotalDuration() + 0.2) {
        // 到达预设区域仍未切入末制导 -> 返航机库待命
        const Vec3 rtl_hover{cfg_.hangar_pad_pos.x, cfg_.hangar_pad_pos.y,
                             cfg_.takeoff_altitude_m};
        PlanTrajectoryTo(now_s, state.pos, state.vel, rtl_hover);
        mode_ = MissionMode::RETURN_TO_HANGAR;
      }
      return ref;
    }

    case MissionMode::TERMINAL_INTERCEPT: {
      const TargetState est = target_ekf_.Estimate();
      if (!est.valid) {
        const Vec3 rtl_hover{cfg_.hangar_pad_pos.x, cfg_.hangar_pad_pos.y,
                             cfg_.takeoff_altitude_m};
        PlanTrajectoryTo(now_s, state.pos, state.vel, rtl_hover);
        mode_ = MissionMode::RETURN_TO_HANGAR;
        return ref;
      }

      if (guidance_.IsHit(state, est)) {
        target_struck_ = true;
        // 命中后立即拉起并规划返航机库路径，准备充电/换电二次出击
        const Vec3 pullup_pos{state.pos.x, state.pos.y,
                              std::max(state.pos.z + 0.6, 1.6)};
        const Vec3 rtl_hover{cfg_.hangar_pad_pos.x, cfg_.hangar_pad_pos.y,
                             cfg_.takeoff_altitude_m};
        if (!PlanTrajectoryTo(now_s, pullup_pos, Vec3::Zero(), rtl_hover)) {
          active_traj_.Generate({state.pos, rtl_hover}, state.vel, Vec3::Zero(),
                                Vec3::Zero(), Vec3::Zero(),
                                cfg_.cruise_traj_cfg);
          traj_start_time_s_ = now_s;
        }
        mode_ = MissionMode::RETURN_TO_HANGAR;
        return active_traj_.Sample(0.0, state.quat.ToEulerZYX().z);
      }

      return guidance_.ComputeGuidance(state, est);
    }

    case MissionMode::RETURN_TO_HANGAR: {
      const double t_rel = now_s - traj_start_time_s_;
      ref = active_traj_.Sample(t_rel, state.quat.ToEulerZYX().z);
      const double xy_err =
          std::hypot(state.pos.x - cfg_.hangar_pad_pos.x,
                     state.pos.y - cfg_.hangar_pad_pos.y);
      if (t_rel >= active_traj_.TotalDuration() + 0.25 &&
          xy_err < 0.35) {
        mode_ = MissionMode::PRECISION_LAND;
      }
      return ref;
    }

    case MissionMode::PRECISION_LAND: {
      // 模拟机库停机坪 AprilTag 视觉对准精准软着陆
      const double xy_err =
          std::hypot(state.pos.x - cfg_.hangar_pad_pos.x,
                     state.pos.y - cfg_.hangar_pad_pos.y);
      ref.pos.x = cfg_.hangar_pad_pos.x;
      ref.pos.y = cfg_.hangar_pad_pos.y;
      if (xy_err > cfg_.land_xy_tolerance_m) {
        // 先在当前高度水平对准机库中心，再缓慢下降
        ref.pos.z = state.pos.z;
        ref.vel = Vec3::Zero();
      } else {
        const double next_z =
            std::max(cfg_.hangar_pad_pos.z,
                     state.pos.z - cfg_.land_descent_vel_m_s * 0.15);
        ref.pos.z = next_z;
        ref.vel = {0.0, 0.0, -cfg_.land_descent_vel_m_s};
      }
      ref.acc = Vec3::Zero();
      ref.yaw = 0.0;

      if (state.pos.z <= cfg_.hangar_pad_pos.z + 0.06 &&
          xy_err <= cfg_.land_xy_tolerance_m &&
          std::abs(state.vel.z) < 0.35) {
        mode_ = MissionMode::LANDED_IN_HANGAR;
      }
      return ref;
    }

    case MissionMode::EMERGENCY_STOP:
      return ref;
  }

  return ref;
}

}  // namespace uav_pc
