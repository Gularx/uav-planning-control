#include "uav_pc/planning/swarm_coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "uav_pc/planning/astar_3d.hpp"

namespace uav_pc {

SwarmCoordinator::SwarmCoordinator(const SwarmPlanConfig& cfg) : cfg_(cfg) {}

double SwarmCoordinator::ComputeMinInterDroneDistance(
    const std::vector<SwarmDronePlan>& plans, double sample_dt) {
  if (plans.size() < 2) return std::numeric_limits<double>::infinity();

  double max_end_time = 0.0;
  for (const auto& p : plans) {
    if (!p.valid) continue;
    max_end_time =
        std::max(max_end_time, p.launch_delay_s + p.trajectory.TotalDuration());
  }

  auto eval_pos = [](const SwarmDronePlan& p, double t) -> Vec3 {
    if (t <= p.launch_delay_s) {
      return p.waypoints.front();
    }
    const double local_t = t - p.launch_delay_s;
    return p.trajectory.Sample(local_t).pos;
  };

  double min_dist = std::numeric_limits<double>::infinity();
  for (double t = 0.0; t <= max_end_time; t += sample_dt) {
    for (std::size_t i = 0; i < plans.size(); ++i) {
      if (!plans[i].valid) continue;
      // Check airborne-to-airborne separation (drones parked inside the compact
      // hangar naturally sit closer than the airborne safety radius)
      const bool i_airborne = (t > plans[i].launch_delay_s + 0.05);
      for (std::size_t j = i + 1; j < plans.size(); ++j) {
        if (!plans[j].valid) continue;
        const bool j_airborne = (t > plans[j].launch_delay_s + 0.05);
        if (!i_airborne || !j_airborne) continue;
        const double d = (eval_pos(plans[i], t) - eval_pos(plans[j], t)).Norm();
        min_dist = std::min(min_dist, d);
      }
    }
  }
  return min_dist;
}

bool SwarmCoordinator::PlanSwarmBeforeLaunch(
    const VoxelGrid& grid, const std::vector<DroneMissionSpec>& specs,
    std::vector<SwarmDronePlan>& out_plans) const {
  out_plans.clear();
  if (specs.empty() || specs.size() > 4) {
    // RMUC 2027 机库最多装载 4 架空中机器人
    return false;
  }

  const AStar3D astar;
  const double max_z = grid.max_bound().z - 0.35;

  for (std::size_t idx = 0; idx < specs.size(); ++idx) {
    const auto& spec = specs[idx];
    SwarmDronePlan plan;
    plan.drone_id = spec.drone_id;

    // 高度分层: 每架机分配不同巡航高度层，从源头降低无射频通信下的空中相撞风险
    const double layer_alt = Clamp(
        cfg_.base_altitude_m +
            static_cast<double>(idx) * cfg_.altitude_layer_step_m,
        1.2, max_z);
    plan.assigned_altitude_m = layer_alt;

    const Vec3 climb_pt{spec.hangar_slot_pos.x, spec.hangar_slot_pos.y,
                        layer_alt};
    const Vec3 cruise_goal{spec.target_pos.x, spec.target_pos.y, layer_alt};

    std::vector<Vec3> astar_path;
    if (!astar.Plan(grid, climb_pt, cruise_goal, astar_path)) {
      return false;
    }
    std::vector<Vec3> sparse = AStar3D::SimplifyPath(grid, astar_path, 4.5);

    // 拼接起飞爬升段 + 巡航段 + 末端对准段
    plan.waypoints.push_back(spec.hangar_slot_pos);
    for (const auto& pt : sparse) plan.waypoints.push_back(pt);
    if ((spec.target_pos - plan.waypoints.back()).Norm() > 0.15) {
      plan.waypoints.push_back(spec.target_pos);
    }

    if (!plan.trajectory.Generate(plan.waypoints, Vec3::Zero(), Vec3::Zero(),
                                  Vec3::Zero(), Vec3::Zero(), cfg_.traj_cfg)) {
      return false;
    }
    plan.valid = true;

    // 优先尝试按序号错峰起飞，确保机库上方爬升通道和航路全程无碰撞
    bool deconflicted = false;
    const double base_delay = static_cast<double>(idx) * cfg_.stagger_step_s;
    for (double delay = base_delay; delay <= cfg_.max_stagger_s + 1e-6;
         delay += cfg_.stagger_step_s) {
      plan.launch_delay_s = delay;
      std::vector<SwarmDronePlan> trial = out_plans;
      trial.push_back(plan);
      if (trial.size() == 1 ||
          ComputeMinInterDroneDistance(trial, 0.05) >=
              cfg_.min_inter_drone_dist_m) {
        deconflicted = true;
        break;
      }
    }

    if (!deconflicted) return false;
    out_plans.push_back(std::move(plan));
  }

  return true;
}

}  // namespace uav_pc
