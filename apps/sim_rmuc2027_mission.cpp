#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

#include "uav_pc/control/indi_rate_controller.hpp"
#include "uav_pc/control/se3_dfbc_controller.hpp"
#include "uav_pc/dynamics/quadrotor_model.hpp"
#include "uav_pc/mapping/voxel_grid.hpp"
#include "uav_pc/mission/rmuc2027_fsm.hpp"
#include "uav_pc/planning/swarm_coordinator.hpp"

namespace {

using namespace uav_pc;

// 构造接近 RMUC 28m x 15m 赛场尺度的障碍物布局 (单位: m)
VoxelGrid BuildRmucArenaMap(std::vector<BoxObstacle>& out_boxes) {
  VoxelGrid grid(Vec3{0.0, 0.0, 0.0}, Vec3{28.0, 15.0, 4.5}, 0.25);

  out_boxes = {
      {"Center_Pillar_North", Vec3{12.5, 9.2, 0.0}, Vec3{15.5, 11.2, 3.8}},
      {"Center_Pillar_South", Vec3{12.5, 3.8, 0.0}, Vec3{15.5, 5.8, 3.8}},
      {"Rune_Column_Blue", Vec3{19.0, 11.5, 0.0}, Vec3{20.4, 13.0, 4.2}},
      {"Mid_Obstacle_West", Vec3{7.5, 6.2, 0.0}, Vec3{9.0, 8.8, 2.8}},
      {"Mid_Obstacle_East", Vec3{19.0, 6.2, 0.0}, Vec3{20.5, 8.8, 2.8}},
  };

  constexpr double kSafetyInflation = 0.45;  // 微型机半径 + 航迹跟踪安全裕度
  for (const auto& box : out_boxes) {
    grid.AddBoxObstacle(box, kSafetyInflation);
  }
  return grid;
}

void RunSingleMicroUavMission(const VoxelGrid& grid,
                              const std::string& csv_path) {
  std::cout << "\n====================================================\n";
  std::cout << " [场景 1] RMUC 2027 4Wh 微型无人机全流程自主任务仿真\n";
  std::cout << " 机库弹射起飞 -> A*+MinSnap绕障 -> EKF+PNG打击 -> 精准回库\n";
  std::cout << "====================================================\n";

  MicroUavParams params;
  QuadrotorModel quad(params);
  Se3DfbcController ctrl(params);
  InnerRateController rate_ctrl(params);

  RmucMissionConfig mcfg;
  mcfg.hangar_pad_pos = Vec3{2.0, 2.5, 0.05};
  mcfg.takeoff_altitude_m = 2.0;
  mcfg.intercept_engage_dist_m = 4.8;
  mcfg.low_battery_rtl_wh = 1.2;
  mcfg.cruise_traj_cfg.max_vel_m_s = 4.2;
  mcfg.cruise_traj_cfg.max_acc_m_s2 = 5.5;
  mcfg.guidance_cfg.closing_speed_m_s = 7.2;
  mcfg.guidance_cfg.hit_radius_m = 0.28;

  Rmuc2027Fsm fsm(grid, mcfg);
  quad.Reset(mcfg.hangar_pad_pos, 0.0, params.battery_capacity_wh);
  quad.Arm(true);

  // 模拟 RMUC 2027 机库辅助弹射 (竖直 15° 锥角以内, 约 1.8 m/s 向上初速度)
  const bool launch_ok = quad.ApplyHangarLaunchImpulse(Vec3{0.15, 0.05, 1.8});
  std::cout << "机库辅助弹射校验 (<=15 deg 规则): "
            << (launch_ok ? "通过" : "超限拒绝") << "\n";

  // 敌方地面机器人按 S 形路线在敌方半场机动
  auto enemy_truth = [](double t) -> TargetState {
    TargetState ts;
    ts.pos = Vec3{22.5 + 1.2 * std::sin(0.35 * t),
                  7.5 + 2.4 * std::cos(0.45 * t), 0.55};
    ts.vel = Vec3{1.2 * 0.35 * std::cos(0.35 * t),
                  -2.4 * 0.45 * std::sin(0.45 * t), 0.0};
    ts.valid = true;
    return ts;
  };

  fsm.StartMission(0.0, enemy_truth(0.0).pos);

  std::ofstream ofs(csv_path);
  ofs << "t,mode,x,y,z,vx,vy,vz,ref_x,ref_y,ref_z,tx,ty,tz,"
         "pos_err,speed,tilt_deg,thrust_n,norm_thr,rem_wh,voltage_v\n";

  std::mt19937 rng(2027);
  std::normal_distribution<double> meas_noise(0.0, 0.04);

  constexpr double dt = 0.005;  // 200 Hz 控制与仿真闭环
  constexpr double max_sim_time = 35.0;
  MissionMode last_mode = fsm.mode();

  double cruise_err_sum = 0.0;
  int cruise_err_cnt = 0;
  double strike_time = -1.0;
  double strike_speed = 0.0;
  double strike_miss_dist = 999.0;

  for (int step = 0; step <= static_cast<int>(max_sim_time / dt); ++step) {
    const double t = step * dt;
    const TargetState gt = enemy_truth(t);

    // 模拟 50Hz 机载视觉/机库可见光目标观测 (进入视野距离 < 9m 时有效)
    TargetState meas;
    const double true_dist = (gt.pos - quad.state().pos).Norm();
    if (step % 4 == 0 && true_dist < 10.0) {
      meas.pos = gt.pos + Vec3{meas_noise(rng), meas_noise(rng), meas_noise(rng) * 0.5};
      meas.valid = true;
    }

    const FlatReference ref = fsm.Update(t, dt, quad.state(), meas);

    if (fsm.mode() != last_mode) {
      std::cout << std::fixed << std::setprecision(2) << "  [t=" << t
                << "s] 状态切换: " << MissionModeToString(last_mode) << " -> "
                << MissionModeToString(fsm.mode())
                << " | pos=(" << quad.state().pos.x << ", "
                << quad.state().pos.y << ", " << quad.state().pos.z
                << ") | 剩余电量=" << quad.state().remaining_wh << " Wh\n";
      if (fsm.target_struck() && strike_time < 0.0) {
        strike_time = t;
        strike_speed = quad.state().vel.Norm();
        strike_miss_dist = true_dist;
      }
      last_mode = fsm.mode();
    }

    if (fsm.mode() == MissionMode::LANDED_IN_HANGAR) {
      quad.Arm(false);
    }

    const BodyRateCommand cmd = ctrl.ComputeControl(quad.state(), ref);
    const Vec3 torque = rate_ctrl.ComputeBodyTorque(quad.state(), cmd, dt);

    // 模拟轻微赛场空调风扰
    const Vec3 wind{0.25 * std::sin(0.7 * t), 0.20 * std::cos(0.5 * t), 0.0};
    quad.Step(cmd.collective_thrust_n, torque, dt, wind);

    const double pos_err = (ref.pos - quad.state().pos).Norm();
    if (fsm.mode() == MissionMode::CRUISE_PLAN ||
        fsm.mode() == MissionMode::RETURN_TO_HANGAR) {
      cruise_err_sum += pos_err;
      ++cruise_err_cnt;
    }

    // 20Hz 记录遥测 CSV
    if (step % 10 == 0) {
      const Vec3 zb = quad.state().quat.ToRotationMatrix().Col(2);
      const double tilt_deg =
          std::acos(Clamp(zb.z, -1.0, 1.0)) * 180.0 / kPi;
      ofs << std::fixed << std::setprecision(4) << t << ","
          << MissionModeToString(fsm.mode()) << "," << quad.state().pos.x << ","
          << quad.state().pos.y << "," << quad.state().pos.z << ","
          << quad.state().vel.x << "," << quad.state().vel.y << ","
          << quad.state().vel.z << "," << ref.pos.x << "," << ref.pos.y << ","
          << ref.pos.z << "," << gt.pos.x << "," << gt.pos.y << "," << gt.pos.z
          << "," << pos_err << "," << quad.state().vel.Norm() << "," << tilt_deg
          << "," << cmd.collective_thrust_n << "," << cmd.normalized_thrust
          << "," << quad.state().remaining_wh << "," << quad.state().voltage_v
          << "\n";
    }

    if (fsm.mode() == MissionMode::LANDED_IN_HANGAR) {
      break;
    }
  }

  const double mean_cruise_err =
      (cruise_err_cnt > 0) ? (cruise_err_sum / cruise_err_cnt) : 0.0;
  const double land_xy_err =
      std::hypot(quad.state().pos.x - mcfg.hangar_pad_pos.x,
                 quad.state().pos.y - mcfg.hangar_pad_pos.y);

  std::cout << "\n--- 场景 1 仿真汇总 ---\n";
  std::cout << "  巡航轨迹平均跟踪误差 : " << std::setprecision(3)
            << mean_cruise_err << " m\n";
  std::cout << "  动目标拦截命中状态   : "
            << (fsm.target_struck() ? "命中成功" : "未命中") << "\n";
  if (fsm.target_struck()) {
    std::cout << "  命中时刻 / 速度 / 脱靶量: " << strike_time << " s | "
              << strike_speed << " m/s | " << strike_miss_dist << " m\n";
  }
  std::cout << "  回库精准降落水平误差 : " << land_xy_err << " m\n";
  std::cout << "  单次出击消耗电量     : "
            << (params.battery_capacity_wh - quad.state().remaining_wh)
            << " Wh (剩余 " << quad.state().remaining_wh << " / "
            << params.battery_capacity_wh << " Wh)\n";
  std::cout << "  遥测日志已导出       : " << csv_path << "\n";
}

void RunFourDroneSwarmScenario(const VoxelGrid& grid,
                               const std::string& csv_path) {
  std::cout << "\n====================================================\n";
  std::cout << " [场景 2] RMUC 2027 机库 4 机无射频通信协同预规划仿真\n";
  std::cout << " 高度分层 + 错峰起飞 + 6-DoF 独立闭环执行 (零机间射频)\n";
  std::cout << "====================================================\n";

  std::vector<DroneMissionSpec> specs = {
      {1, Vec3{1.8, 2.0, 0.05}, Vec3{22.0, 3.0, 1.5}, 1.8},
      {2, Vec3{1.8, 2.8, 0.05}, Vec3{23.0, 7.5, 1.5}, 2.4},
      {3, Vec3{2.6, 2.0, 0.05}, Vec3{21.5, 12.2, 1.5}, 3.0},
      {4, Vec3{2.6, 2.8, 0.05}, Vec3{16.5, 7.5, 1.8}, 3.6},
  };

  SwarmPlanConfig scfg;
  scfg.min_inter_drone_dist_m = 0.80;
  scfg.base_altitude_m = 1.6;
  scfg.altitude_layer_step_m = 0.65;
  scfg.stagger_step_s = 0.8;
  scfg.traj_cfg.max_vel_m_s = 4.0;
  scfg.traj_cfg.max_acc_m_s2 = 5.0;

  SwarmCoordinator coordinator(scfg);
  std::vector<SwarmDronePlan> plans;
  if (!coordinator.PlanSwarmBeforeLaunch(grid, specs, plans)) {
    std::cerr << "4机协同预规划失败!\n";
    return;
  }

  const double planned_min_dist =
      SwarmCoordinator::ComputeMinInterDroneDistance(plans, 0.05);
  std::cout << "  机库预规划成功! 规划轨迹全程最小机间距离: " << std::fixed
            << std::setprecision(2) << planned_min_dist << " m\n";
  for (const auto& p : plans) {
    std::cout << "  - Drone #" << p.drone_id << " | 分配高度层="
              << p.assigned_altitude_m << " m | 起飞延迟=" << p.launch_delay_s
              << " s | 航程时长=" << p.trajectory.TotalDuration() << " s\n";
  }

  // 对 4 架无人机运行独立 6-DoF 动力学 + SE(3) 控制闭环验证实际飞行间距
  MicroUavParams params;
  std::vector<QuadrotorModel> quads(4, QuadrotorModel(params));
  std::vector<Se3DfbcController> ctrls(4, Se3DfbcController(params));
  std::vector<InnerRateController> rctrls(4, InnerRateController(params));

  double max_end_t = 0.0;
  for (int i = 0; i < 4; ++i) {
    quads[i].Reset(specs[i].hangar_slot_pos, 0.0, params.battery_capacity_wh);
    max_end_t = std::max(
        max_end_t, plans[i].launch_delay_s + plans[i].trajectory.TotalDuration());
  }

  std::ofstream ofs(csv_path);
  ofs << "t,d1_x,d1_y,d1_z,d2_x,d2_y,d2_z,d3_x,d3_y,d3_z,d4_x,d4_y,d4_z,min_sep\n";

  constexpr double dt = 0.005;
  double sim_min_sep = 999.0;
  for (int step = 0; step <= static_cast<int>((max_end_t + 0.5) / dt); ++step) {
    const double t = step * dt;
    for (int i = 0; i < 4; ++i) {
      if (t >= plans[i].launch_delay_s) {
        quads[i].Arm(true);
        const FlatReference ref =
            plans[i].trajectory.Sample(t - plans[i].launch_delay_s, 0.0);
        const BodyRateCommand cmd =
            ctrls[i].ComputeControl(quads[i].state(), ref);
        const Vec3 tau = rctrls[i].ComputeBodyTorque(quads[i].state(), cmd, dt);
        quads[i].Step(cmd.collective_thrust_n, tau, dt);
      } else {
        quads[i].Step(0.0, Vec3::Zero(), dt);
      }
    }

    double cur_min_sep = 999.0;
    for (int i = 0; i < 4; ++i) {
      const bool i_air = (t > plans[i].launch_delay_s + 0.1);
      for (int j = i + 1; j < 4; ++j) {
        const bool j_air = (t > plans[j].launch_delay_s + 0.1);
        if (!i_air || !j_air) continue;
        const double d = (quads[i].state().pos - quads[j].state().pos).Norm();
        cur_min_sep = std::min(cur_min_sep, d);
      }
    }
    if (cur_min_sep < 900.0) sim_min_sep = std::min(sim_min_sep, cur_min_sep);

    if (step % 10 == 0) {
      ofs << std::fixed << std::setprecision(4) << t;
      for (int i = 0; i < 4; ++i) {
        ofs << "," << quads[i].state().pos.x << "," << quads[i].state().pos.y
            << "," << quads[i].state().pos.z;
      }
      ofs << "," << (cur_min_sep < 900.0 ? cur_min_sep : 0.0) << "\n";
    }
  }

  std::cout << "  6-DoF 闭环实飞最小机间距离: " << sim_min_sep << " m\n";
  std::cout << "  多机遥测日志已导出       : " << csv_path << "\n";
}

}  // namespace

int main() {
  std::filesystem::create_directories("logs");

  std::vector<BoxObstacle> boxes;
  const VoxelGrid grid = BuildRmucArenaMap(boxes);

  RunSingleMicroUavMission(grid, "logs/rmuc2027_single_mission.csv");
  RunFourDroneSwarmScenario(grid, "logs/rmuc2027_swarm_mission.csv");
  return 0;
}
