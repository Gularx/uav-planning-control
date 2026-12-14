#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "uav_pc/common/math_types.hpp"
#include "uav_pc/control/indi_rate_controller.hpp"
#include "uav_pc/control/se3_dfbc_controller.hpp"
#include "uav_pc/dynamics/quadrotor_model.hpp"
#include "uav_pc/estimation/target_ekf.hpp"
#include "uav_pc/mapping/voxel_grid.hpp"
#include "uav_pc/mission/rmuc2027_fsm.hpp"
#include "uav_pc/planning/astar_3d.hpp"
#include "uav_pc/planning/min_snap_traj.hpp"
#include "uav_pc/planning/swarm_coordinator.hpp"
#include "uav_pc/planning/terminal_guidance.hpp"

namespace {

using namespace uav_pc;

int g_failures = 0;

void Expect(bool cond, const std::string& msg) {
  if (!cond) {
    std::cerr << "[FAIL] " << msg << "\n";
    ++g_failures;
  } else {
    std::cout << "[PASS] " << msg << "\n";
  }
}

void TestMathSo3() {
  const Quat q = Quat::FromEulerZYX(0.35, -0.22, 1.15);
  const Mat3 R = q.ToRotationMatrix();
  const Quat q2 = Quat::FromRotationMatrix(R);
  const Vec3 e = q2.ToEulerZYX();
  Expect(std::abs(e.x - 0.35) < 1e-6 && std::abs(e.y + 0.22) < 1e-6 &&
             std::abs(e.z - 1.15) < 1e-6,
         "SO(3) quaternion <-> rotation matrix <-> Euler ZYX round-trip");
}

void TestAStarObstacleAvoidance() {
  VoxelGrid grid(Vec3{0, 0, 0}, Vec3{12, 8, 4}, 0.25);
  grid.AddBoxObstacle({"Wall", Vec3{5.0, 1.0, 0.0}, Vec3{6.0, 7.0, 3.0}}, 0.3);

  AStar3D astar;
  std::vector<Vec3> path;
  const bool ok = astar.Plan(grid, Vec3{1.0, 4.0, 1.5}, Vec3{10.0, 4.0, 1.5}, path);
  Expect(ok && path.size() >= 3, "3D A* finds collision-free path around wall");

  bool all_free = true;
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    if (!grid.IsSegmentFree(path[i], path[i + 1])) all_free = false;
  }
  Expect(all_free, "3D A* path segments are completely collision-free");

  const auto simplified = AStar3D::SimplifyPath(grid, path, 4.0);
  Expect(simplified.size() <= path.size() && simplified.size() >= 2,
         "Line-of-sight path pruning reduces redundant waypoints");
}

void TestMinSnapContinuityAndLimits() {
  MinSnapTrajectory traj;
  MinSnapConfig cfg;
  cfg.max_vel_m_s = 3.5;
  cfg.max_acc_m_s2 = 5.0;

  const std::vector<Vec3> wps = {
      Vec3{0.0, 0.0, 1.5},
      Vec3{4.0, 1.0, 2.0},
      Vec3{8.0, 4.0, 2.2},
      Vec3{12.0, 3.0, 1.5},
  };
  const bool ok = traj.Generate(wps, Vec3::Zero(), Vec3::Zero(), Vec3::Zero(),
                                Vec3::Zero(), cfg);
  Expect(ok && traj.TotalDuration() > 2.0, "Minimum Snap solves 3-segment 3D trajectory");

  const FlatReference r0 = traj.Sample(0.0);
  const FlatReference rf = traj.Sample(traj.TotalDuration());
  Expect((r0.pos - wps.front()).Norm() < 1e-4 &&
             (rf.pos - wps.back()).Norm() < 1e-4,
         "Minimum Snap satisfies start and end waypoint positions");

  double max_v = 0.0, max_a = 0.0;
  traj.ComputeExtrema(max_v, max_a, 0.01);
  Expect(max_v <= cfg.max_vel_m_s * 1.10 && max_a <= cfg.max_acc_m_s2 * 1.15,
         "Minimum Snap time scaling enforces velocity/acceleration limits");
}

void TestSe3HoverAndTracking() {
  MicroUavParams params;
  QuadrotorModel quad(params);
  Se3DfbcController ctrl(params);
  InnerRateController rctrl(params);

  quad.Reset(Vec3{0.0, 0.0, 1.0}, 0.0, params.battery_capacity_wh);
  quad.Arm(true);

  // Step response to (2.0, -1.5, 2.2) with yaw = 0.8 rad
  FlatReference target;
  target.pos = Vec3{2.0, -1.5, 2.2};
  target.yaw = 0.8;

  constexpr double dt = 0.005;
  for (int i = 0; i < 800; ++i) {  // 4.0 seconds
    const BodyRateCommand cmd = ctrl.ComputeControl(quad.state(), target);
    const Vec3 tau = rctrl.ComputeBodyTorque(quad.state(), cmd, dt);
    quad.Step(cmd.collective_thrust_n, tau, dt);
  }

  const double pos_err = (quad.state().pos - target.pos).Norm();
  const double yaw_err = std::abs(WrapPi(quad.state().quat.ToEulerZYX().z - target.yaw));
  Expect(pos_err < 0.05 && yaw_err < 0.05,
         "SE(3) DFBC + inner rate controller converges accurately to 3D hover target");
  Expect(quad.state().remaining_wh < params.battery_capacity_wh &&
             quad.state().remaining_wh > 3.5,
         "4Wh battery model tracks realistic energy depletion");
}

void TestHangarLaunchConeAndKillSwitch() {
  QuadrotorModel quad;
  quad.Reset(Vec3{1.0, 1.0, 0.05});
  Expect(quad.ApplyHangarLaunchImpulse(Vec3{0.1, 0.0, 2.0}),
         "Hangar launch within 15 deg vertical cone is accepted");
  Expect(!quad.ApplyHangarLaunchImpulse(Vec3{2.0, 0.0, 1.0}),
         "Hangar launch outside 15 deg vertical cone is rejected");

  quad.Arm(true);
  quad.TriggerEmergencyStop();
  Expect(!quad.state().motors_armed && quad.state().emergency_stopped,
         "RMUC 2027 emergency stop switch immediately disarms motors");
}

void TestMovingTargetInterceptAndSwarm() {
  // Test EKF + 3D PNG intercept on a moving target
  MicroUavParams params;
  QuadrotorModel quad(params);
  Se3DfbcController ctrl(params);
  InnerRateController rctrl(params);
  TerminalGuidance guidance;
  TargetEKF ekf;

  quad.Reset(Vec3{0.0, 0.0, 2.0});
  quad.Arm(true);

  bool hit = false;
  constexpr double dt = 0.005;
  for (int i = 0; i < 1000; ++i) {
    const double t = i * dt;
    TargetState gt;
    gt.pos = Vec3{5.0 + 0.8 * t, 1.2 * std::sin(0.5 * t), 0.7};
    gt.vel = Vec3{0.8, 0.6 * std::cos(0.5 * t), 0.0};
    gt.valid = true;

    if (ekf.initialized()) ekf.Predict(dt);
    if (i % 4 == 0) ekf.UpdatePosition(gt.pos);

    if (guidance.IsHit(quad.state(), gt)) {
      hit = true;
      break;
    }
    const FlatReference ref = guidance.ComputeGuidance(quad.state(), ekf.Estimate());
    const BodyRateCommand cmd = ctrl.ComputeControl(quad.state(), ref);
    const Vec3 tau = rctrl.ComputeBodyTorque(quad.state(), cmd, dt);
    quad.Step(cmd.collective_thrust_n, tau, dt);
  }
  Expect(hit, "TargetEKF + 3D PNG terminal guidance intercepts moving target");

  // Test 4-drone RF-free pre-launch swarm planning
  VoxelGrid grid(Vec3{0, 0, 0}, Vec3{28, 15, 4.5}, 0.25);
  grid.AddBoxObstacle({"Center", Vec3{12.5, 6.0, 0.0}, Vec3{15.5, 9.0, 3.8}}, 0.4);
  std::vector<DroneMissionSpec> specs = {
      {1, Vec3{1.8, 2.0, 0.05}, Vec3{22.0, 3.0, 1.5}, 1.8},
      {2, Vec3{1.8, 2.8, 0.05}, Vec3{22.0, 7.5, 1.5}, 2.4},
      {3, Vec3{2.6, 2.0, 0.05}, Vec3{22.0, 12.0, 1.5}, 3.0},
      {4, Vec3{2.6, 2.8, 0.05}, Vec3{18.0, 11.0, 1.8}, 3.6},
  };
  SwarmCoordinator coord;
  std::vector<SwarmDronePlan> plans;
  const bool swarm_ok = coord.PlanSwarmBeforeLaunch(grid, specs, plans);
  const double min_sep = SwarmCoordinator::ComputeMinInterDroneDistance(plans, 0.05);
  Expect(swarm_ok && plans.size() == 4 && min_sep >= 0.80,
         "4-UAV hangar swarm pre-planner maintains >=0.8m separation without RF comms");
}

}  // namespace

int main() {
  TestMathSo3();
  TestAStarObstacleAvoidance();
  TestMinSnapContinuityAndLimits();
  TestSe3HoverAndTracking();
  TestHangarLaunchConeAndKillSwitch();
  TestMovingTargetInterceptAndSwarm();

  if (g_failures == 0) {
    std::cout << "\nAll unit tests PASSED!\n";
    return 0;
  }
  std::cerr << "\n" << g_failures << " unit test(s) FAILED!\n";
  return 1;
}
