#include "uav_pc/planning/terminal_guidance.hpp"

#include <algorithm>
#include <cmath>

namespace uav_pc {

TerminalGuidance::TerminalGuidance(const TerminalGuidanceConfig& cfg)
    : cfg_(cfg) {}

bool TerminalGuidance::IsHit(const UavState& uav,
                             const TargetState& target) const {
  if (!target.valid) return false;
  return (target.pos - uav.pos).Norm() <= cfg_.hit_radius_m;
}

FlatReference TerminalGuidance::ComputeGuidance(const UavState& uav,
                                                const TargetState& target,
                                                double dt_lookahead) const {
  FlatReference ref;
  if (!target.valid) {
    ref.pos = uav.pos;
    ref.vel = Vec3::Zero();
    ref.acc = Vec3::Zero();
    ref.yaw = uav.quat.ToEulerZYX().z;
    return ref;
  }

  Vec3 target_aim = target.pos;
  target_aim.z = std::max(target_aim.z, cfg_.min_altitude_m);

  const Vec3 r = target_aim - uav.pos;
  const double R = std::max(0.05, r.Norm());
  const Vec3 los = r / R;
  const Vec3 v_rel = target.vel - uav.vel;

  // Closing speed along line of sight
  const double v_close = -v_rel.Dot(los);

  // 3D Line-of-Sight angular velocity: Omega = (r x v_rel) / R^2
  const Vec3 omega_los = r.Cross(v_rel) / (R * R);

  // True 3D Proportional Navigation lateral acceleration: a_lat = N * Vc * (Omega x los)
  const double eff_vc = std::max(v_close, 0.5 * cfg_.closing_speed_m_s);
  const Vec3 a_lat = (cfg_.nav_gain_n * eff_vc) * omega_los.Cross(los);

  // Longitudinal acceleration along LOS to regulate closing velocity
  const double speed_err = cfg_.closing_speed_m_s - v_close;
  const Vec3 a_lon = los * Clamp(2.2 * speed_err, -6.0, 8.0);

  Vec3 a_cmd = a_lat + a_lon;
  const double a_norm = a_cmd.Norm();
  if (a_norm > cfg_.max_accel_m_s2) {
    a_cmd = a_cmd * (cfg_.max_accel_m_s2 / a_norm);
  }

  // Soft floor protection so micro-UAV does not slam into ground before armor
  if (uav.pos.z < cfg_.min_altitude_m && a_cmd.z < 0.0) {
    a_cmd.z = 2.5 * (cfg_.min_altitude_m - uav.pos.z);
  }

  // Compute lead intercept velocity target for smooth velocity tracking
  const double t_go = Clamp(R / std::max(2.0, cfg_.closing_speed_m_s), 0.05, 1.5);
  Vec3 intercept_pt = target_aim + target.vel * t_go;
  intercept_pt.z = std::max(intercept_pt.z, cfg_.min_altitude_m);

  const Vec3 dir_intercept = (intercept_pt - uav.pos).Normalized();
  const Vec3 v_des = dir_intercept * cfg_.closing_speed_m_s;

  ref.vel = v_des;
  ref.acc = a_cmd;
  ref.pos = uav.pos + v_des * dt_lookahead + 0.5 * a_cmd * (dt_lookahead * dt_lookahead);
  ref.pos.z = std::max(ref.pos.z, cfg_.min_altitude_m);
  ref.jerk = Vec3::Zero();

  // Keep nose / front camera locked onto target
  const double horiz_sq = r.x * r.x + r.y * r.y;
  if (horiz_sq > 0.04) {
    ref.yaw = std::atan2(r.y, r.x);
  } else {
    ref.yaw = uav.quat.ToEulerZYX().z;
  }
  ref.yaw_rate = 0.0;
  return ref;
}

}  // namespace uav_pc
