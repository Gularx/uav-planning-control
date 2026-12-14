#include "uav_pc/control/se3_dfbc_controller.hpp"

#include <cmath>

namespace uav_pc {

Se3DfbcController::Se3DfbcController(const MicroUavParams& params,
                                     const Se3ControllerGains& gains)
    : params_(params), gains_(gains) {}

BodyRateCommand Se3DfbcController::ComputeControl(
    const UavState& state, const FlatReference& ref) const {
  BodyRateCommand cmd;
  if (!state.motors_armed || state.emergency_stopped) {
    cmd.collective_thrust_n = 0.0;
    cmd.normalized_thrust = 0.0;
    cmd.desired_quat = state.quat;
    cmd.body_rate_rad_s = Vec3::Zero();
    return cmd;
  }

  // 1. 位置/速度反馈 + 加速度前馈 + 气动线性阻力前馈
  const Vec3 e_p = ref.pos - state.pos;
  const Vec3 e_v = ref.vel - state.vel;
  const Vec3 a_drag{
      (params_.drag_coeff_xy / params_.mass_kg) * ref.vel.x,
      (params_.drag_coeff_xy / params_.mass_kg) * ref.vel.y,
      (params_.drag_coeff_z / params_.mass_kg) * ref.vel.z,
  };

  Vec3 a_cmd = ref.acc + gains_.kp.CwiseProd(e_p) + gains_.kv.CwiseProd(e_v) +
               a_drag + Vec3{0.0, 0.0, kGravity};

  // 2. 最大倾角安全限幅 (防止微型机姿态翻转)
  constexpr double kMinVerticalAcc = 1.5;
  if (a_cmd.z < kMinVerticalAcc) a_cmd.z = kMinVerticalAcc;
  const double max_lat_acc = a_cmd.z * std::tan(params_.max_tilt_rad);
  const double lat_norm = std::hypot(a_cmd.x, a_cmd.y);
  if (lat_norm > max_lat_acc && lat_norm > 1e-9) {
    const double s = max_lat_acc / lat_norm;
    a_cmd.x *= s;
    a_cmd.y *= s;
  }

  // 3. 微分平坦构造期望姿态 R_d = [x_b, y_b, z_b]
  const double a_mag = std::max(0.1, a_cmd.Norm());
  const Vec3 z_b = a_cmd / a_mag;
  const Vec3 x_c{std::cos(ref.yaw), std::sin(ref.yaw), 0.0};
  Vec3 y_b = z_b.Cross(x_c);
  if (y_b.Norm() < 1e-6) {
    y_b = z_b.Cross(Vec3{0.0, 1.0, 0.0});
  }
  y_b = y_b.Normalized();
  const Vec3 x_b = y_b.Cross(z_b).Normalized();

  const Mat3 R_des = Mat3::FromCols(x_b, y_b, z_b);
  const Quat q_des = Quat::FromRotationMatrix(R_des);
  cmd.desired_quat = q_des;

  // 4. 总推力投影到当前机体 Z 轴
  const Mat3 R_cur = state.quat.ToRotationMatrix();
  const Vec3 cur_zb = R_cur.Col(2);
  const double thrust_n = params_.mass_kg * a_cmd.Dot(cur_zb);
  cmd.collective_thrust_n =
      Clamp(thrust_n, params_.min_thrust_n, params_.max_thrust_n);

  // 5. 4Wh 电池电压压降油门补偿 (供真实 PX4/Betaflight 发送归一化油门使用)
  const double hover_thrust = params_.mass_kg * kGravity;
  const double volt_ratio =
      Clamp(params_.nominal_voltage_v / std::max(5.5, state.voltage_v), 0.85,
            1.35);
  const double raw_thr =
      gains_.hover_throttle * (cmd.collective_thrust_n / hover_thrust);
  cmd.normalized_thrust = Clamp(raw_thr * std::pow(volt_ratio, 1.5), 0.0, 1.0);

  // 6. 微分平坦解析计算期望角速度前馈 (由参考 Jerk 导出)
  const Vec3 h_omega = (ref.jerk - z_b * z_b.Dot(ref.jerk)) / a_mag;
  const Vec3 omega_ff{
      -h_omega.Dot(y_b),
      h_omega.Dot(x_b),
      ref.yaw_rate * z_b.z,
  };

  // 7. SO(3) 四元数姿态误差反馈 -> 期望机体系角速度
  Quat q_err = state.quat.Conjugate() * q_des;
  q_err.Normalize();
  const double sign_w = (q_err.w >= 0.0) ? 1.0 : -1.0;
  const Vec3 att_err{2.0 * sign_w * q_err.x, 2.0 * sign_w * q_err.y,
                     2.0 * sign_w * q_err.z};

  const Vec3 omega_cmd = omega_ff + gains_.kr_att.CwiseProd(att_err);
  cmd.body_rate_rad_s = {
      Clamp(omega_cmd.x, -params_.max_body_rate_rad_s,
            params_.max_body_rate_rad_s),
      Clamp(omega_cmd.y, -params_.max_body_rate_rad_s,
            params_.max_body_rate_rad_s),
      Clamp(omega_cmd.z, -params_.max_body_rate_rad_s,
            params_.max_body_rate_rad_s),
  };

  return cmd;
}

}  // namespace uav_pc
