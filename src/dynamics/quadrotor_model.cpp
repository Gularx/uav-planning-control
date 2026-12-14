#include "uav_pc/dynamics/quadrotor_model.hpp"

#include <cmath>

namespace uav_pc {

QuadrotorModel::QuadrotorModel(const MicroUavParams& params) : params_(params) {
  Reset(Vec3::Zero(), 0.0, params_.battery_capacity_wh);
}

void QuadrotorModel::Reset(const Vec3& init_pos, double init_yaw,
                           double init_wh) {
  state_ = UavState{};
  state_.pos = init_pos;
  state_.vel = Vec3::Zero();
  state_.quat = Quat::FromEulerZYX(0.0, 0.0, init_yaw);
  state_.omega = Vec3::Zero();
  state_.remaining_wh =
      (init_wh >= 0.0) ? Clamp(init_wh, 0.0, params_.battery_capacity_wh)
                       : params_.battery_capacity_wh;
  const double soc = (params_.battery_capacity_wh > 1e-6)
                         ? (state_.remaining_wh / params_.battery_capacity_wh)
                         : 0.0;
  state_.voltage_v = params_.empty_voltage_v +
                     soc * (params_.full_voltage_v - params_.empty_voltage_v);
  state_.motors_armed = false;
  state_.emergency_stopped = false;
}

bool QuadrotorModel::ApplyHangarLaunchImpulse(const Vec3& launch_vel) {
  // RMUC 2027 规则: 机库可提供初始起飞动力，方向限于机库竖直法线 15° 张角内
  const double speed = launch_vel.Norm();
  if (speed < 1e-6) return true;
  if (launch_vel.z <= 0.0) return false;
  const double cos_angle = launch_vel.z / speed;
  const double max_cone_rad = 15.0 * kPi / 180.0;
  if (cos_angle < std::cos(max_cone_rad)) {
    return false;
  }
  state_.vel += launch_vel;
  return true;
}

void QuadrotorModel::TriggerEmergencyStop() {
  state_.emergency_stopped = true;
  state_.motors_armed = false;
}

void QuadrotorModel::Arm(bool armed) {
  if (state_.emergency_stopped) {
    state_.motors_armed = false;
    return;
  }
  state_.motors_armed = armed;
}

QuadrotorModel::Derivative QuadrotorModel::ComputeDerivative(
    const UavState& s, double thrust_n, const Vec3& torque_nm,
    const Vec3& wind_accel) const {
  Derivative d;
  d.dpos = s.vel;

  const Mat3 R = s.quat.ToRotationMatrix();
  const Vec3 thrust_world = R * Vec3{0.0, 0.0, thrust_n};
  const Vec3 drag_force{
      -params_.drag_coeff_xy * s.vel.x,
      -params_.drag_coeff_xy * s.vel.y,
      -params_.drag_coeff_z * s.vel.z,
  };
  d.dvel = (thrust_world + drag_force) / params_.mass_kg +
           Vec3{0.0, 0.0, -kGravity} + wind_accel;

  // Quaternion kinematics: q_dot = 0.5 * q \otimes (0, omega)
  const Quat omega_q{0.0, s.omega.x, s.omega.y, s.omega.z};
  const Quat qdot = s.quat * omega_q;
  d.dquat = {0.5 * qdot.w, 0.5 * qdot.x, 0.5 * qdot.y, 0.5 * qdot.z};

  // Euler rigid body equation: J * omega_dot = tau - omega x (J * omega)
  const Vec3 J_omega = params_.inertia_diag.CwiseProd(s.omega);
  const Vec3 gyro = s.omega.Cross(J_omega);
  const Vec3 net_tau = torque_nm - gyro;
  d.domega = {
      net_tau.x / params_.inertia_diag.x,
      net_tau.y / params_.inertia_diag.y,
      net_tau.z / params_.inertia_diag.z,
  };
  return d;
}

void QuadrotorModel::Step(double collective_thrust_n,
                          const Vec3& body_torque_nm, double dt,
                          const Vec3& wind_accel_world) {
  if (dt <= 0.0) return;

  double thrust = 0.0;
  Vec3 torque = Vec3::Zero();

  if (state_.motors_armed && !state_.emergency_stopped &&
      state_.remaining_wh > 1e-5) {
    // 电池电量低时最大可用推力略受电压限制
    const double volt_ratio =
        Clamp(state_.voltage_v / params_.nominal_voltage_v, 0.75, 1.15);
    const double max_avail_thrust =
        params_.max_thrust_n * std::min(1.0, volt_ratio * volt_ratio);
    thrust = Clamp(collective_thrust_n, 0.0, max_avail_thrust);

    // 根据臂长与最大推力估算三轴最大物理力矩饱和
    const double max_tau_xy = 0.35 * max_avail_thrust * params_.arm_length_m;
    const double max_tau_z = 0.5 * max_avail_thrust * params_.torque_thrust_ratio;
    torque = {
        Clamp(body_torque_nm.x, -max_tau_xy, max_tau_xy),
        Clamp(body_torque_nm.y, -max_tau_xy, max_tau_xy),
        Clamp(body_torque_nm.z, -max_tau_z, max_tau_z),
    };
  }

  auto advance = [](const UavState& base, const Derivative& k, double h) {
    UavState s = base;
    s.pos += k.dpos * h;
    s.vel += k.dvel * h;
    s.quat = Quat{base.quat.w + k.dquat.w * h, base.quat.x + k.dquat.x * h,
                  base.quat.y + k.dquat.y * h, base.quat.z + k.dquat.z * h}
                 .Normalized();
    s.omega += k.domega * h;
    return s;
  };

  const Derivative k1 =
      ComputeDerivative(state_, thrust, torque, wind_accel_world);
  const Derivative k2 = ComputeDerivative(advance(state_, k1, 0.5 * dt), thrust,
                                          torque, wind_accel_world);
  const Derivative k3 = ComputeDerivative(advance(state_, k2, 0.5 * dt), thrust,
                                          torque, wind_accel_world);
  const Derivative k4 = ComputeDerivative(advance(state_, k3, dt), thrust,
                                          torque, wind_accel_world);

  state_.pos += (k1.dpos + 2.0 * k2.dpos + 2.0 * k3.dpos + k4.dpos) * (dt / 6.0);
  state_.vel += (k1.dvel + 2.0 * k2.dvel + 2.0 * k3.dvel + k4.dvel) * (dt / 6.0);
  state_.quat = Quat{
      state_.quat.w +
          (k1.dquat.w + 2.0 * k2.dquat.w + 2.0 * k3.dquat.w + k4.dquat.w) *
              (dt / 6.0),
      state_.quat.x +
          (k1.dquat.x + 2.0 * k2.dquat.x + 2.0 * k3.dquat.x + k4.dquat.x) *
              (dt / 6.0),
      state_.quat.y +
          (k1.dquat.y + 2.0 * k2.dquat.y + 2.0 * k3.dquat.y + k4.dquat.y) *
              (dt / 6.0),
      state_.quat.z +
          (k1.dquat.z + 2.0 * k2.dquat.z + 2.0 * k3.dquat.z + k4.dquat.z) *
              (dt / 6.0),
  }
                    .Normalized();
  state_.omega +=
      (k1.domega + 2.0 * k2.domega + 2.0 * k3.domega + k4.domega) * (dt / 6.0);

  // 地面接触与防穿透约束 (z >= 0)
  if (state_.pos.z <= 0.0) {
    state_.pos.z = 0.0;
    if (state_.vel.z < 0.0) state_.vel.z = 0.0;
    // 地面摩擦阻尼
    state_.vel.x *= std::max(0.0, 1.0 - 8.0 * dt);
    state_.vel.y *= std::max(0.0, 1.0 - 8.0 * dt);
    state_.omega *= std::max(0.0, 1.0 - 15.0 * dt);
  }

  // 4Wh 电池功耗积分: 旋翼动量理论 P_prop ~ P_hover * (T / (m*g))^(3/2) + 航电功耗
  const double hover_thrust = params_.mass_kg * kGravity;
  const double thrust_ratio = (hover_thrust > 1e-6) ? (thrust / hover_thrust) : 0.0;
  const double prop_power_w =
      params_.hover_elec_power_w * std::pow(std::max(0.0, thrust_ratio), 1.5);
  const double total_power_w = params_.avionics_power_w + prop_power_w;
  const double consumed_wh = total_power_w * (dt / 3600.0);

  state_.remaining_wh = std::max(0.0, state_.remaining_wh - consumed_wh);
  const double soc = (params_.battery_capacity_wh > 1e-6)
                         ? (state_.remaining_wh / params_.battery_capacity_wh)
                         : 0.0;
  // 简化电压曲线 + 负载压降
  const double open_circuit_v =
      params_.empty_voltage_v +
      soc * (params_.full_voltage_v - params_.empty_voltage_v);
  const double load_sag_v = 0.008 * total_power_w;
  state_.voltage_v = std::max(params_.empty_voltage_v * 0.9,
                              open_circuit_v - load_sag_v);
  state_.timestamp_s += dt;
}

}  // namespace uav_pc
