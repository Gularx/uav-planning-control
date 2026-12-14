#include "uav_pc/estimation/target_ekf.hpp"

namespace uav_pc {

TargetEKF::TargetEKF(double process_noise_acc, double meas_noise_pos)
    : q_acc_(process_noise_acc), r_pos_(meas_noise_pos) {
  for (auto& row : P_) row.fill(0.0);
}

void TargetEKF::Reset(const Vec3& init_pos, const Vec3& init_vel) {
  x_ = {init_pos.x, init_pos.y, init_pos.z, init_vel.x, init_vel.y, init_vel.z};
  for (auto& row : P_) row.fill(0.0);
  for (int i = 0; i < 3; ++i) P_[i][i] = 0.2;
  for (int i = 3; i < 6; ++i) P_[i][i] = 2.0;
  initialized_ = true;
}

void TargetEKF::Predict(double dt) {
  if (!initialized_ || dt <= 0.0) return;

  // x = F * x (constant velocity model per axis)
  for (int i = 0; i < 3; ++i) {
    x_[i] += x_[i + 3] * dt;
  }

  // Since the 3 axes are decoupled in CV model, update each 2x2 block exactly
  const double q_var = q_acc_ * q_acc_;
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;

  for (int i = 0; i < 3; ++i) {
    const int p = i;
    const int v = i + 3;
    const double p00 = P_[p][p];
    const double p01 = P_[p][v];
    const double p10 = P_[v][p];
    const double p11 = P_[v][v];

    P_[p][p] = p00 + dt * (p10 + p01) + dt2 * p11 + 0.25 * dt4 * q_var;
    P_[p][v] = p01 + dt * p11 + 0.5 * dt3 * q_var;
    P_[v][p] = p10 + dt * p11 + 0.5 * dt3 * q_var;
    P_[v][v] = p11 + dt2 * q_var;
  }
}

void TargetEKF::UpdatePosition(const Vec3& measured_pos) {
  if (!initialized_) {
    Reset(measured_pos, Vec3::Zero());
    return;
  }

  const double r_var = r_pos_ * r_pos_;
  for (int i = 0; i < 3; ++i) {
    const int p = i;
    const int v = i + 3;
    const double z = measured_pos[i];
    const double y = z - x_[p];
    const double S = P_[p][p] + r_var;
    if (S < 1e-12) continue;

    const double k0 = P_[p][p] / S;
    const double k1 = P_[v][p] / S;

    x_[p] += k0 * y;
    x_[v] += k1 * y;

    const double p00 = P_[p][p];
    const double p01 = P_[p][v];
    const double p10 = P_[v][p];
    const double p11 = P_[v][v];

    P_[p][p] = (1.0 - k0) * p00;
    P_[p][v] = (1.0 - k0) * p01;
    P_[v][p] = p10 - k1 * p00;
    P_[v][v] = p11 - k1 * p01;
  }
}

TargetState TargetEKF::Estimate() const {
  TargetState s;
  s.pos = {x_[0], x_[1], x_[2]};
  s.vel = {x_[3], x_[4], x_[5]};
  s.valid = initialized_;
  return s;
}

Vec3 TargetEKF::PredictPosition(double horizon_s) const {
  return {
      x_[0] + x_[3] * horizon_s,
      x_[1] + x_[4] * horizon_s,
      x_[2] + x_[5] * horizon_s,
  };
}

}  // namespace uav_pc
