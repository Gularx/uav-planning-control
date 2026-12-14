#include "uav_pc/control/indi_rate_controller.hpp"

namespace uav_pc {

InnerRateController::InnerRateController(const MicroUavParams& params,
                                         const RateControllerGains& gains)
    : params_(params), gains_(gains) {}

void InnerRateController::Reset() {
  prev_omega_err_ = Vec3::Zero();
  has_prev_ = false;
}

Vec3 InnerRateController::ComputeBodyTorque(const UavState& state,
                                            const BodyRateCommand& cmd,
                                            double dt) {
  if (!state.motors_armed || state.emergency_stopped) {
    Reset();
    return Vec3::Zero();
  }

  const Vec3 omega_err = cmd.body_rate_rad_s - state.omega;
  Vec3 d_err = Vec3::Zero();
  if (has_prev_ && dt > 1e-6) {
    d_err = (omega_err - prev_omega_err_) / dt;
  }
  prev_omega_err_ = omega_err;
  has_prev_ = true;

  // Desired angular acceleration + gyroscopic decoupling torque:
  // tau = J * alpha_des + omega x (J * omega)
  const Vec3 alpha_des =
      gains_.kp_rate.CwiseProd(omega_err) + gains_.kd_rate.CwiseProd(d_err);
  const Vec3 J_omega = params_.inertia_diag.CwiseProd(state.omega);
  return params_.inertia_diag.CwiseProd(alpha_des) + state.omega.Cross(J_omega);
}

}  // namespace uav_pc
