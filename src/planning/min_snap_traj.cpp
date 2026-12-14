#include "uav_pc/planning/min_snap_traj.hpp"

#include <algorithm>
#include <cmath>

#include "uav_pc/common/linear_solver.hpp"

namespace uav_pc {

namespace {

// Returns falling factorial k * (k-1) * ... * (k-d+1)
double FallingFact(int k, int d) {
  if (d == 0) return 1.0;
  if (k < d) return 0.0;
  double res = 1.0;
  for (int i = 0; i < d; ++i) res *= static_cast<double>(k - i);
  return res;
}

double EvalPolyDeriv(const std::array<double, 8>& c, double tau, int d,
                     double inv_T_pow_d) {
  double val = 0.0;
  double tau_pow = 1.0;
  for (int k = d; k < 8; ++k) {
    val += FallingFact(k, d) * c[k] * tau_pow;
    tau_pow *= tau;
  }
  return val * inv_T_pow_d;
}

}  // namespace

bool MinSnapTrajectory::SolveAxis(int axis, const std::vector<Vec3>& waypoints,
                                  const std::vector<double>& durations,
                                  double v0, double a0, double vf, double af) {
  const std::size_t M = durations.size();
  const std::size_t N = 8 * M;

  std::vector<std::vector<double>> A(N, std::vector<double>(N, 0.0));
  std::vector<double> b(N, 0.0);
  std::size_t row = 0;

  // 1. Endpoint positions for each segment: p_i(0) = w_i, p_i(1) = w_{i+1} (2M rows)
  for (std::size_t i = 0; i < M; ++i) {
    const std::size_t base = 8 * i;
    // tau = 0
    A[row][base + 0] = 1.0;
    b[row] = waypoints[i][axis];
    ++row;

    // tau = 1
    for (int k = 0; k < 8; ++k) A[row][base + k] = 1.0;
    b[row] = waypoints[i + 1][axis];
    ++row;
  }

  // 2. Start boundary conditions at segment 0, tau = 0: vel, acc, jerk (3 rows)
  {
    const double T0 = durations[0];
    // d = 1: c1 / T0 = v0  =>  c1 = v0 * T0
    A[row][1] = 1.0;
    b[row] = v0 * T0;
    ++row;
    // d = 2: 2*c2 / T0^2 = a0  =>  2*c2 = a0 * T0^2
    A[row][2] = 2.0;
    b[row] = a0 * T0 * T0;
    ++row;
    // d = 3: 6*c3 / T0^3 = 0
    A[row][3] = 6.0;
    b[row] = 0.0;
    ++row;
  }

  // 3. End boundary conditions at segment M-1, tau = 1: vel, acc, jerk (3 rows)
  {
    const std::size_t base = 8 * (M - 1);
    const double Tf = durations[M - 1];
    // d = 1
    for (int k = 1; k < 8; ++k) A[row][base + k] = FallingFact(k, 1);
    b[row] = vf * Tf;
    ++row;
    // d = 2
    for (int k = 2; k < 8; ++k) A[row][base + k] = FallingFact(k, 2);
    b[row] = af * Tf * Tf;
    ++row;
    // d = 3 (zero terminal jerk)
    for (int k = 3; k < 8; ++k) A[row][base + k] = FallingFact(k, 3);
    b[row] = 0.0;
    ++row;
  }

  // 4. Interior continuity for derivatives d = 1..6 (exact Euler-Lagrange
  // optimality conditions for Minimum Snap piecewise 7th-order polynomial)
  for (std::size_t i = 0; i + 1 < M; ++i) {
    const std::size_t left = 8 * i;
    const std::size_t right = 8 * (i + 1);
    const double Ti = durations[i];
    const double Tj = durations[i + 1];
    const double Tbar = std::sqrt(Ti * Tj);  // Row scaling for conditioning

    for (int d = 1; d <= 6; ++d) {
      const double scale_l = std::pow(Tbar / Ti, d);
      const double scale_r = std::pow(Tbar / Tj, d);
      for (int k = d; k < 8; ++k) {
        A[row][left + k] = FallingFact(k, d) * scale_l;
      }
      A[row][right + d] = -FallingFact(d, d) * scale_r;
      b[row] = 0.0;
      ++row;
    }
  }

  std::vector<double> sol;
  if (!SolveLinearSystem(std::move(A), std::move(b), sol)) {
    return false;
  }

  for (std::size_t i = 0; i < M; ++i) {
    for (int k = 0; k < 8; ++k) {
      segments_[i].coeffs[axis][k] = sol[8 * i + k];
    }
  }
  return true;
}

bool MinSnapTrajectory::Generate(const std::vector<Vec3>& waypoints,
                                 const Vec3& start_vel, const Vec3& start_acc,
                                 const Vec3& end_vel, const Vec3& end_acc,
                                 const MinSnapConfig& cfg) {
  segments_.clear();
  cum_times_.clear();
  total_duration_ = 0.0;

  if (waypoints.size() < 2) return false;

  // Filter out near-duplicate consecutive waypoints
  std::vector<Vec3> pts;
  pts.push_back(waypoints.front());
  for (std::size_t i = 1; i < waypoints.size(); ++i) {
    if ((waypoints[i] - pts.back()).Norm() > 1e-3) {
      pts.push_back(waypoints[i]);
    }
  }
  if (pts.size() < 2) {
    // Degenerate hover at single waypoint
    Segment seg;
    seg.duration_s = cfg.min_seg_time_s;
    for (int ax = 0; ax < 3; ++ax) {
      seg.coeffs[ax].fill(0.0);
      seg.coeffs[ax][0] = pts.front()[ax];
    }
    segments_.push_back(seg);
    cum_times_ = {0.0, seg.duration_s};
    total_duration_ = seg.duration_s;
    return true;
  }

  const std::size_t M = pts.size() - 1;
  std::vector<double> durations(M, cfg.min_seg_time_s);

  // Initial trapezoidal time allocation
  const double v_nom = std::max(0.5, 0.7 * cfg.max_vel_m_s);
  const double a_nom = std::max(1.0, 0.7 * cfg.max_acc_m_s2);
  for (std::size_t i = 0; i < M; ++i) {
    const double d = (pts[i + 1] - pts[i]).Norm();
    const double t_tri = std::sqrt(4.0 * d / a_nom);
    const double t_trap = (d / v_nom) + (v_nom / a_nom);
    const double t_est = (d < (v_nom * v_nom / a_nom)) ? t_tri : t_trap;
    durations[i] = std::max(cfg.min_seg_time_s, t_est);
  }

  // Solve & iteratively time-scale to respect max_vel and max_acc
  for (int iter = 0; iter < std::max(1, cfg.max_time_scale_iters); ++iter) {
    segments_.assign(M, Segment{});
    for (std::size_t i = 0; i < M; ++i) segments_[i].duration_s = durations[i];

    bool ok = true;
    for (int ax = 0; ax < 3; ++ax) {
      if (!SolveAxis(ax, pts, durations, start_vel[ax], start_acc[ax],
                     end_vel[ax], end_acc[ax])) {
        ok = false;
        break;
      }
    }
    if (!ok) {
      segments_.clear();
      return false;
    }

    cum_times_.assign(M + 1, 0.0);
    for (std::size_t i = 0; i < M; ++i) {
      cum_times_[i + 1] = cum_times_[i] + durations[i];
    }
    total_duration_ = cum_times_.back();

    double max_v = 0.0, max_a = 0.0;
    ComputeExtrema(max_v, max_a, 0.02);

    const double v_ratio = max_v / std::max(0.1, cfg.max_vel_m_s);
    const double a_ratio = std::sqrt(max_a / std::max(0.1, cfg.max_acc_m_s2));
    const double scale = std::max(v_ratio, a_ratio);
    if (scale <= 1.03) break;

    const double applied_scale = std::min(1.6, scale * 1.04);
    for (double& T : durations) T *= applied_scale;
  }

  return true;
}

FlatReference MinSnapTrajectory::Sample(double t_s, double default_yaw) const {
  FlatReference ref;
  if (segments_.empty()) {
    ref.yaw = default_yaw;
    return ref;
  }

  const double t = Clamp(t_s, 0.0, total_duration_);
  std::size_t seg_idx = segments_.size() - 1;
  for (std::size_t i = 0; i < segments_.size(); ++i) {
    if (t <= cum_times_[i + 1] || i + 1 == segments_.size()) {
      seg_idx = i;
      break;
    }
  }

  const Segment& seg = segments_[seg_idx];
  const double T = seg.duration_s;
  const double tau = Clamp((t - cum_times_[seg_idx]) / T, 0.0, 1.0);
  const double invT = 1.0 / T;
  const double invT2 = invT * invT;
  const double invT3 = invT2 * invT;

  for (int ax = 0; ax < 3; ++ax) {
    ref.pos[ax] = EvalPolyDeriv(seg.coeffs[ax], tau, 0, 1.0);
    ref.vel[ax] = EvalPolyDeriv(seg.coeffs[ax], tau, 1, invT);
    ref.acc[ax] = EvalPolyDeriv(seg.coeffs[ax], tau, 2, invT2);
    ref.jerk[ax] = EvalPolyDeriv(seg.coeffs[ax], tau, 3, invT3);
  }

  // Tangential yaw along horizontal velocity when moving fast enough
  const double v_xy_sq = ref.vel.x * ref.vel.x + ref.vel.y * ref.vel.y;
  if (v_xy_sq > 0.09) {
    ref.yaw = std::atan2(ref.vel.y, ref.vel.x);
    ref.yaw_rate =
        Clamp((ref.vel.x * ref.acc.y - ref.vel.y * ref.acc.x) / v_xy_sq, -3.0,
              3.0);
  } else {
    ref.yaw = default_yaw;
    ref.yaw_rate = 0.0;
  }

  return ref;
}

void MinSnapTrajectory::ComputeExtrema(double& max_vel, double& max_acc,
                                       double sample_dt) const {
  max_vel = 0.0;
  max_acc = 0.0;
  if (segments_.empty()) return;

  const int n =
      std::max(2, static_cast<int>(std::ceil(total_duration_ / sample_dt)));
  for (int i = 0; i <= n; ++i) {
    const double t =
        total_duration_ * static_cast<double>(i) / static_cast<double>(n);
    const FlatReference r = Sample(t);
    max_vel = std::max(max_vel, r.vel.Norm());
    max_acc = std::max(max_acc, r.acc.Norm());
  }
}

}  // namespace uav_pc
