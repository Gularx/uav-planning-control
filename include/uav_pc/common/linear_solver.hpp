#pragma once

#include <cmath>
#include <vector>

namespace uav_pc {

// Lightweight Gaussian elimination with partial pivoting for Ax = b.
// Used by Minimum Snap trajectory generation without external BLAS/Eigen deps.
inline bool SolveLinearSystem(std::vector<std::vector<double>> A,
                              std::vector<double> b,
                              std::vector<double>& x) {
  const std::size_t n = b.size();
  if (n == 0 || A.size() != n) return false;
  for (const auto& row : A) {
    if (row.size() != n) return false;
  }

  for (std::size_t col = 0; col < n; ++col) {
    // Partial pivot selection
    std::size_t pivot = col;
    double max_val = std::abs(A[col][col]);
    for (std::size_t r = col + 1; r < n; ++r) {
      const double v = std::abs(A[r][col]);
      if (v > max_val) {
        max_val = v;
        pivot = r;
      }
    }
    if (max_val < 1e-12) return false;

    if (pivot != col) {
      std::swap(A[pivot], A[col]);
      std::swap(b[pivot], b[col]);
    }

    const double diag = A[col][col];
    for (std::size_t r = col + 1; r < n; ++r) {
      const double factor = A[r][col] / diag;
      if (std::abs(factor) < 1e-15) continue;
      A[r][col] = 0.0;
      for (std::size_t c = col + 1; c < n; ++c) {
        A[r][c] -= factor * A[col][c];
      }
      b[r] -= factor * b[col];
    }
  }

  x.assign(n, 0.0);
  for (int i = static_cast<int>(n) - 1; i >= 0; --i) {
    double sum = b[i];
    for (std::size_t c = static_cast<std::size_t>(i) + 1; c < n; ++c) {
      sum -= A[i][c] * x[c];
    }
    x[i] = sum / A[i][i];
  }
  return true;
}

}  // namespace uav_pc
