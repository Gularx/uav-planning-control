#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace uav_pc {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

inline double Clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

inline double WrapPi(double angle) {
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};

  constexpr Vec3() = default;
  constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

  double& operator[](int i) { return (i == 0) ? x : (i == 1 ? y : z); }
  double operator[](int i) const { return (i == 0) ? x : (i == 1 ? y : z); }

  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }

  Vec3& operator+=(const Vec3& o) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  Vec3& operator-=(const Vec3& o) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  Vec3& operator*=(double s) {
    x *= s;
    y *= s;
    z *= s;
    return *this;
  }

  double Dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 Cross(const Vec3& o) const {
    return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
  }
  double NormSq() const { return x * x + y * y + z * z; }
  double Norm() const { return std::sqrt(NormSq()); }

  Vec3 Normalized(double eps = 1e-9) const {
    const double n = Norm();
    if (n < eps) return {0.0, 0.0, 0.0};
    return (*this) / n;
  }

  Vec3 CwiseProd(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }

  static constexpr Vec3 Zero() { return {0.0, 0.0, 0.0}; }
  static constexpr Vec3 UnitX() { return {1.0, 0.0, 0.0}; }
  static constexpr Vec3 UnitY() { return {0.0, 1.0, 0.0}; }
  static constexpr Vec3 UnitZ() { return {0.0, 0.0, 1.0}; }
};

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

struct Mat3 {
  // Row-major 3x3 matrix
  std::array<double, 9> m{1, 0, 0, 0, 1, 0, 0, 0, 1};

  double& operator()(int r, int c) { return m[r * 3 + c]; }
  double operator()(int r, int c) const { return m[r * 3 + c]; }

  static Mat3 Identity() { return Mat3{}; }
  static Mat3 Zero() {
    Mat3 r;
    r.m.fill(0.0);
    return r;
  }
  static Mat3 Diag(const Vec3& d) {
    Mat3 r = Zero();
    r(0, 0) = d.x;
    r(1, 1) = d.y;
    r(2, 2) = d.z;
    return r;
  }
  static Mat3 FromCols(const Vec3& c0, const Vec3& c1, const Vec3& c2) {
    Mat3 r;
    r(0, 0) = c0.x; r(0, 1) = c1.x; r(0, 2) = c2.x;
    r(1, 0) = c0.y; r(1, 1) = c1.y; r(1, 2) = c2.y;
    r(2, 0) = c0.z; r(2, 1) = c1.z; r(2, 2) = c2.z;
    return r;
  }

  Vec3 Col(int c) const { return {(*this)(0, c), (*this)(1, c), (*this)(2, c)}; }

  Mat3 Transpose() const {
    Mat3 t;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        t(r, c) = (*this)(c, r);
      }
    }
    return t;
  }

  Vec3 operator*(const Vec3& v) const {
    return {
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[3] * v.x + m[4] * v.y + m[5] * v.z,
        m[6] * v.x + m[7] * v.y + m[8] * v.z,
    };
  }

  Mat3 operator*(const Mat3& o) const {
    Mat3 r = Zero();
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        double s = 0.0;
        for (int k = 0; k < 3; ++k) s += (*this)(i, k) * o(k, j);
        r(i, j) = s;
      }
    }
    return r;
  }

  Mat3 operator-(const Mat3& o) const {
    Mat3 r;
    for (int i = 0; i < 9; ++i) r.m[i] = m[i] - o.m[i];
    return r;
  }

  // Vee map: extracts 3-vector from skew-symmetric matrix
  static Vec3 Vee(const Mat3& S) { return {S(2, 1), S(0, 2), S(1, 0)}; }
};

struct Quat {
  // Hamilton convention (w, x, y, z), body-to-world rotation R_wb
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};

  constexpr Quat() = default;
  constexpr Quat(double w_, double x_, double y_, double z_)
      : w(w_), x(x_), y(y_), z(z_) {}

  void Normalize() {
    const double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n > 1e-12) {
      w /= n;
      x /= n;
      y /= n;
      z /= n;
    } else {
      w = 1.0;
      x = y = z = 0.0;
    }
  }

  Quat Normalized() const {
    Quat q = *this;
    q.Normalize();
    return q;
  }

  Quat Conjugate() const { return {w, -x, -y, -z}; }

  Quat operator*(const Quat& q) const {
    return {
        w * q.w - x * q.x - y * q.y - z * q.z,
        w * q.x + x * q.w + y * q.z - z * q.y,
        w * q.y - x * q.z + y * q.w + z * q.x,
        w * q.z + x * q.y - y * q.x + z * q.w,
    };
  }

  Mat3 ToRotationMatrix() const {
    const Quat q = Normalized();
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    Mat3 R;
    R(0, 0) = 1.0 - 2.0 * (yy + zz);
    R(0, 1) = 2.0 * (xy - wz);
    R(0, 2) = 2.0 * (xz + wy);
    R(1, 0) = 2.0 * (xy + wz);
    R(1, 1) = 1.0 - 2.0 * (xx + zz);
    R(1, 2) = 2.0 * (yz - wx);
    R(2, 0) = 2.0 * (xz - wy);
    R(2, 1) = 2.0 * (yz + wx);
    R(2, 2) = 1.0 - 2.0 * (xx + yy);
    return R;
  }

  Vec3 Rotate(const Vec3& v) const { return ToRotationMatrix() * v; }

  static Quat FromRotationMatrix(const Mat3& R) {
    Quat q;
    const double tr = R(0, 0) + R(1, 1) + R(2, 2);
    if (tr > 0.0) {
      const double s = std::sqrt(tr + 1.0) * 2.0;
      q.w = 0.25 * s;
      q.x = (R(2, 1) - R(1, 2)) / s;
      q.y = (R(0, 2) - R(2, 0)) / s;
      q.z = (R(1, 0) - R(0, 1)) / s;
    } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
      const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
      q.w = (R(2, 1) - R(1, 2)) / s;
      q.x = 0.25 * s;
      q.y = (R(0, 1) + R(1, 0)) / s;
      q.z = (R(0, 2) + R(2, 0)) / s;
    } else if (R(1, 1) > R(2, 2)) {
      const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
      q.w = (R(0, 2) - R(2, 0)) / s;
      q.x = (R(0, 1) + R(1, 0)) / s;
      q.y = 0.25 * s;
      q.z = (R(1, 2) + R(2, 1)) / s;
    } else {
      const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
      q.w = (R(1, 0) - R(0, 1)) / s;
      q.x = (R(0, 2) + R(2, 0)) / s;
      q.y = (R(1, 2) + R(2, 1)) / s;
      q.z = 0.25 * s;
    }
    q.Normalize();
    return q;
  }

  // ZYX Euler angles: roll, pitch, yaw (radians)
  Vec3 ToEulerZYX() const {
    const Mat3 R = ToRotationMatrix();
    const double pitch = std::asin(Clamp(-R(2, 0), -1.0, 1.0));
    const double roll = std::atan2(R(2, 1), R(2, 2));
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    return {roll, pitch, yaw};
  }

  static Quat FromEulerZYX(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    return Quat{
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    }.Normalized();
  }
};

}  // namespace uav_pc
