// Minimal 3-vector and 3x3 helpers. No heap, no exceptions: the same code builds for the
// STM32 firmware (T = float) and the PC (T = double).
#pragma once
#include <cmath>

namespace delta {

template <typename T>
struct Vec3 {
  T x{0}, y{0}, z{0};
  constexpr Vec3() = default;
  constexpr Vec3(T x_, T y_, T z_) : x(x_), y(y_), z(z_) {}
  constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  constexpr Vec3 operator*(T s) const { return {x * s, y * s, z * s}; }
  constexpr Vec3 operator/(T s) const { return {x / s, y / s, z / s}; }
  constexpr T dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  constexpr Vec3 cross(const Vec3& o) const {
    return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
  }
  T norm() const { return std::sqrt(dot(*this)); }
};

// Row-major 3x3 matrix.
template <typename T>
struct Mat3 {
  T m[3][3]{};
  T det() const {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  }
  // Solves M v = b by Cramer's rule. Returns false if M is (near) singular.
  bool solve(const Vec3<T>& b, Vec3<T>& v) const {
    const T d = det();
    if (std::fabs(d) < T(1e-12)) return false;
    Mat3 a = *this, c = *this, e = *this;
    for (int r = 0; r < 3; ++r) {
      const T br = r == 0 ? b.x : (r == 1 ? b.y : b.z);
      a.m[r][0] = br;
      c.m[r][1] = br;
      e.m[r][2] = br;
    }
    v = {a.det() / d, c.det() / d, e.det() / d};
    return true;
  }
};

}  // namespace delta
