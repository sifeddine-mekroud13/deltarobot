// Delta robot kinematics, Section 3 of the technical sheet.
// Frame: origin at the robot centre in the joint plane, z up, x along the belt flow.
// theta_i > 0 rotates upper arm i downward. Elbow-out branch.
// Mirrors analysis/kinematics.py exactly; core/tests checks both agree.
#pragma once
#include <cmath>

#include "vec3.hpp"

namespace delta {

template <typename T>
struct Geometry {
  T R, r, L1, L2;
  T phi[3];  // arm azimuths, rad
};

template <typename T>
class Kinematics {
 public:
  explicit Kinematics(const Geometry<T>& g) : g_(g) {
    for (int i = 0; i < 3; ++i) {
      c_[i] = std::cos(g.phi[i]);
      s_[i] = std::sin(g.phi[i]);
    }
  }

  const Geometry<T>& geometry() const { return g_; }

  // Radial unit vector u_i and axis direction t_i of arm i.
  Vec3<T> u(int i) const { return {c_[i], s_[i], T(0)}; }
  Vec3<T> t(int i) const { return {-s_[i], c_[i], T(0)}; }

  Vec3<T> elbow(int i, T th) const {
    return u(i) * (g_.R + g_.L1 * std::cos(th)) + Vec3<T>{0, 0, -g_.L1 * std::sin(th)};
  }
  Vec3<T> d_elbow(int i, T th) const {
    return u(i) * (-g_.L1 * std::sin(th)) + Vec3<T>{0, 0, -g_.L1 * std::cos(th)};
  }
  Vec3<T> dd_elbow(int i, T th) const {
    return u(i) * (-g_.L1 * std::cos(th)) + Vec3<T>{0, 0, g_.L1 * std::sin(th)};
  }
  Vec3<T> platform_joint(int i, const Vec3<T>& x) const { return x + u(i) * g_.r; }

  // Inverse kinematics. Returns false if the point is unreachable.
  bool ik(const Vec3<T>& x, T th[3]) const {
    for (int i = 0; i < 3; ++i) {
      // world -> arm-local coordinates (rotate by -phi_i)
      const T px = c_[i] * x.x + s_[i] * x.y;
      const T py = -s_[i] * x.x + c_[i] * x.y;
      const T pz = x.z;
      const T uu = g_.R - g_.r - px;
      const T A = T(2) * uu * g_.L1;
      const T B = T(2) * pz * g_.L1;
      const T C = g_.L2 * g_.L2 - g_.L1 * g_.L1 - uu * uu - py * py - pz * pz;
      const T rho = std::hypot(A, B);
      if (rho <= T(0)) return false;
      const T c = C / rho;
      if (c < T(-1) || c > T(1)) return false;
      T a = std::atan2(B, A) + std::acos(c);
      const T pi = T(3.14159265358979323846);
      a = std::fmod(a + pi, T(2) * pi);
      if (a < 0) a += T(2) * pi;
      th[i] = a - pi;
    }
    return true;
  }

  // Forward kinematics: intersection of three spheres, lower solution.
  bool fk(const T th[3], Vec3<T>& x) const {
    Vec3<T> p[3];
    for (int i = 0; i < 3; ++i) p[i] = elbow(i, th[i]) - u(i) * g_.r;
    const Vec3<T> d12 = p[1] - p[0];
    const T d = d12.norm();
    if (d <= T(0)) return false;
    const Vec3<T> ex = d12 / d;
    const T ii = ex.dot(p[2] - p[0]);
    Vec3<T> ey = p[2] - p[0] - ex * ii;
    const T j = ey.norm();
    if (j <= T(0)) return false;
    ey = ey / j;
    const Vec3<T> ez = ex.cross(ey);
    const T xx = d / T(2);
    const T yy = (ii * ii + j * j) / (T(2) * j) - ii * xx / j;
    const T zz2 = g_.L2 * g_.L2 - xx * xx - yy * yy;
    if (zz2 < T(0)) return false;
    const T zz = std::sqrt(zz2);
    const Vec3<T> base = p[0] + ex * xx + ey * yy;
    const Vec3<T> a = base + ez * zz, b = base - ez * zz;
    x = a.z < b.z ? a : b;
    return true;
  }

  // Joint rates from Cartesian velocity and acceleration (exact, from the closure constraint).
  bool ik_rates(const Vec3<T>& x, const Vec3<T>& xd, const Vec3<T>& xdd, T th[3], T thd[3],
                T thdd[3]) const {
    if (!ik(x, th)) return false;
    for (int i = 0; i < 3; ++i) {
      const Vec3<T> E = elbow(i, th[i]), dE = d_elbow(i, th[i]), ddE = dd_elbow(i, th[i]);
      const Vec3<T> s = platform_joint(i, x) - E;
      const T b = s.dot(dE);
      if (std::fabs(b) < T(1e-12)) return false;
      thd[i] = s.dot(xd) / b;
      const Vec3<T> v = xd - dE * thd[i];
      thdd[i] = (s.dot(xdd) + v.dot(v) - s.dot(ddE) * thd[i] * thd[i]) / b;
    }
    return true;
  }

  // Jacobian J (xdot = J thdot), column k = platform velocity for unit thdot_k.
  bool jacobian(const Vec3<T>& x, const T th[3], Mat3<T>& J) const {
    Mat3<T> S;
    T b[3];
    for (int i = 0; i < 3; ++i) {
      const Vec3<T> s = platform_joint(i, x) - elbow(i, th[i]);
      S.m[i][0] = s.x;
      S.m[i][1] = s.y;
      S.m[i][2] = s.z;
      b[i] = s.dot(d_elbow(i, th[i]));
    }
    for (int k = 0; k < 3; ++k) {
      Vec3<T> rhs{k == 0 ? b[0] : T(0), k == 1 ? b[1] : T(0), k == 2 ? b[2] : T(0)}, col;
      if (!S.solve(rhs, col)) return false;
      J.m[0][k] = col.x;
      J.m[1][k] = col.y;
      J.m[2][k] = col.z;
    }
    return true;
  }

 private:
  Geometry<T> g_;
  T c_[3]{}, s_[3]{};
};

}  // namespace delta
