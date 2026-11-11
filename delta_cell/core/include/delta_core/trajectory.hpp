// Motion profile, Section 4 of the technical sheet.
// Gate move: horizontal transfer from p0 to p1 with a vertical lift H, both on the
// 7th-order rest-to-rest polynomial s(tau) = 35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7.
// The lift rises over the first half and falls over the second half.
// Conveyor tracking, two forms:
//  - constant (original): v_track is added over the whole move, which starts and ends at v_track.
//  - blended (added in delta_cell M1): the added velocity goes from v_start to v_end as
//    v_start + (v_end - v_start) s(tau), i.e. position term v_start (t - T S) + v_end T S with
//    S = integral of s. A move from a bin at rest to a cap at belt speed (or back) then has no
//    velocity step, and the blend adds no acceleration or jerk at either end. blend(v, v) is
//    exactly the constant form, so the original behaviour and tests are unchanged.
// GateMove::plan() aims a move at a target including the tracking offset and picks the shortest
// duration whose peak acceleration (gate + blend) stays within a_max.
// Mirrors analysis/trajectory.py (gate, duration_for_accel) for the untracked move.
#pragma once
#include <cmath>

#include "vec3.hpp"

namespace delta {

// s, s', s'' of the 7th-order polynomial on tau in [0, 1] (clamped).
template <typename T>
inline void septic(T tau, T& s, T& sd, T& sdd) {
  if (tau <= T(0)) { s = 0; sd = 0; sdd = 0; return; }
  if (tau >= T(1)) { s = 1; sd = 0; sdd = 0; return; }
  const T t2 = tau * tau, t3 = t2 * tau, t4 = t3 * tau, t5 = t4 * tau, t6 = t5 * tau, t7 = t6 * tau;
  s = T(35) * t4 - T(84) * t5 + T(70) * t6 - T(20) * t7;
  sd = T(140) * t3 - T(420) * t4 + T(420) * t5 - T(140) * t6;
  sdd = T(420) * t2 - T(1680) * t3 + T(2100) * t4 - T(840) * t5;
}

template <typename T>
struct Sample {
  Vec3<T> p, v, a;
};

// Integral of s over [0, tau] (clamped); S(1) = 1/2.
template <typename T>
inline T septic_integral(T tau) {
  if (tau <= T(0)) return T(0);
  if (tau >= T(1)) return T(0.5);
  const T t5 = tau * tau * tau * tau * tau;
  return t5 * (T(7) - T(14) * tau + T(10) * tau * tau - T(2.5) * tau * tau * tau);
}

template <typename T>
class GateMove {
 public:
  GateMove() = default;
  // Constant tracking: v_track is added over the whole move (start and end at v_track).
  GateMove(const Vec3<T>& p0, const Vec3<T>& p1, T lift, T duration,
           const Vec3<T>& v_track = Vec3<T>{})
      : p0_(p0), p1_(p1), H_(lift), T_(duration), v0_(v_track), v1_(v_track) {}
  // Blended tracking: the added velocity goes from v_start to v_end along s(tau), so a move from
  // rest to a moving cap (or from a tracked pick to a fixed bin) has no velocity step and adds no
  // acceleration or jerk at its ends. The end point is p1 + (v_start + v_end) T / 2.
  GateMove(const Vec3<T>& p0, const Vec3<T>& p1, T lift, T duration, const Vec3<T>& v_start,
           const Vec3<T>& v_end)
      : p0_(p0), p1_(p1), H_(lift), T_(duration), v0_(v_start), v1_(v_end) {}

  T duration() const { return T_; }
  const Vec3<T>& p0() const { return p0_; }
  const Vec3<T>& p1() const { return p1_; }
  T lift() const { return H_; }
  const Vec3<T>& v_start() const { return v0_; }
  const Vec3<T>& v_end() const { return v1_; }
  // Position where the move ends (t = T), including the tracking offset.
  Vec3<T> end_point() const { return eval(T_).p; }

  // Position, velocity and acceleration at time t since the move started.
  Sample<T> eval(T t) const {
    Sample<T> out;
    T s, sd, sdd;
    septic(t / T_, s, sd, sdd);
    const Vec3<T> D = p1_ - p0_;
    out.p = p0_ + D * s;
    out.v = D * (sd / T_);
    out.a = D * (sdd / (T_ * T_));
    const T h = T_ / T(2);
    T z, zd, zdd;
    if (t <= h) {
      septic(t / h, z, zd, zdd);
      zd /= h;
      zdd /= h * h;
    } else {
      septic((T_ - t) / h, z, zd, zdd);
      zd = -zd / h;
      zdd /= h * h;
    }
    out.p.z += H_ * z;
    out.v.z += H_ * zd;
    out.a.z += H_ * zdd;
    // Tracking term: v0 (t - T S(tau)) + v1 T S(tau); velocity v0 + (v1 - v0) s(tau).
    const T tc = t < 0 ? T(0) : (t > T_ ? T_ : t);
    const T S = septic_integral(tc / T_);
    out.p = out.p + v0_ * (tc - T_ * S) + v1_ * (T_ * S);
    if (t >= 0 && t <= T_) {
      out.v = out.v + v0_ + (v1_ - v0_) * s;
      out.a = out.a + (v1_ - v0_) * (sd / T_);
    }
    return out;
  }

  // Peak Cartesian acceleration magnitude over n samples of the move (tracking included).
  T peak_accel(int n = 2001) const {
    T peak = 0;
    for (int k = 0; k < n; ++k) {
      const T a = eval(T_ * T(k) / T(n - 1)).a.norm();
      if (a > peak) peak = a;
    }
    return peak;
  }

  // Move from p0 (moving at v_start) that reaches `target` at its end (moving at v_end), with
  // peak acceleration <= a_max. The blend shifts the end by (v_start + v_end) T / 2, so p1 is aimed
  // short by that much; T starts from duration_for_accel on the horizontal length and grows
  // until the sampled peak of the whole move is within a_max (the blend adds ~|dv| s'/T).
  static GateMove plan(const Vec3<T>& p0, const Vec3<T>& target, T lift, T a_max,
                       const Vec3<T>& v_start = Vec3<T>{}, const Vec3<T>& v_end = Vec3<T>{},
                       int n = 2001) {
    const Vec3<T> vs = v_start + v_end;
    auto aim = [&](T dur) { return target - vs * (dur / T(2)); };
    auto horiz = [&](const Vec3<T>& p1) { return std::hypot(p1.x - p0.x, p1.y - p0.y); };
    T dur = duration_for_accel(horiz(target), lift, a_max);
    for (int i = 0; i < 4; ++i) dur = duration_for_accel(horiz(aim(dur)), lift, a_max);
    GateMove m(p0, aim(dur), lift, dur, v_start, v_end);
    for (int i = 0; i < 20; ++i) {
      const T peak = m.peak_accel(n);
      if (peak <= a_max) break;
      dur *= std::sqrt(peak / a_max) * T(1.0001);
      m = GateMove(p0, aim(dur), lift, dur, v_start, v_end);
    }
    return m;
  }

  // Duration that makes the peak Cartesian acceleration equal a_max, for horizontal length D
  // and lift H. Sampled like analysis/trajectory.py (801 points of a unit-time move).
  static T duration_for_accel(T D, T H, T a_max, int n = 801) {
    GateMove unit(Vec3<T>{0, 0, 0}, Vec3<T>{D, 0, 0}, H, T(1));
    T peak = 0;
    for (int k = 0; k < n; ++k) {
      const T t = T(k) / T(n - 1);
      const T a = unit.eval(t).a.norm();
      if (a > peak) peak = a;
    }
    return std::sqrt(peak / a_max);
  }

 private:
  Vec3<T> p0_{}, p1_{};
  T H_{0}, T_{1};
  Vec3<T> v0_{}, v1_{};
};

// ZV input shaper (Section 4.5): two impulses that cancel a mode of frequency f, damping zeta.
template <typename T>
struct ZVShaper {
  T A1{1}, A2{0}, t2{0};
  static ZVShaper design(T f_hz, T zeta) {
    const T pi = T(3.14159265358979323846);
    const T wd_root = std::sqrt(T(1) - zeta * zeta);
    const T K = std::exp(-zeta * pi / wd_root);
    ZVShaper z;
    z.A1 = T(1) / (T(1) + K);
    z.A2 = K / (T(1) + K);
    z.t2 = T(1) / (T(2) * f_hz * wd_root);
    return z;
  }
  // Shaped reference r_s(t) = A1 r(t) + A2 r(t - t2), for any callable r(t) returning Vec3<T>.
  template <typename F>
  Vec3<T> apply(F&& r, T t) const {
    return r(t) * A1 + r(t - t2) * A2;
  }
};

}  // namespace delta
