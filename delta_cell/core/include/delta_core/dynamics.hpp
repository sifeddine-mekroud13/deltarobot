// Rigid-body inverse dynamics and per-move acceleration sizing (Technical Sheet 6, 7.1, 7.2).
//
// Inverse dynamics by virtual work, as analysis/dynamics.py exact(), with the bodies of the CAD:
//   - upper arm: rigid body turning about its hinge (inertia about the axis, first moment for gravity);
//   - each lower rod: a uniform slender bar (consistent mass terms m/3, m/6) plus a point mass at each
//     end, which together match the rod's mass, centre and transverse inertia (rod spin neglected);
//   - platform + payload: a translating point mass.
// Motor torque, with the conventions of the MJCF actuator (gear = ratio x belt efficiency, rotor and
// 20T pulley as hinge armature):
//   tau_m = (tau_load + J_armature thdd + c thd + tau_f sgn(thd)) / gear,   w_m = ratio thd
// Drive limit (7.2): |tau_m| <= margin x T_po(w_m), T_po from V^2 = (I R + Ke w)^2 + (I p w L)^2.
// size_move() lowers a move's a_max until that holds at every sample of the move.
#pragma once
#include <cmath>

#include "kinematics.hpp"
#include "trajectory.hpp"
#include "vec3.hpp"

namespace delta {

template <typename T>
struct MassModel {
  T m_platform{0};     // platform body incl. cup, sensor, balls (kg)
  T m_rod_bar{0};      // uniform part of ONE rod (kg); two rods per arm
  T m_rod_end{0};      // point mass at EACH end of one rod (kg)
  T I_arm{0};          // upper arm about its hinge axis (kg m^2)
  T arm_mx{0};         // first moment of the arm: m * (com along the arm), m * (com along the arm's z)
  T arm_mz{0};         //   in the arm frame (x to the elbow, z up at theta = 0), kg m
  T J_armature{0};     // rotor + motor pulley reflected to the joint (kg m^2)
  T gear{1};           // tau_joint = gear * tau_motor (ratio x efficiency)
  T ratio{1};          // motor turns per arm turn
  T damping{0};        // viscous, joint side (Nm s/rad)
  T friction{0};       // Coulomb, joint side (Nm)
  T g{T(9.81)};
};

template <typename T>
struct DriveLimit {
  T kt{0}, i_peak{0}, R{0}, L{0}, vbus{0};
  int pole_pairs{50};
  T margin{T(0.5)};
  // Pull-out torque (Nm) at motor speed w (rad/s), analysis/stepper_budget.py pullout().
  T pullout(T w) const {
    w = std::fabs(w);
    const T we = T(pole_pairs) * w, E = kt * w;
    const T a = R * R + (we * L) * (we * L);
    T disc = (R * E) * (R * E) - a * (E * E - vbus * vbus);
    if (disc < 0) disc = 0;
    T i = (-R * E + std::sqrt(disc)) / a;
    if (i < 0) i = 0;
    if (i > i_peak) i = i_peak;
    return kt * i;
  }
};

// Joint-side load torque (Nm, positive drives theta positive = arm down) for a platform state.
template <typename T>
bool inverse_dynamics(const Kinematics<T>& k, const MassModel<T>& m, T payload, const Vec3<T>& x,
                      const Vec3<T>& xd, const Vec3<T>& xdd, T th[3], T thd[3], T thdd[3], T tau[3]) {
  if (!k.ik_rates(x, xd, xdd, th, thd, thdd)) return false;
  const Vec3<T> gv{0, 0, -m.g};
  Vec3<T> fP = (xdd - gv) * (m.m_platform + payload);
  const T mb = T(2) * m.m_rod_bar, me = T(2) * m.m_rod_end;   // two rods per arm
  T tE[3];
  for (int i = 0; i < 3; ++i) {
    const Vec3<T> dE = k.d_elbow(i, th[i]);
    const Vec3<T> Edd = dE * thdd[i] + k.dd_elbow(i, th[i]) * (thd[i] * thd[i]);
    const Vec3<T> fE = (Edd / T(3) + xdd / T(6) - gv / T(2)) * mb + (Edd - gv) * me;
    fP = fP + (Edd / T(6) + xdd / T(3) - gv / T(2)) * mb + (xdd - gv) * me;
    // arm about its hinge: inertia + gravity of its centre (z_com = -mx sin th + mz cos th)
    const T grav = -m.g * (m.arm_mx * std::cos(th[i]) + m.arm_mz * std::sin(th[i]));
    tE[i] = fE.dot(dE) + m.I_arm * thdd[i] + grav;
  }
  Mat3<T> J;
  if (!k.jacobian(x, th, J)) return false;
  for (int i = 0; i < 3; ++i) tau[i] = tE[i] + J.m[0][i] * fP.x + J.m[1][i] * fP.y + J.m[2][i] * fP.z;
  return true;
}

// Motor torque and speed at the motor shafts.
template <typename T>
bool motor_torque(const Kinematics<T>& k, const MassModel<T>& m, T payload, const Vec3<T>& x, const Vec3<T>& xd,
                  const Vec3<T>& xdd, T tau_m[3], T w_m[3]) {
  T th[3], thd[3], thdd[3], tau[3];
  if (!inverse_dynamics(k, m, payload, x, xd, xdd, th, thd, thdd, tau)) return false;
  for (int i = 0; i < 3; ++i) {
    const T s = thd[i] > T(1e-9) ? T(1) : (thd[i] < T(-1e-9) ? T(-1) : T(0));
    tau_m[i] = (tau[i] + m.J_armature * thdd[i] + m.damping * thd[i] + m.friction * s) / m.gear;
    w_m[i] = m.ratio * thd[i];
  }
  return true;
}

// Largest |tau_m| / (margin x T_po(w_m)) over n samples of a move (> 1 = over the limit).
template <typename T>
T drive_use(const GateMove<T>& g, const Kinematics<T>& k, const MassModel<T>& m, const DriveLimit<T>& d, T payload,
            int n = 101) {
  T worst = 0;
  for (int j = 0; j < n; ++j) {
    const auto s = g.eval(g.duration() * T(j) / T(n - 1));
    T tm[3], wm[3];
    if (!motor_torque(k, m, payload, s.p, s.v, s.a, tm, wm)) return T(1e9);
    for (int i = 0; i < 3; ++i) {
      const T u = std::fabs(tm[i]) / (d.margin * d.pullout(wm[i]));
      if (u > worst) worst = u;
    }
  }
  return worst;
}

// GateMove::plan with the acceleration lowered (bisection) until the drive limit holds on the whole
// move. a_used returns the acceleration kept (= a_max when the move already fits).
template <typename T>
GateMove<T> size_move(const Vec3<T>& p0, const Vec3<T>& target, T lift, T a_max, const Vec3<T>& v_start,
                      const Vec3<T>& v_end, const Kinematics<T>& k, const MassModel<T>& m, const DriveLimit<T>& d,
                      T payload, T& a_used, T a_min = T(5), int iters = 20) {
  GateMove<T> g = GateMove<T>::plan(p0, target, lift, a_max, v_start, v_end);
  a_used = a_max;
  if (drive_use(g, k, m, d, payload) <= T(1)) return g;
  T lo = a_min, hi = a_max;
  GateMove<T> best = GateMove<T>::plan(p0, target, lift, lo, v_start, v_end);
  for (int it = 0; it < iters; ++it) {
    const T mid = (lo + hi) / T(2);
    const GateMove<T> c = GateMove<T>::plan(p0, target, lift, mid, v_start, v_end);
    if (drive_use(c, k, m, d, payload) <= T(1)) {
      lo = mid;
      best = c;
    } else {
      hi = mid;
    }
  }
  a_used = lo;
  return best;
}

}  // namespace delta
