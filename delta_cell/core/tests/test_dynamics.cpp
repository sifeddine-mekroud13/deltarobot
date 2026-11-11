// Unit tests for delta_core/dynamics.hpp (MuJoCo comparison: sim/tools/validate_dynamics.py).
#include <cmath>
#include <cstdio>

#include "delta_core/dynamics.hpp"

using namespace delta;

static int failures = 0;
#define CHECK(c, what)                \
  do {                                \
    if (!(c)) {                       \
      std::printf("FAIL %s\n", what); \
      ++failures;                     \
    }                                 \
  } while (0)

static const double PI = 3.14159265358979323846, D2R = PI / 180.0;

// Values of the CAD model (sim/delta_sim_py/dynamics.py builds them from the MJCF).
static MassModel<double> mass() {
  MassModel<double> m;
  m.m_platform = 0.0501;
  m.m_rod_bar = 0.00744;
  m.m_rod_end = 0.00147;
  m.I_arm = 4.415e-4;
  m.arm_mx = 0.00287;
  m.J_armature = 3.085e-4;
  m.gear = 5.7;
  m.ratio = 6.0;
  return m;
}

static DriveLimit<double> drive() {
  DriveLimit<double> d;
  d.kt = 0.59 / (std::sqrt(2.0) * 2.0);
  d.i_peak = 1.5 * std::sqrt(2.0);
  d.R = 1.6;
  d.L = 0.003;
  d.vbus = 24.0;
  d.margin = 0.5;
  return d;
}

int main() {
  Kinematics<double> k(Geometry<double>{0.110, 0.030, 0.170, 0.260, {0.0, 120 * D2R, 240 * D2R}});
  auto m = mass();
  // 1. at rest in the centre, gravity loads the three arms equally, pushing up (negative)
  double th[3], thd[3], thdd[3], tau[3];
  inverse_dynamics(k, m, 0.0, Vec3<double>{0, 0, -0.24}, {}, {}, th, thd, thdd, tau);
  CHECK(std::fabs(tau[0] - tau[1]) < 1e-12 && std::fabs(tau[1] - tau[2]) < 1e-12, "symmetric hold");
  CHECK(tau[0] < 0, "hold torque pushes up");
  // 2. power balance: sum tau thd = d(T + V)/dt along a move (frictionless, rigid)
  m.J_armature = 0;
  const auto g = GateMove<double>::plan({0.08, -0.0865, -0.24}, {-0.075, 0.0865, -0.24}, 0.025, 40.0);
  auto energy = [&](double t) {
    const auto s = g.eval(t);
    double a[3], ad[3], add[3];
    k.ik_rates(s.p, s.v, s.a, a, ad, add);
    const double mp = m.m_platform + 6 * m.m_rod_end, mb = 2 * m.m_rod_bar;
    double T = 0.5 * mp * s.v.dot(s.v), V = mp * 9.81 * s.p.z;
    for (int i = 0; i < 3; ++i) {
      const Vec3<double> E = k.elbow(i, a[i]), vE = k.d_elbow(i, a[i]) * ad[i];
      T += 0.5 * m.I_arm * ad[i] * ad[i] + mb / 6 * (vE.dot(vE) + vE.dot(s.v) + s.v.dot(s.v)) + m.m_rod_end * vE.dot(vE);
      V += 9.81 * (mb * (E.z + s.p.z) / 2 + 2 * m.m_rod_end * E.z - m.arm_mx * std::sin(a[i]));
    }
    return T + V;
  };
  double worst = 0, peak = 0;
  for (int j = 5; j < 195; ++j) {
    const double t = g.duration() * j / 200.0, h = 1e-6;
    const auto s = g.eval(t);
    inverse_dynamics(k, m, 0.0, s.p, s.v, s.a, th, thd, thdd, tau);
    const double P = tau[0] * thd[0] + tau[1] * thd[1] + tau[2] * thd[2];
    const double dE = (energy(t + h) - energy(t - h)) / (2 * h);
    worst = std::fmax(worst, std::fabs(P - dE));
    peak = std::fmax(peak, std::fabs(P));
  }
  CHECK(worst / peak < 2e-3, "power balance within 0.2 % (Technical Sheet 6)");
  // 3. size_move keeps the drive within its margin and slows only what it must
  m = mass();
  m.damping = 1e-3 * 36;
  const auto d = drive();
  double a_used;
  const Vec3<double> vb{0.0267, 0, 0}, zero{};
  const auto sized = size_move<double>({0.08, -0.0865, -0.24}, {-0.075, 0.0865, -0.24}, 0.025, 40.0, vb, zero, k, m, d,
                                       0.02, a_used);
  CHECK(drive_use(sized, k, m, d, 0.02) <= 1.0 + 1e-9, "sized move within the pull-out margin");
  CHECK(a_used < 40.0 && a_used > 20.0, "long move slowed a little");
  CHECK(drive_use(sized, k, m, d, 0.02) > 0.99, "and no more than needed");
  const auto short_move = size_move<double>({0.0, -0.0385, -0.24}, {0.025, 0.0865, -0.24}, 0.025, 40.0, zero, zero, k,
                                            m, d, 0.0, a_used);
  CHECK(a_used == 40.0 && short_move.duration() > 0, "short move kept at a_max");
  if (failures == 0) std::printf("all dynamics tests passed\n");
  return failures == 0 ? 0 : 1;
}
