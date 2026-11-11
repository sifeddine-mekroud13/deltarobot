// Unit tests for delta_core. No framework: each CHECK prints and counts failures.
// Run: ctest, or ./build/core/test_core
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "delta_core/kinematics.hpp"
#include "delta_core/trajectory.hpp"
#include "golden.hpp"

using namespace delta;
using G = Geometry<double>;

static int failures = 0;
#define CHECK_NEAR(a, b, tol, what)                                                     \
  do {                                                                                  \
    const double a_ = (a), b_ = (b);                                                    \
    if (std::fabs(a_ - b_) > (tol)) {                                                   \
      std::printf("FAIL %s: %.9g vs %.9g (tol %.1e)\n", what, a_, b_, double(tol));     \
      ++failures;                                                                       \
    }                                                                                   \
  } while (0)
#define CHECK(c, what)                         \
  do {                                         \
    if (!(c)) {                                \
      std::printf("FAIL %s\n", what);          \
      ++failures;                              \
    }                                          \
  } while (0)

static Kinematics<double> make() {
  const double d2r = 3.14159265358979323846 / 180.0;
  return Kinematics<double>(G{0.110, 0.030, 0.170, 0.260, {0.0, 120.0 * d2r, 240.0 * d2r}});
}

static void test_ik_matches_python() {
  auto k = make();
  for (int n = 0; n < golden::N_IK; ++n) {
    double th[3];
    Vec3<double> x{golden::IK_X[n][0], golden::IK_X[n][1], golden::IK_X[n][2]};
    CHECK(k.ik(x, th), "ik reachable");
    for (int i = 0; i < 3; ++i) CHECK_NEAR(th[i], golden::IK_TH[n][i], 1e-9, "ik vs python");
  }
}

static void test_fk_roundtrip() {
  auto k = make();
  for (int n = 0; n < golden::N_IK; ++n) {
    double th[3];
    Vec3<double> x{golden::IK_X[n][0], golden::IK_X[n][1], golden::IK_X[n][2]}, y;
    k.ik(x, th);
    CHECK(k.fk(th, y), "fk solvable");
    CHECK_NEAR((y - x).norm(), 0.0, 1e-9, "fk(ik(x)) == x");
  }
}

static void test_jacobian_matches_python_and_fd() {
  auto k = make();
  Vec3<double> x{golden::J_X[0], golden::J_X[1], golden::J_X[2]};
  double th[3];
  k.ik(x, th);
  Mat3<double> J;
  CHECK(k.jacobian(x, th, J), "jacobian");
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) CHECK_NEAR(J.m[r][c], golden::J[r][c], 1e-9, "jacobian vs python");
  // finite difference through fk
  const double h = 1e-7;
  for (int c = 0; c < 3; ++c) {
    double tp[3] = {th[0], th[1], th[2]}, tm[3] = {th[0], th[1], th[2]};
    tp[c] += h;
    tm[c] -= h;
    Vec3<double> xp, xm;
    k.fk(tp, xp);
    k.fk(tm, xm);
    const Vec3<double> col = (xp - xm) / (2 * h);
    CHECK_NEAR(col.x, J.m[0][c], 1e-6, "jacobian fd x");
    CHECK_NEAR(col.y, J.m[1][c], 1e-6, "jacobian fd y");
    CHECK_NEAR(col.z, J.m[2][c], 1e-6, "jacobian fd z");
  }
}

static void test_ik_rates_consistent() {
  auto k = make();
  Vec3<double> x{0.03, 0.02, -0.21}, xd{0.4, -0.2, 0.1}, xdd{5.0, 3.0, -2.0};
  double th[3], thd[3], thdd[3];
  CHECK(k.ik_rates(x, xd, xdd, th, thd, thdd), "ik_rates");
  // velocity: J thd == xd
  Mat3<double> J;
  k.jacobian(x, th, J);
  const Vec3<double> v{J.m[0][0] * thd[0] + J.m[0][1] * thd[1] + J.m[0][2] * thd[2],
                       J.m[1][0] * thd[0] + J.m[1][1] * thd[1] + J.m[1][2] * thd[2],
                       J.m[2][0] * thd[0] + J.m[2][1] * thd[1] + J.m[2][2] * thd[2]};
  CHECK_NEAR((v - xd).norm(), 0.0, 1e-9, "J thd == xd");
  // acceleration: finite difference of thd along x + xd t + xdd t^2/2
  const double h = 1e-6;
  double a[3], ad[3], add_[3], b[3], bd[3], bdd[3];
  k.ik_rates(x + xd * h + xdd * (h * h / 2), xd + xdd * h, xdd, a, ad, add_);
  k.ik_rates(x - xd * h + xdd * (h * h / 2), xd - xdd * h, xdd, b, bd, bdd);
  for (int i = 0; i < 3; ++i) CHECK_NEAR((ad[i] - bd[i]) / (2 * h), thdd[i], 1e-4, "thdd fd");
}

static void test_gate_matches_python() {
  const double T = GateMove<double>::duration_for_accel(0.15, 0.025, 40.0);
  CHECK_NEAR(T, golden::T_150_25_40, 1e-9, "duration_for_accel");
  GateMove<double> m({0, 0, 0}, {0.15, 0, 0}, 0.025, T);
  const auto s = m.eval(golden::GATE_T);
  CHECK_NEAR(s.p.x, golden::GATE_P[0], 1e-9, "gate p.x");
  CHECK_NEAR(s.p.z, golden::GATE_P[2], 1e-9, "gate p.z");
  CHECK_NEAR(s.v.x, golden::GATE_V[0], 1e-7, "gate v.x");
  CHECK_NEAR(s.v.z, golden::GATE_V[2], 1e-7, "gate v.z");
  CHECK_NEAR(s.a.x, golden::GATE_A[0], 1e-5, "gate a.x");
  CHECK_NEAR(s.a.z, golden::GATE_A[2], 1e-5, "gate a.z");
  const auto e = m.eval(T);
  CHECK_NEAR(e.p.x, 0.15, 1e-12, "gate ends at p1");
  CHECK_NEAR(e.p.z, 0.0, 1e-12, "gate ends on the plane");
  CHECK_NEAR(e.v.norm(), 0.0, 1e-12, "gate ends at rest");
}

static void test_tracking_velocity() {
  GateMove<double> m({0, 0, 0}, {0.1, 0, 0}, 0.025, 0.2, {0.0267, 0, 0});
  CHECK_NEAR(m.eval(0.2).v.x, 0.0267, 1e-12, "tracking keeps belt speed at the end");
  CHECK_NEAR(m.eval(0.2).p.x, 0.1 + 0.0267 * 0.2, 1e-12, "tracking offsets the end point");
}

static void test_blended_tracking() {
  const Vec3<double> vb{0.0267, 0, 0}, zero{0, 0, 0};
  const double T = 0.18;
  GateMove<double> in({0.075, 0.0865, -0.24}, {0, -0.0385, -0.24}, 0.025, T, zero, vb);
  CHECK_NEAR(in.eval(0).v.norm(), 0.0, 1e-12, "blend starts at rest");
  CHECK_NEAR(in.eval(0).a.norm(), 0.0, 1e-12, "blend starts with zero acceleration");
  CHECK_NEAR(in.eval(T).v.x, 0.0267, 1e-12, "blend ends at belt speed");
  CHECK_NEAR(in.eval(T).a.norm(), 0.0, 1e-12, "blend ends with zero acceleration");
  CHECK_NEAR(in.end_point().x, 0.0267 * T / 2, 1e-12, "blend end offset is v T / 2");
  // velocity and acceleration are the derivatives of position (finite differences)
  const double h = 1e-6;
  for (double t : {0.03, 0.09, 0.15}) {
    const auto a = in.eval(t), p = in.eval(t + h), m = in.eval(t - h);
    CHECK_NEAR((p.p.x - m.p.x) / (2 * h), a.v.x, 1e-6, "blend v = dp/dt");
    CHECK_NEAR((p.v.x - m.v.x) / (2 * h), a.a.x, 1e-4, "blend a = dv/dt");
  }
  // the constant-tracking constructor is the special case v_start = v_end
  GateMove<double> c({0, 0, 0}, {0.1, 0, 0}, 0.025, 0.2, vb), b({0, 0, 0}, {0.1, 0, 0}, 0.025, 0.2, vb, vb);
  for (double t : {0.0, 0.05, 0.1, 0.2})
    CHECK_NEAR((c.eval(t).p - b.eval(t).p).norm(), 0.0, 1e-15, "blend(v, v) == constant tracking");
}

// One pick-and-place cycle chained the way the MCU runs it: tracked pick dwell, transfer to a bin
// (belt speed -> rest), place dwell, return to the next cap (rest -> belt speed).
template <typename T>
struct Cycle {
  GateMove<T> seg[4];
};
template <typename T>
static Cycle<T> make_cycle(T a_max) {
  const Vec3<T> vb{T(0.0267), 0, 0}, zero{0, 0, 0};
  const Vec3<T> pick{T(0.08), T(-0.0865), T(-0.24)}, bin{T(-0.075), T(0.0865), T(-0.24)};
  const T dwell = T(0.04), lift = T(0.025);
  Cycle<T> c;
  c.seg[0] = GateMove<T>(pick, pick, 0, dwell, vb);
  c.seg[1] = GateMove<T>::plan(c.seg[0].end_point(), bin, lift, a_max, vb, zero);
  c.seg[2] = GateMove<T>(bin, bin, 0, dwell);
  c.seg[3] = GateMove<T>::plan(bin, pick, lift, a_max, zero, vb);
  return c;
}

static void test_blend_continuity_and_peak() {
  for (double a_max : {20.0, 40.0, 60.0}) {
    const auto c = make_cycle<double>(a_max);
    for (int i = 0; i < 4; ++i) {
      const auto& m = c.seg[i];
      const auto& n = c.seg[(i + 1) % 4];
      const auto e = m.eval(m.duration()), b = n.eval(0);
      CHECK_NEAR((e.p - b.p).norm(), 0.0, 1e-12, "position continuous at the join");
      CHECK_NEAR((e.v - b.v).norm(), 0.0, 1e-12, "velocity continuous at the join");
      CHECK_NEAR((e.a - b.a).norm(), 0.0, 1e-9, "acceleration continuous at the join");
    }
    CHECK_NEAR((c.seg[1].end_point() - Vec3<double>{-0.075, 0.0865, -0.24}).norm(), 0.0, 1e-12, "plan reaches the bin");
    CHECK_NEAR((c.seg[3].end_point() - Vec3<double>{0.08, -0.0865, -0.24}).norm(), 0.0, 1e-12, "plan reaches the cap");
    for (int i : {1, 3}) {
      // dense sampling (10x the planning grid): the peak stays within a_max
      const double peak = c.seg[i].peak_accel(20001);
      CHECK(peak <= a_max * (1 + 1e-6), "peak acceleration within a_max");
      CHECK(peak >= a_max * 0.995, "plan is not over-conservative");
      // the move is also smooth inside: a = dv/dt, v = dp/dt everywhere, including next to the ends
      const double h = 1e-6, T = c.seg[i].duration();
      for (double t : {2e-6, 0.25 * T, 0.5 * T, 0.75 * T, T - 2e-6}) {
        const auto s = c.seg[i].eval(t), p = c.seg[i].eval(t + h), q = c.seg[i].eval(t - h);
        CHECK_NEAR(((p.p - q.p) / (2 * h) - s.v).norm(), 0.0, 1e-6, "v = dp/dt");
        CHECK_NEAR(((p.v - q.v) / (2 * h) - s.a).norm(), 0.0, 1e-3, "a = dv/dt");
      }
    }
  }
  // Without tracking, plan() agrees with duration_for_accel; it is up to 0.02 % longer because it
  // checks the peak on 2001 samples where duration_for_accel uses 801 and slightly underestimates it.
  const auto m = GateMove<double>::plan({0, 0, 0}, {0.15, 0, 0}, 0.025, 40.0);
  CHECK_NEAR(m.duration() / golden::T_150_25_40, 1.0, 2e-4, "plan without tracking ~ duration_for_accel");
  CHECK(m.duration() >= golden::T_150_25_40, "plan never shorter than duration_for_accel");
}

// The MCU evaluates the same moves in float: within 10 um and 0.5 % of the double cycle.
static void test_blend_float() {
  const auto cd = make_cycle<double>(40.0);
  const auto cf = make_cycle<float>(40.0f);
  for (int i = 0; i < 4; ++i) {
    CHECK_NEAR(double(cf.seg[i].duration()), cd.seg[i].duration(), 1e-5, "float duration");
    for (int k = 0; k <= 100; ++k) {   // same fraction of each move's own duration (ends included)
      // k = 100 is evaluated at exactly duration(): T * 100 / 100 can round past the end, where a
      // move reports itself finished (in a chain the next segment takes over at that instant).
      const auto sd = cd.seg[i].eval(k == 100 ? cd.seg[i].duration() : cd.seg[i].duration() * k / 100);
      const auto sf = cf.seg[i].eval(k == 100 ? cf.seg[i].duration() : cf.seg[i].duration() * float(k) / 100.0f);
      const Vec3<double> pf{sf.p.x, sf.p.y, sf.p.z}, vf{sf.v.x, sf.v.y, sf.v.z};
      CHECK_NEAR((pf - sd.p).norm(), 0.0, 1e-5, "float position within 10 um");
      CHECK_NEAR((vf - sd.v).norm(), 0.0, 5e-3, "float velocity within 5 mm/s");
    }
  }
  CHECK(cf.seg[1].peak_accel(2001) <= 40.0f * 1.0001f, "float peak within a_max");
}

static void test_zv() {
  const auto z = ZVShaper<double>::design(30.0, 0.05);
  CHECK_NEAR(z.A1 + z.A2, 1.0, 1e-12, "zv amplitudes sum to 1");
  // residual vibration of a 30 Hz, zeta 0.05 mode after the two impulses must vanish
  const double pi = 3.14159265358979323846, wn = 2 * pi * 30.0, zeta = 0.05;
  const double wd = wn * std::sqrt(1 - zeta * zeta);
  double sc = z.A1 + z.A2 * std::exp(zeta * wn * z.t2) * std::cos(wd * z.t2);
  double ss = z.A2 * std::exp(zeta * wn * z.t2) * std::sin(wd * z.t2);
  CHECK_NEAR(std::hypot(sc, ss), 0.0, 1e-9, "zv cancels its mode");
}

// The MCU runs the same code in single precision; check it stays within 0.01 deg.
static void test_float_build() {
  const float d2r = 3.14159265f / 180.0f;
  Kinematics<float> kf(Geometry<float>{0.110f, 0.030f, 0.170f, 0.260f, {0.0f, 120.0f * d2r, 240.0f * d2r}});
  auto kd = make();
  for (int n = 0; n < golden::N_IK; ++n) {
    float thf[3];
    double thd[3];
    kf.ik(Vec3<float>{float(golden::IK_X[n][0]), float(golden::IK_X[n][1]), float(golden::IK_X[n][2])}, thf);
    kd.ik(Vec3<double>{golden::IK_X[n][0], golden::IK_X[n][1], golden::IK_X[n][2]}, thd);
    for (int i = 0; i < 3; ++i) CHECK_NEAR(double(thf[i]), thd[i], 1.75e-4, "float ik within 0.01 deg");
  }
}

int main() {
  test_float_build();
  test_ik_matches_python();
  test_fk_roundtrip();
  test_jacobian_matches_python_and_fd();
  test_ik_rates_consistent();
  test_gate_matches_python();
  test_tracking_velocity();
  test_blended_tracking();
  test_blend_continuity_and_peak();
  test_blend_float();
  test_zv();
  if (failures == 0) std::printf("all delta_core tests passed\n");
  return failures == 0 ? 0 : 1;
}
