// Unit tests for delta_core/mcu.hpp: the firmware motion loop.
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "delta_core/mcu.hpp"

using namespace delta;

static int failures = 0;
#define CHECK_NEAR(a, b, tol, what)                                                 \
  do {                                                                              \
    const double a_ = (a), b_ = (b);                                                \
    if (std::fabs(a_ - b_) > (tol)) {                                               \
      std::printf("FAIL %s: %.9g vs %.9g (tol %.1e)\n", what, a_, b_, double(tol)); \
      ++failures;                                                                   \
    }                                                                               \
  } while (0)
#define CHECK(c, what)                \
  do {                                \
    if (!(c)) {                       \
      std::printf("FAIL %s\n", what); \
      ++failures;                     \
    }                                 \
  } while (0)

using V = Vec3<double>;
static const double PI = 3.14159265358979323846, D2R = PI / 180.0;
static const V HOME{0, 0, -0.24};

static McuConfig<double> config(bool shaper) {
  McuConfig<double> c;
  c.geometry = Geometry<double>{0.110, 0.030, 0.170, 0.260, {0.0, 120 * D2R, 240 * D2R}};
  c.theta_min = -25 * D2R;
  c.theta_max = 80 * D2R;
  Kinematics<double> k(c.geometry);
  k.ik(HOME, c.theta_zero);
  c.steps_per_rad = 200 * 16 * 6 / (2 * PI);
  c.following_error_stop = 0.6 * D2R;
  for (double& z : c.encoder_zero) z = -PI;
  c.shaper_on = shaper;
  c.shaper = ZVShaper<double>::design(80.0, 0.05);
  return c;
}

// Encoder counts that read exactly the joint angle th (what a perfect AS5600 would give).
static int32_t counts(const Mcu<double>& m, int i, double th) {
  const double res = 2 * PI / m.config().encoder_counts;
  return int32_t(std::floor((th - m.config().encoder_zero[i]) / res));
}

static MoveCommand<double> cmd(uint32_t id, uint64_t t0, const GateMove<double>& g) {
  MoveCommand<double> c;
  c.id = id;
  c.t_start_us = t0;
  c.p0 = g.p0();
  c.p1 = g.p1();
  c.lift = g.lift();
  c.duration = g.duration();
  c.v_start = g.v_start();
  c.v_end = g.v_end();
  return c;
}

// Runs the MCU with encoders that follow the commanded angles exactly (stiff, lossless motors).
static void run(Mcu<double>& m, uint64_t t0, uint64_t t1, V* last_p = nullptr) {
  for (uint64_t t = t0; t < t1; t += 1000) {
    int32_t enc[3];
    for (int i = 0; i < 3; ++i) enc[i] = counts(m, i, m.from_steps(i, m.steps()[i]));
    const auto o = m.tick(t, enc);
    if (last_p) *last_p = o.p_cmd;
  }
}

static void test_home_and_steps() {
  Mcu<double> m(config(false), HOME);
  for (int i = 0; i < 3; ++i) CHECK(m.steps()[i] == 0, "home = step 0");
  CHECK_NEAR(m.from_steps(0, 1) - m.from_steps(0, 0), 2 * PI / 19200, 1e-15, "one microstep = 1/19200 rev");
  const double th = 0.3;
  CHECK_NEAR(m.encoder_angle(0, counts(m, 0, th)), th, 2 * PI / 4096, "encoder round trip within 1 LSB");
}

static void test_move_execution() {
  Mcu<double> m(config(false), HOME);
  const V target{0.05, -0.04, -0.25};
  const auto g = GateMove<double>::plan(HOME, target, 0.025, 40.0);
  CHECK(m.push(cmd(1, 10000, g), 0) == Reject::Ok, "push ok");
  V p;
  run(m, 0, 10000 + uint64_t(g.duration() * 1e6) + 5000, &p);
  CHECK_NEAR((p - target).norm(), 0.0, 1e-12, "ends on the target");
  // step targets = IK of the target, rounded to the microstep
  Kinematics<double> k(m.config().geometry);
  double th[3];
  k.ik(target, th);
  for (int i = 0; i < 3; ++i) CHECK(m.steps()[i] == m.to_steps(i, th[i]), "steps = round(IK)");
  int32_t enc[3];
  for (int i = 0; i < 3; ++i) enc[i] = counts(m, i, m.from_steps(i, m.steps()[i]));
  const auto o = m.tick(10000 + uint64_t(g.duration() * 1e6) + 6000, enc);
  for (int i = 0; i < 3; ++i)
    CHECK_NEAR(o.steps_frac[i], (th[i] - m.config().theta_zero[i]) * m.config().steps_per_rad, 1e-9, "fractional target");
  CHECK(m.fault() == Fault::None, "no fault");
}

static void test_path_follows_move() {
  Mcu<double> m(config(false), HOME);
  const auto g = GateMove<double>::plan(HOME, {-0.07, 0.08, -0.24}, 0.025, 40.0);
  m.push(cmd(7, 5000, g), 0);
  uint32_t id;
  for (double f : {0.1, 0.5, 0.9}) {
    const uint64_t t = 5000 + uint64_t(f * g.duration() * 1e6);
    const V p = m.path(t, id);
    CHECK_NEAR((p - g.eval(double(t - 5000) * 1e-6).p).norm(), 0.0, 1e-12, "path = move");
    CHECK(id == 7, "active id");
  }
  CHECK_NEAR((m.path(1000, id) - HOME).norm(), 0.0, 1e-15, "holds before the move");
  CHECK(id == 0, "holding id");
}

static void test_shaper() {
  Mcu<double> m(config(true), HOME);
  const auto& z = m.config().shaper;
  const auto g = GateMove<double>::plan(HOME, {0.06, 0.0, -0.24}, 0.025, 40.0);
  m.push(cmd(1, 2000, g), 0);
  // tick output at t is the shaped path at t + 1 ms
  const uint64_t probe = 2000 + 80000;
  V p;
  run(m, 0, probe, &p);  // last tick at probe - 1000 commands probe
  const auto r = [&](double t) { return t < 0 ? HOME : g.eval(t).p; };
  const double ts = double(probe - 2000) * 1e-6, t2 = double(std::llround(z.t2 * 1e6)) * 1e-6;
  const V expect = r(ts) * z.A1 + r(ts - t2) * z.A2;
  CHECK_NEAR((p - expect).norm(), 0.0, 1e-12, "shaped = A1 r(t) + A2 r(t - t2)");
  V p_end;
  run(m, probe, 2000 + uint64_t((g.duration() + 0.05) * 1e6), &p_end);
  CHECK_NEAR((p_end - V{0.06, 0.0, -0.24}).norm(), 0.0, 1e-12, "shaped move still ends on the target");
}

static void test_rejects() {
  Mcu<double> m(config(false), HOME);
  const auto a = GateMove<double>::plan(HOME, {0.05, 0.0, -0.24}, 0.025, 40.0);
  CHECK(m.push(cmd(1, 500, a), 0) == Reject::StartInPast, "start within one tick rejected");
  CHECK(m.push(cmd(1, 10000, a), 0) == Reject::Ok, "first ok");
  const uint64_t end = cmd(1, 10000, a).t_end_us();
  const auto b = GateMove<double>::plan({0.05, 0.0, -0.24}, {0.0, 0.05, -0.24}, 0.025, 40.0);
  CHECK(m.push(cmd(2, end - 5000, b), 0) == Reject::Overlap, "overlap rejected");
  const auto off = GateMove<double>::plan({0.051, 0.0, -0.24}, {0.0, 0.05, -0.24}, 0.025, 40.0);
  CHECK(m.push(cmd(2, end, off), 0) == Reject::Discontinuous, "1 mm jump rejected");
  const V vb{0.0267, 0, 0};
  const auto fast = GateMove<double>::plan({0.05, 0.0, -0.24}, {0.0, 0.05, -0.24}, 0.025, 40.0, vb, vb);
  CHECK(m.push(cmd(2, end, fast), 0) == Reject::Discontinuous, "velocity step rejected");
  const auto far = GateMove<double>::plan({0.05, 0.0, -0.24}, {0.0, 0.0, -0.45}, 0.0, 40.0);
  CHECK(m.push(cmd(2, end, far), 0) == Reject::Unreachable, "unreachable rejected");
  // reachable, but arm 1 would rise past its -25 deg stop (to about -124 deg)
  const auto high = GateMove<double>::plan({0.05, 0.0, -0.24}, {0.15, 0.0, -0.06}, 0.0, 40.0);
  CHECK(m.push(cmd(2, end, high), 0) == Reject::JointLimit, "beyond the -25 deg stop rejected");
  CHECK(m.push(cmd(2, end, b), 0) == Reject::Ok, "continuing move ok");
  // queue depth: 8 waiting moves
  Mcu<double> q(config(false), HOME);
  uint64_t t = 10000;
  V p = HOME;
  int ok = 0;
  for (int n = 0; n < 10; ++n) {
    const V nxt = n % 2 ? HOME : V{0.04, 0.0, -0.24};
    const auto g = GateMove<double>::plan(p, nxt, 0.025, 40.0);
    if (q.push(cmd(n + 1, t, g), 0) == Reject::Ok) ++ok;
    t = cmd(0, t, g).t_end_us();
    p = nxt;
  }
  CHECK(ok == 8, "queue holds 8 waiting moves");
}

static void test_following_error_stop() {
  Mcu<double> m(config(false), HOME);
  const auto g = GateMove<double>::plan(HOME, {0.06, 0.06, -0.26}, 0.025, 40.0);
  m.push(cmd(1, 5000, g), 0);
  run(m, 0, 60000);
  const int32_t frozen[3] = {m.steps()[0], m.steps()[1], m.steps()[2]};
  // arm 2 lags by 0.7 deg (above the 0.6 deg limit); the others are exact
  int32_t enc[3];
  for (int i = 0; i < 3; ++i) enc[i] = counts(m, i, m.from_steps(i, m.steps()[i]) - (i == 1 ? 0.7 * D2R : 0));
  const auto o = m.tick(60000, enc);
  CHECK(o.fault == Fault::FollowingError, "following error stops the MCU");
  for (int i = 0; i < 3; ++i) CHECK(o.steps[i] == frozen[i], "targets frozen at the stop");
  CHECK(m.push(cmd(2, 200000, g), 60000) == Reject::Faulted, "no moves accepted while faulted");
  // 0.5 deg is below the limit
  Mcu<double> n(config(false), HOME);
  for (int i = 0; i < 3; ++i) enc[i] = counts(n, i, n.from_steps(i, 0) - 0.5 * D2R);
  CHECK(n.tick(0, enc).fault == Fault::None, "0.5 deg is tolerated");
}

int main() {
  test_home_and_steps();
  test_move_execution();
  test_path_follows_move();
  test_shaper();
  test_rejects();
  test_following_error_stop();
  if (failures == 0) std::printf("all mcu tests passed\n");
  return failures == 0 ? 0 : 1;
}
