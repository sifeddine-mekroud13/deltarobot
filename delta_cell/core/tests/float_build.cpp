// Compile-only check: the headers instantiated with T = float, as the STM32 firmware will build
// them, compile without implicit double promotion or float conversion warnings (-Werror).
#include "delta_core/cell_io.hpp"
#include "delta_core/dynamics.hpp"
#include "delta_core/kinematics.hpp"
#include "delta_core/mcu.hpp"
#include "delta_core/trajectory.hpp"

using namespace delta;

int main() {
  const float d2r = 3.14159265f / 180.0f;
  Kinematics<float> k(Geometry<float>{0.110f, 0.030f, 0.170f, 0.260f, {0.0f, 120.0f * d2r, 240.0f * d2r}});
  const Vec3<float> vb{0.0267f, 0.0f, 0.0f}, zero{};
  const auto m = GateMove<float>::plan({0.08f, -0.0865f, -0.24f}, {-0.075f, 0.0865f, -0.24f}, 0.025f, 40.0f, vb, zero);
  const auto z = ZVShaper<float>::design(30.0f, 0.05f);
  const auto s = m.eval(0.1f);
  float th[3], thd[3], thdd[3];
  Mat3<float> J;
  Vec3<float> x;
  const bool ok = k.ik_rates(s.p, s.v, s.a, th, thd, thdd) && k.jacobian(s.p, th, J) && k.fk(th, x);
  const Vec3<float> r = z.apply([&](float t) { return m.eval(t).p; }, 0.1f);
  McuConfig<float> c;
  c.geometry = k.geometry();
  c.steps_per_rad = 3055.77f;
  c.following_error_stop = 0.0105f;
  c.theta_max = 1.396f;
  c.theta_min = -0.436f;
  Mcu<float> mcu(c, {0.0f, 0.0f, -0.24f});
  MoveCommand<float> mc;
  mc.t_start_us = 2000;
  mc.p0 = m.p0();
  mc.p1 = m.p1();
  mc.duration = m.duration();
  const int32_t enc[3] = {0, 0, 0};
  const bool queued = mcu.push(mc, 0) != Reject::QueueFull;
  const auto o = mcu.tick(1000, enc);
  MassModel<float> mm;
  mm.m_platform = 0.05f;
  mm.gear = 5.7f;
  mm.ratio = 6.0f;
  DriveLimit<float> dl;
  dl.kt = 0.2f;
  dl.i_peak = 2.1f;
  dl.R = 1.6f;
  dl.L = 0.003f;
  dl.vbus = 24.0f;
  float a_used;
  const auto sized = size_move<float>({0.08f, -0.0865f, -0.24f}, {-0.075f, 0.0865f, -0.24f}, 0.025f, 40.0f, vb, zero,
                                      k, mm, dl, 0.02f, a_used);
  CellIo<float> cio;
  cio.set_conveyor_speed(26.7f);
  cio.valve_at(5000, true);
  TriggerEvent ev;
  bool fired = false;
  for (uint64_t t = 0; t < 3000000; t += 1000) fired |= cio.tick(t, t < 100000, 10.0f, ev);
  return ok && queued && sized.duration() > 0.0f && fired && r.z < 0.0f && o.steps[0] != 12345 ? 0 : 1;
}
