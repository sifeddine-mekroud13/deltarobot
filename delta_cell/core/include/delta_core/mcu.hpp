// MCU motion loop, Section 4.4 and 14.1 of the technical sheet. The STM32 firmware compiles this
// header with T = float; the simulator's virtual MCU and the tests use T = double.
//
// Every tick (1 kHz, MCU clock in microseconds):
//   1. following-error check: encoder angles (AS5600 counts) vs the step targets the motors were
//      driven to for this instant; above the limit the MCU stops (targets frozen, queue cleared).
//   2. evaluate the commanded path at the next tick, through the ZV shaper when it is on:
//      r_s(t) = A1 r(t) + A2 r(t - t2), r = the queued moves back to back;
//   3. inverse kinematics -> joint angles -> microstep targets for the next tick. The step timer of
//      each axis is set from the fractional target (steps_frac): frequency = (steps_frac - position)
//      / period, phase kept across ticks, so at a steady speed the pulses stay evenly spaced. Setting
//      it from the rounded target instead gives bursts (1 step in some ticks, 0 in others) whose
//      timing jitter rings the stepper mode (delta_cell results/m2/REPORT.md).
// Moves are queued with their start time on the MCU clock (up to kQueue waiting), and rejected if
// they are outside the joint limits, start in the past, overlap the previous move, or do not
// continue it in position and velocity. Between moves the platform holds the last end point.
// No heap, no exceptions, no double arithmetic in the tick for T = float (the F411 FPU is single precision).
#pragma once
#include <cmath>
#include <cstdint>

#include "kinematics.hpp"
#include "trajectory.hpp"
#include "vec3.hpp"

namespace delta {

// One move as sent by the PC (about 64 bytes on the wire): a GateMove plus its start time.
template <typename T>
struct MoveCommand {
  uint32_t id{0};
  uint64_t t_start_us{0};
  Vec3<T> p0{}, p1{};          // GateMove start and (aimed) end point, m
  T lift{0}, duration{0};       // m, s
  Vec3<T> v_start{}, v_end{};   // tracking velocity blended from v_start to v_end, m/s
  GateMove<T> move() const { return GateMove<T>(p0, p1, lift, duration, v_start, v_end); }
  uint64_t t_end_us() const { return t_start_us + uint64_t(std::llround(duration * T(1e6))); }
};

template <typename T>
struct McuConfig {
  Geometry<T> geometry{};
  T theta_min{0}, theta_max{0};  // hard stops, rad
  T theta_zero[3]{};            // joint angle at step count 0 (homing), rad
  T steps_per_rad{0};           // motor microsteps per joint radian (steps x microsteps x ratio / 2 pi)
  T following_error_stop{0};    // rad at the joint
  int32_t encoder_counts{4096};  // AS5600: 12 bit per revolution of the arm shaft
  T encoder_zero[3]{};          // joint angle at encoder count 0, rad
  uint32_t period_us{1000};
  bool shaper_on{false};
  ZVShaper<T> shaper{};
  T continuity_tol_m{T(1e-4)};    // p0 must match the commanded path within this
  T continuity_tol_v{T(1e-3)};    // and v_start the previous end velocity, m/s
  int validate_samples{16};     // points per move checked against the joint limits
};

enum class Reject : uint8_t { Ok = 0, QueueFull, Faulted, StartInPast, Overlap, Discontinuous, Unreachable, JointLimit };
enum class Fault : uint8_t { None = 0, FollowingError, IkFailure };

template <typename T>
struct TickOut {
  int32_t steps[3]{};        // microstep targets for t + period (rounded)
  T steps_frac[3]{};         // the same before rounding: sets the step timer frequency
  Vec3<T> p_cmd{};           // commanded (shaped) platform point at t + period
  T theta_cmd[3]{};
  T theta_enc[3]{};          // encoder angles at t
  T following_error[3]{};    // commanded - encoder at t, rad
  uint32_t active_id{0};     // move running at t + period (0 = holding)
  Fault fault{Fault::None};
};

template <typename T, int kQueue = 8>
class Mcu {
 public:
  // Capacity keeps the moves the shaper still looks back into after they end.
  static constexpr int kCap = kQueue + 4;

  Mcu() = default;
  Mcu(const McuConfig<T>& cfg, const Vec3<T>& home) : cfg_(cfg), kin_(cfg.geometry), hold_(home) {
    T th[3];
    if (kin_.ik(home, th))
      for (int i = 0; i < 3; ++i) {
        frac_[i] = (th[i] - cfg_.theta_zero[i]) * cfg_.steps_per_rad;
        steps_[i] = int32_t(std::lround(frac_[i]));
      }
  }

  const McuConfig<T>& config() const { return cfg_; }
  Fault fault() const { return fault_; }
  int waiting(uint64_t now_us) const {
    int n = 0;
    for (int k = 0; k < n_; ++k)
      if (q_[k].t_end_us() > now_us) ++n;
    return n;
  }
  const int32_t* steps() const { return steps_; }

  // Queue a move. now_us = current MCU time.
  Reject push(const MoveCommand<T>& c, uint64_t now_us) {
    if (fault_ != Fault::None) return Reject::Faulted;
    if (waiting(now_us) >= kQueue || n_ >= kCap) return Reject::QueueFull;
    if (c.t_start_us < now_us + cfg_.period_us) return Reject::StartInPast;
    const GateMove<T> m = c.move();
    // continuity with what is already commanded at the start instant
    Vec3<T> p_prev, v_prev;
    uint64_t prev_end = 0;
    if (n_ > 0) {
      const MoveCommand<T>& last = q_[n_ - 1];
      prev_end = last.t_end_us();
      if (c.t_start_us + 1 < prev_end) return Reject::Overlap;  // 1 us rounding allowed
      const auto e = last.move().eval(last.duration);
      p_prev = e.p;
      // a gap longer than one tick means the platform holds (at rest) in between
      v_prev = c.t_start_us <= prev_end + cfg_.period_us ? e.v : Vec3<T>{};
    } else {
      p_prev = hold_;
    }
    const auto s0 = m.eval(T(0));
    if ((s0.p - p_prev).norm() > cfg_.continuity_tol_m) return Reject::Discontinuous;
    if ((s0.v - v_prev).norm() > cfg_.continuity_tol_v) return Reject::Discontinuous;
    // reachability and joint limits along the move
    // (whole move checked for reachability first, so an unreachable target reports Unreachable)
    bool limit = false;
    for (int k = 0; k <= cfg_.validate_samples; ++k) {
      T th[3];
      if (!kin_.ik(m.eval(c.duration * T(k) / T(cfg_.validate_samples)).p, th)) return Reject::Unreachable;
      for (int i = 0; i < 3; ++i)
        if (th[i] < cfg_.theta_min || th[i] > cfg_.theta_max) limit = true;
    }
    if (limit) return Reject::JointLimit;
    q_[n_++] = c;
    return Reject::Ok;
  }

  // One control tick at MCU time now_us. enc = AS5600 counts read at now_us.
  TickOut<T> tick(uint64_t now_us, const int32_t enc[3]) {
    TickOut<T> o;
    for (int i = 0; i < 3; ++i) {
      o.theta_enc[i] = encoder_angle(i, enc[i]);
      o.following_error[i] = from_steps(i, steps_[i]) - o.theta_enc[i];
    }
    if (fault_ == Fault::None)
      for (int i = 0; i < 3; ++i)
        if (std::fabs(o.following_error[i]) > cfg_.following_error_stop) stop(Fault::FollowingError);
    if (fault_ == Fault::None) {
      const uint64_t t_next = now_us + cfg_.period_us;
      retire(now_us);
      const Vec3<T> p = shaped(t_next, o.active_id);
      T th[3];
      if (kin_.ik(p, th)) {
        o.p_cmd = p;
        for (int i = 0; i < 3; ++i) {
          frac_[i] = (th[i] - cfg_.theta_zero[i]) * cfg_.steps_per_rad;
          steps_[i] = int32_t(std::lround(frac_[i]));
        }
      } else {
        stop(Fault::IkFailure);
      }
    }
    for (int i = 0; i < 3; ++i) {
      o.steps[i] = steps_[i];
      o.steps_frac[i] = frac_[i];
      o.theta_cmd[i] = from_steps(i, steps_[i]);
    }
    o.fault = fault_;
    return o;
  }

  // Controlled stop: hold the current step targets, drop every queued move.
  void stop(Fault f) {
    fault_ = f;
    n_ = 0;
  }
  // After a fault, resume holding at the commanded point p (normally re-homed by the PC).
  void clear_fault(const Vec3<T>& p) {
    fault_ = Fault::None;
    n_ = 0;
    hold_ = p;
  }

  // Unshaped commanded path at time t (us); id of the move running then (0 = holding).
  Vec3<T> path(uint64_t t_us, uint32_t& id) const {
    id = 0;
    Vec3<T> p = hold_;
    for (int k = 0; k < n_; ++k) {
      const MoveCommand<T>& c = q_[k];
      if (t_us < c.t_start_us) break;
      if (t_us < c.t_end_us()) {
        id = c.id;
        return c.move().eval(T(t_us - c.t_start_us) * T(1e-6)).p;
      }
      p = c.move().eval(c.duration).p;  // finished: hold its end point
    }
    return p;
  }

  int32_t to_steps(int i, T theta) const {
    return int32_t(std::lround((theta - cfg_.theta_zero[i]) * cfg_.steps_per_rad));
  }
  T from_steps(int i, int32_t n) const { return cfg_.theta_zero[i] + T(n) / cfg_.steps_per_rad; }
  T encoder_angle(int i, int32_t counts) const {
    const T two_pi = T(6.283185307179586);
    T a = cfg_.encoder_zero[i] + (T(counts) + T(0.5)) * two_pi / T(cfg_.encoder_counts);
    while (a > T(3.141592653589793)) a -= two_pi;
    while (a <= -T(3.141592653589793)) a += two_pi;
    return a;
  }

 private:
  Vec3<T> shaped(uint64_t t_us, uint32_t& id) const {
    const Vec3<T> r1 = path(t_us, id);
    if (!cfg_.shaper_on) return r1;
    const uint64_t d_us = uint64_t(std::llround(cfg_.shaper.t2 * T(1e6)));
    uint32_t id2;
    const Vec3<T> r2 = path(t_us >= d_us ? t_us - d_us : 0, id2);
    if (id == 0) id = id2;
    return r1 * cfg_.shaper.A1 + r2 * cfg_.shaper.A2;
  }

  // Drop moves that ended before the shaper's look-back window; their end point becomes the hold.
  void retire(uint64_t now_us) {
    const uint64_t back = cfg_.shaper_on ? uint64_t(std::llround(cfg_.shaper.t2 * T(1e6))) : 0;
    int k = 0;
    while (k < n_ && q_[k].t_end_us() + back + cfg_.period_us < now_us) {
      hold_ = q_[k].move().eval(q_[k].duration).p;
      ++k;
    }
    if (k == 0) return;
    for (int j = k; j < n_; ++j) q_[j - k] = q_[j];
    n_ -= k;
  }

  McuConfig<T> cfg_{};
  Kinematics<T> kin_{Geometry<T>{}};
  Vec3<T> hold_{};
  MoveCommand<T> q_[kCap]{};
  int n_{0};
  int32_t steps_[3]{};
  T frac_[3]{};
  Fault fault_{Fault::None};
};

}  // namespace delta
