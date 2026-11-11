// Pick planner, PC side (the delta_motion node and the no-ROS demo run this same code).
// Technical Sheet 4.2 and AI sheet 2.3:
//   - a decision gives the cap in frame C at a conveyor count; the robot-frame position at count n is
//       x_R = x_c + X0 + s_b (n - n_ref),  y_R = y_c + Y0
//     with n predicted from the latest MCU conveyor count and the measured belt rate;
//   - pick order: most downstream cap first; a cap whose intercept falls past the pick window is
//     skipped and reported (too late);
//   - intercept: the approach ends on the cap at belt speed, the cup tracks it for the dwell with the
//     valve open; the transfer is sent only once the MCU confirms the grip (vacuum), otherwise one retry
//     while the cap is still in the window, then the cap is reported (grip failed);
//   - every move is sized (dynamics.hpp size_move) so the motors stay within the pull-out margin.
// Not for the MCU: uses std containers.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

#include "cell_io.hpp"
#include "dynamics.hpp"
#include "mcu.hpp"

namespace delta {

template <typename T>
struct PlannerConfig {
  Geometry<T> geometry{};
  T pick_z{T(-0.24)};          // platform ball plane at the pick
  T place_z{T(-0.24)};
  T lift{T(0.025)}, dwell{T(0.04)}, a_max{T(40)};
  Vec3<T> bins[4]{};
  T window_x0{T(-0.08)}, window_x1{T(0.08)};
  T X0{0}, Y0{0};              // frame C origin in the robot frame (m)
  T mm_per_step{T(0.00982)};
  T belt_speed{T(0.0267)};     // m/s, used until the MCU counts give the measured rate
  uint32_t lead_us{3000};      // a command is sent at least this long before it starts
  uint32_t grip_wait_us{30000};  // after the valve opens
  uint32_t period_us{1000};
  int max_retries{1};
  bool tracking{true};         // match belt speed at the pick (off: arrive at rest and hold during the dwell)
  Vec3<T> park{};              // where the robot waits when nothing is reachable
  bool sizing{true};
  MassModel<T> mass{};
  DriveLimit<T> drive{};
  T payload{T(0.02)};
};

template <typename T>
struct CapIn {
  uint32_t track_id{0};
  T x_c_mm{0}, y_c_mm{0};
  int64_t conveyor_ref{0};
  uint8_t bin{3};
  uint64_t t_received_us{0};   // MCU time the planner got it
};

struct McuView {
  uint64_t t_us{0};
  int64_t conveyor_count{0};
  uint8_t vacuum_flags{0};
  bool fault{false};
};

enum class PickReason : uint8_t { Placed = 0, TooLate, GripFailed, Dropped, Unreachable };

template <typename T>
struct PickEvent {
  uint32_t track_id{0};
  uint8_t bin{3};
  bool grip_confirmed{false};
  bool success{false};
  PickReason reason{PickReason::Placed};
  int attempts{0};
  uint64_t t_pick_us{0};       // start of the (first) pick dwell
  uint64_t t_done_us{0};       // end of the place dwell, or when the cap was given up
  T cycle_time_s{0};           // pick start to the previous pick start
  T x_pick{0}, y_pick{0};      // robot frame, where the cup met the cap
};

struct IoCommand {
  uint64_t t_us{0};
  bool valve{false};
};

template <typename T>
class Planner {
 public:
  explicit Planner(const PlannerConfig<T>& c, const Vec3<T>& start)
      : cfg_(c), kin_(c.geometry), p_free_(start), rate_(c.belt_speed * T(1000) / c.mm_per_step) {}

  void add(const CapIn<T>& cap) {
    for (const auto& c : caps_)
      if (c.track_id == cap.track_id) return;   // one decision per cap
    caps_.push_back(cap);
  }
  size_t pending() const { return caps_.size(); }
  // Track id of the cap being picked or carried (0 = none) and 1 picking / 2 placing / 0 idle.
  uint32_t target() const { return state_ == State::Idle ? 0 : cap_.track_id; }
  int phase() const { return state_ == State::Idle ? 0 : (state_ == State::Picking ? 1 : 2); }
  T belt_rate() const { return rate_; }       // conveyor steps per second (measured)

  // Robot-frame position (platform ball plane over the cap centre) of a cap at MCU time t.
  Vec3<T> where(const CapIn<T>& c, uint64_t t_us) const {
    const T n = T(count_) + rate_ * (T(int64_t(t_us) - int64_t(t_count_)) * T(1e-6));
    return Vec3<T>{c.x_c_mm * T(1e-3) + cfg_.X0 + cfg_.mm_per_step * T(1e-3) * (n - T(c.conveyor_ref)),
                   c.y_c_mm * T(1e-3) + cfg_.Y0, cfg_.pick_z};
  }

  void update(const McuView& v, std::vector<MoveCommand<T>>& moves, std::vector<IoCommand>& io,
              std::vector<PickEvent<T>>& events) {
    track_rate(v);
    now_ = v.t_us;
    if (v.fault) return;
    switch (state_) {
      case State::Idle: plan_next(moves, io, events); break;
      case State::Picking: picking(v, moves, io, events); break;
      case State::Placing:
        if (v.vacuum_flags & kDropped) cur_.reason = PickReason::Dropped;
        if (now_ + cfg_.lead_us >= t_end_) {   // robot free at t_end_: plan the next pick ahead of it
          cur_.success = cur_.reason == PickReason::Placed;
          cur_.t_done_us = t_end_;
          events.push_back(cur_);
          state_ = State::Idle;
          plan_next(moves, io, events);
        }
        break;
    }
  }

 private:
  enum class State { Idle, Picking, Placing };

  void track_rate(const McuView& v) {
    if (have_count_ && v.t_us > t_rate_ + 200000) {   // measured over >= 0.2 s windows
      const T r = T(v.conveyor_count - n_rate_) / (T(v.t_us - t_rate_) * T(1e-6));
      rate_ = r;
      n_rate_ = v.conveyor_count;
      t_rate_ = v.t_us;
    }
    if (!have_count_) {
      have_count_ = true;
      n_rate_ = v.conveyor_count;
      t_rate_ = v.t_us;
    }
    count_ = v.conveyor_count;
    t_count_ = v.t_us;
  }

  T vbelt() const { return rate_ * cfg_.mm_per_step * T(1e-3); }
  Vec3<T> vtrack() const { return Vec3<T>{cfg_.tracking ? vbelt() : T(0), 0, 0}; }   // cup speed at the pick

  MoveCommand<T> cmd(uint64_t t0, const GateMove<T>& g) {
    MoveCommand<T> c;
    c.id = ++next_id_;
    c.t_start_us = t0;
    c.p0 = g.p0();
    c.p1 = g.p1();
    c.lift = g.lift();
    c.duration = g.duration();
    c.v_start = g.v_start();
    c.v_end = g.v_end();
    return c;
  }

  GateMove<T> gate(const Vec3<T>& p0, const Vec3<T>& target, const Vec3<T>& v0, const Vec3<T>& v1, bool carrying) {
    if (!cfg_.sizing) return GateMove<T>::plan(p0, target, cfg_.lift, cfg_.a_max, v0, v1);
    T a_used;
    return size_move(p0, target, cfg_.lift, cfg_.a_max, v0, v1, kin_, cfg_.mass, cfg_.drive,
                     carrying ? cfg_.payload : T(0), a_used);
  }

  bool reachable(const Vec3<T>& p) const {
    T th[3];
    return kin_.ik(p, th);
  }

  // Approach from (p_free_, v_free_, t_free_) to cap c, starting no earlier than t_min.
  // Returns false if the intercept is past the window (too late).
  bool intercept(const CapIn<T>& c, uint64_t t_min, uint64_t& t_start, GateMove<T>& g) {
    const Vec3<T> vb = vtrack();
    const T x_last = cfg_.window_x1 - vbelt() * cfg_.dwell;   // the dwell must end inside the window
    t_start = t_min;
    for (int pass = 0; pass < 3; ++pass) {
      T dur = T(0.2);
      Vec3<T> target{};
      for (int it = 0; it < 4; ++it) {
        target = where(c, t_start + uint64_t(dur * T(1e6)));
        g = gate(p_free_, target, v_free_, vb, false);
        dur = g.duration();
      }
      if (target.x > x_last || !reachable(target)) return false;
      if (target.x >= cfg_.window_x0) return true;
      // not in the window yet: start later so the robot meets the cap at the window start. Upstream of the
      // window the arms can pass their hard stops (a pick at x = -130 mm needs 81.7 deg); a robot still
      // moving (after a failed grip) is sent to the park point first by plan_next, since it cannot wait.
      t_start += uint64_t((cfg_.window_x0 - target.x) / vbelt() * T(1e6)) + 1;
    }
    return true;
  }

  void plan_next(std::vector<MoveCommand<T>>& moves, std::vector<IoCommand>& io, std::vector<PickEvent<T>>& events) {
    const uint64_t t_min = std::max<uint64_t>(t_free_, now_ + cfg_.lead_us);
    // most downstream first; caps already past the window are reported
    std::sort(caps_.begin(), caps_.end(), [&](const CapIn<T>& a, const CapIn<T>& b) {
      return where(a, t_min).x > where(b, t_min).x;
    });
    while (!caps_.empty()) {
      const CapIn<T> c = caps_.front();
      uint64_t t_start;
      GateMove<T> g;
      if (!intercept(c, t_min, t_start, g)) {
        PickEvent<T> e;
        e.track_id = c.track_id;
        e.bin = c.bin;
        e.reason = reachable(where(c, t_min)) ? PickReason::TooLate : PickReason::Unreachable;
        e.t_done_us = now_;
        events.push_back(e);
        caps_.pop_front();
        continue;
      }
      // the robot holds still before a delayed start; it may only wait if it is at rest
      if (t_start > t_min + cfg_.period_us && v_free_.norm() > T(0)) break;
      if (t_start > now_ + cfg_.lead_us + 50000) return;   // too early to commit: plan again later
      caps_.pop_front();
      moves.push_back(cmd(t_start, g));
      const Vec3<T> p_contact = g.eval(g.duration()).p;
      const uint64_t t_contact = moves.back().t_end_us();
      start_pick(c, p_contact, t_contact, 1, moves, io);
      cur_.cycle_time_s = last_pick_us_ ? T(t_contact - last_pick_us_) * T(1e-6) : T(0);
      cur_.t_pick_us = t_contact;
      last_pick_us_ = t_contact;
      return;
    }
    if (v_free_.norm() > T(0)) {   // moving and nothing to pick: go and wait at the park point
      const GateMove<T> g = gate(p_free_, cfg_.park, v_free_, Vec3<T>{}, false);
      moves.push_back(cmd(t_free_, g));
      p_free_ = cfg_.park;
      v_free_ = Vec3<T>{};
      t_free_ = moves.back().t_end_us();
    }
  }

  void start_pick(const CapIn<T>& c, const Vec3<T>& p_contact, uint64_t t_contact, int attempt,
                  std::vector<MoveCommand<T>>& moves, std::vector<IoCommand>& io) {
    const Vec3<T> vb = vtrack();
    const GateMove<T> dwell(p_contact, p_contact, 0, cfg_.dwell, vb);
    moves.push_back(cmd(t_contact, dwell));
    if (attempt == 1) {
      cur_ = PickEvent<T>{};
      cur_.track_id = c.track_id;
      cur_.bin = c.bin;
      cur_.x_pick = p_contact.x;
      cur_.y_pick = p_contact.y;
    }
    cur_.attempts = attempt;
    cap_ = c;
    io.push_back(IoCommand{t_contact, true});
    t_valve_on_ = t_contact;
    p_dwell_end_ = dwell.eval(cfg_.dwell).p;
    t_end_ = moves.back().t_end_us();
    state_ = State::Picking;
  }

  void picking(const McuView& v, std::vector<MoveCommand<T>>& moves, std::vector<IoCommand>& io,
               std::vector<PickEvent<T>>& events) {
    const bool fresh = v.t_us >= t_valve_on_ + cfg_.period_us;   // flags belong to this attempt
    const Vec3<T> vb = vtrack();
    if (fresh && (v.vacuum_flags & kGripConfirmed)) {
      cur_.grip_confirmed = true;
      const Vec3<T> bin = cfg_.bins[cap_.bin < 4 ? cap_.bin : 3];
      const GateMove<T> tr = gate(p_dwell_end_, Vec3<T>{bin.x, bin.y, cfg_.place_z}, vb, Vec3<T>{}, true);
      moves.push_back(cmd(t_end_, tr));
      const Vec3<T> p_bin = tr.eval(tr.duration()).p;
      const GateMove<T> place(p_bin, p_bin, 0, cfg_.dwell);
      const uint64_t t_place = moves.back().t_end_us();
      moves.push_back(cmd(t_place, place));
      io.push_back(IoCommand{t_place, false});
      t_end_ = moves.back().t_end_us();
      p_free_ = p_bin;
      v_free_ = Vec3<T>{};
      t_free_ = t_end_;
      cur_.reason = PickReason::Placed;
      state_ = State::Placing;
      return;
    }
    if (v.t_us + cfg_.lead_us < t_end_ && !(fresh && (v.vacuum_flags & kGripFailed))) return;   // still waiting
    // no grip by the end of the dwell (or the MCU reported a failed grip)
    if (cur_.attempts <= cfg_.max_retries && where(cap_, t_end_ + uint64_t(cfg_.dwell * T(1e6))).x <= cfg_.window_x1) {
      io.push_back(IoCommand{t_end_, false});                     // close and reopen: a new grip window
      start_pick(cap_, p_dwell_end_, t_end_, cur_.attempts + 1, moves, io);
      io.back().t_us = t_end_ - uint64_t(cfg_.dwell * T(1e6)) + cfg_.period_us;
      t_valve_on_ = io.back().t_us;
      return;
    }
    io.push_back(IoCommand{t_end_, false});
    cur_.reason = PickReason::GripFailed;
    cur_.t_done_us = t_end_;
    events.push_back(cur_);
    p_free_ = p_dwell_end_;
    v_free_ = vb;
    t_free_ = t_end_;
    state_ = State::Idle;
    plan_next(moves, io, events);
  }

  PlannerConfig<T> cfg_;
  Kinematics<T> kin_;
  std::deque<CapIn<T>> caps_;
  State state_{State::Idle};
  Vec3<T> p_free_{}, v_free_{}, p_dwell_end_{};
  uint64_t t_free_{0}, t_end_{0}, t_valve_on_{0}, now_{0}, last_pick_us_{0};
  CapIn<T> cap_{};
  PickEvent<T> cur_{};
  uint32_t next_id_{0};
  T rate_{0};
  bool have_count_{false};
  int64_t count_{0}, n_rate_{0};
  uint64_t t_count_{0}, t_rate_{0};
};

}  // namespace delta
