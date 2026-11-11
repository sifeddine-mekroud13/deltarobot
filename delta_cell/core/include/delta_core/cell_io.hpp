// MCU cell I/O, Section 14.1 of the technical sheet and Section 2.2 of the AI sheet. Compiled by the
// firmware (T = float) and by the simulator's virtual MCU. Everything runs on the MCU clock (us), once
// per control tick.
//
// Conveyor: constant step rate set by the PC (mm/s); a 64-bit step counter, fractional phase kept so
//   the average rate is exact.
// Camera trigger: a beam break arms the camera; while armed it fires one frame every trigger_steps
//   of belt travel (first one trigger_steps after arming) until the belt has been clear of the beam
//   for clear_steps. Each frame latches frame_id (+1 per frame), the conveyor count and the MCU time.
// Valve: commands carry an MCU time and switch at the first tick at or after it.
// Vacuum (sensor between valve and cup): grip confirmed when the vacuum passes grip_kpa within the grip
//   window after the valve opened; released when it falls below release_kpa after the valve closed;
//   dropped when, after a confirmed grip and with the valve still open, it falls below dropped_kpa.
#pragma once
#include <cstdint>

namespace delta {

struct TriggerEvent {
  uint32_t frame_id{0};
  int64_t conveyor_count{0};
  uint64_t t_trigger_us{0};
};

template <typename T>
struct CellIoConfig {
  T mm_per_step{T(0.00982)};
  int64_t trigger_steps{4073};   // trigger_every_mm / mm_per_step
  int64_t clear_steps{20367};    // belt_clear_mm / mm_per_step
  T grip_kpa{30}, release_kpa{5}, dropped_kpa{20};
  uint32_t grip_window_us{30000};
  uint32_t period_us{1000};
};

enum VacuumFlag : uint8_t { kValveOn = 1, kGripConfirmed = 2, kGripFailed = 4, kReleased = 8, kDropped = 16 };

template <typename T>
class CellIo {
 public:
  static constexpr int kIoQueue = 8;
  explicit CellIo(const CellIoConfig<T>& c = CellIoConfig<T>{}) : cfg_(c) {}

  // ---- PC commands ----
  void set_conveyor_speed(T mm_per_s) { steps_per_tick_ = mm_per_s / cfg_.mm_per_step * T(cfg_.period_us) * T(1e-6); }
  bool valve_at(uint64_t t_us, bool on) {
    if (n_io_ >= kIoQueue) return false;
    int k = n_io_++;
    while (k > 0 && io_[k - 1].t > t_us) {   // keep sorted by time
      io_[k] = io_[k - 1];
      --k;
    }
    io_[k] = Io{t_us, on};
    return true;
  }

  // ---- one tick: beam input and vacuum reading at now_us. Returns true if a frame was triggered. ----
  bool tick(uint64_t now_us, bool beam_broken, T vacuum_kpa, TriggerEvent& ev) {
    // conveyor
    phase_ += steps_per_tick_;
    const int64_t whole = int64_t(phase_);
    count_ += whole;
    phase_ -= T(whole);
    // valve commands due
    while (n_io_ > 0 && io_[0].t <= now_us) {
      set_valve(io_[0].on, now_us);
      for (int k = 1; k < n_io_; ++k) io_[k - 1] = io_[k];
      --n_io_;
    }
    // vacuum flags
    vacuum_ = vacuum_kpa;
    if (valve_) {
      if (!(flags_ & kGripConfirmed) && !(flags_ & kGripFailed)) {
        if (vacuum_kpa >= cfg_.grip_kpa) flags_ |= kGripConfirmed;
        else if (now_us - t_valve_ > cfg_.grip_window_us) flags_ |= kGripFailed;
      }
      if ((flags_ & kGripConfirmed) && vacuum_kpa < cfg_.dropped_kpa) flags_ |= kDropped;
    } else if (!(flags_ & kReleased) && vacuum_kpa <= cfg_.release_kpa) {
      flags_ |= kReleased;
    }
    // beam and trigger
    if (beam_broken) {
      if (!armed_) {
        armed_ = true;
        next_trigger_ = count_ + cfg_.trigger_steps;
      }
      last_broken_ = count_;
    }
    bool fired = false;
    if (armed_ && count_ >= next_trigger_) {
      ev.frame_id = ++frame_id_;
      ev.conveyor_count = count_;
      ev.t_trigger_us = now_us;
      next_trigger_ += cfg_.trigger_steps;
      fired = true;
    }
    if (armed_ && !beam_broken && count_ - last_broken_ >= cfg_.clear_steps) armed_ = false;
    return fired;
  }

  int64_t conveyor_count() const { return count_; }
  bool valve() const { return valve_; }
  uint8_t vacuum_flags() const { return flags_ | (valve_ ? kValveOn : 0); }
  T vacuum_kpa() const { return vacuum_; }
  uint32_t frame_id() const { return frame_id_; }
  bool armed() const { return armed_; }
  const CellIoConfig<T>& config() const { return cfg_; }

 private:
  struct Io {
    uint64_t t;
    bool on;
  };
  void set_valve(bool on, uint64_t now_us) {
    if (on == valve_) return;
    valve_ = on;
    if (on) {
      t_valve_ = now_us;
      flags_ = 0;   // a new grip attempt
    } else {
      flags_ &= uint8_t(~kReleased);
    }
  }

  CellIoConfig<T> cfg_;
  T steps_per_tick_{0}, phase_{0}, vacuum_{0};
  int64_t count_{0}, next_trigger_{0}, last_broken_{0};
  uint32_t frame_id_{0};
  bool armed_{false}, valve_{false};
  uint64_t t_valve_{0};
  uint8_t flags_{0};
  Io io_[kIoQueue]{};
  int n_io_{0};
};

}  // namespace delta
