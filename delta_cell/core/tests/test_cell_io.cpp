// Unit tests for delta_core/cell_io.hpp: conveyor counter, camera trigger, valve, vacuum flags.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "delta_core/cell_io.hpp"

using namespace delta;

static int failures = 0;
#define CHECK(c, what)                \
  do {                                \
    if (!(c)) {                       \
      std::printf("FAIL %s\n", what); \
      ++failures;                     \
    }                                 \
  } while (0)

int main() {
  CellIoConfig<double> c;
  c.mm_per_step = 0.00982;
  c.trigger_steps = 4073;
  c.clear_steps = 20367;
  // 1. conveyor: 26.7 mm/s for 10 s
  {
    CellIo<double> io(c);
    io.set_conveyor_speed(26.7);
    TriggerEvent ev;
    for (uint64_t t = 0; t < 10000000; t += 1000) io.tick(t, false, 0, ev);
    CHECK(std::llabs(io.conveyor_count() - 27189) <= 1, "10 s at 26.7 mm/s = 27189 steps");
    CHECK(io.frame_id() == 0, "no beam, no frame");
  }
  // 2. trigger: beam broken for 1 s, then clear
  {
    CellIo<double> io(c);
    io.set_conveyor_speed(26.7);
    TriggerEvent ev;
    std::vector<TriggerEvent> frames;
    int64_t armed_at = -1;
    for (uint64_t t = 0; t < 20000000; t += 1000) {
      const bool beam = t >= 1000000 && t < 2000000;
      if (io.tick(t, beam, 0, ev)) frames.push_back(ev);
      if (beam && armed_at < 0) armed_at = io.conveyor_count();
    }
    CHECK(!frames.empty() && frames[0].conveyor_count - armed_at >= 4073 && frames[0].conveyor_count - armed_at <= 4076,
          "first frame 40 mm after the beam break");
    bool spacing = true, ids = true;
    for (size_t k = 1; k < frames.size(); ++k) {
      const int64_t d = frames[k].conveyor_count - frames[k - 1].conveyor_count;
      spacing &= d >= 4073 && d <= 4076;
      ids &= frames[k].frame_id == frames[k - 1].frame_id + 1;
    }
    CHECK(spacing, "one frame every 40 mm");
    CHECK(ids, "frame_id +1 per frame");
    // beam clear at 2 s (count ~5438); armed until 200 mm (20367 steps) later -> about 25805
    CHECK(frames.back().conveyor_count <= 5438 + 20367 + 4076 && frames.back().conveyor_count >= 5438 + 20367 - 4076,
          "stops after 200 mm of clear belt");
    CHECK(!io.armed(), "disarmed");
    CHECK(frames[0].t_trigger_us > 1000000, "time latched");
  }
  // 3. valve and vacuum
  {
    CellIo<double> io(c);
    TriggerEvent ev;
    io.valve_at(10000, true);
    io.valve_at(200000, false);
    double kpa = 0;
    bool confirmed_at_right_time = false;
    for (uint64_t t = 0; t < 400000; t += 1000) {
      kpa = io.valve() ? std::fmin(50.0, kpa + 1.5) : std::fmax(0.0, kpa - 5.0);   // ~20 ms to 30 kPa
      io.tick(t, false, kpa, ev);
      if (t == 9000) CHECK(!io.valve(), "valve not yet open");
      if (t == 10000) CHECK(io.valve(), "valve opens at its time");
      if ((io.vacuum_flags() & kGripConfirmed) && !confirmed_at_right_time) confirmed_at_right_time = t > 10000 && t < 40000;
    }
    CHECK(confirmed_at_right_time, "grip confirmed within the window");
    CHECK(io.vacuum_flags() & kReleased, "released after the valve closed");
    CHECK(!(io.vacuum_flags() & kDropped), "not dropped");
    // no seal: vacuum stays low -> grip failed after 30 ms
    CellIo<double> io2(c);
    io2.valve_at(0, true);
    for (uint64_t t = 0; t < 50000; t += 1000) io2.tick(t, false, 2.0, ev);
    CHECK((io2.vacuum_flags() & kGripFailed) && !(io2.vacuum_flags() & kGripConfirmed), "grip failed without a seal");
    // dropped: confirmed, then the vacuum falls with the valve still open
    CellIo<double> io3(c);
    io3.valve_at(0, true);
    for (uint64_t t = 0; t < 100000; t += 1000) io3.tick(t, false, t < 60000 ? 45.0 : 8.0, ev);
    CHECK(io3.vacuum_flags() & kDropped, "dropped cap detected");
  }
  if (failures == 0) std::printf("all cell_io tests passed\n");
  return failures == 0 ? 0 : 1;
}
