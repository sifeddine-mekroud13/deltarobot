// Python bindings for delta_core, so the simulator's MCU emulator and the validation scripts
// run the exact C++ code that will run on the MCU.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <optional>
#include <vector>

#include "delta_core/cell_io.hpp"
#include "delta_core/dynamics.hpp"
#include "delta_core/planner.hpp"
#include "delta_core/kinematics.hpp"
#include "delta_core/mcu.hpp"
#include "delta_core/trajectory.hpp"

namespace py = pybind11;
using namespace delta;
using V = std::array<double, 3>;

static Vec3<double> to(const V& a) { return {a[0], a[1], a[2]}; }
static V from(const Vec3<double>& v) { return {v.x, v.y, v.z}; }

PYBIND11_MODULE(delta_core, m) {
  m.doc() = "Delta robot kinematics and trajectories (C++ core)";

  py::class_<Kinematics<double>>(m, "Kinematics")
      .def(py::init([](double R, double r, double L1, double L2, V phi) {
             return Kinematics<double>(Geometry<double>{R, r, L1, L2, {phi[0], phi[1], phi[2]}});
           }),
           py::arg("R"), py::arg("r"), py::arg("L1"), py::arg("L2"), py::arg("phi"))
      .def("ik",
           [](const Kinematics<double>& k, V x) -> std::optional<V> {
             double th[3];
             if (!k.ik(to(x), th)) return std::nullopt;
             return V{th[0], th[1], th[2]};
           })
      .def("fk",
           [](const Kinematics<double>& k, V th) -> std::optional<V> {
             Vec3<double> x;
             double t[3] = {th[0], th[1], th[2]};
             if (!k.fk(t, x)) return std::nullopt;
             return from(x);
           })
      .def("ik_rates",
           [](const Kinematics<double>& k, V x, V xd, V xdd) -> std::optional<std::array<V, 3>> {
             double th[3], thd[3], thdd[3];
             if (!k.ik_rates(to(x), to(xd), to(xdd), th, thd, thdd)) return std::nullopt;
             return std::array<V, 3>{V{th[0], th[1], th[2]}, V{thd[0], thd[1], thd[2]},
                                     V{thdd[0], thdd[1], thdd[2]}};
           })
      .def("jacobian",
           [](const Kinematics<double>& k, V x, V th) -> std::optional<std::array<V, 3>> {
             Mat3<double> J;
             double t[3] = {th[0], th[1], th[2]};
             if (!k.jacobian(to(x), t, J)) return std::nullopt;
             return std::array<V, 3>{V{J.m[0][0], J.m[0][1], J.m[0][2]}, V{J.m[1][0], J.m[1][1], J.m[1][2]},
                                     V{J.m[2][0], J.m[2][1], J.m[2][2]}};
           })
      .def("elbow", [](const Kinematics<double>& k, int i, double th) { return from(k.elbow(i, th)); });

  py::class_<GateMove<double>>(m, "GateMove")
      .def_property_readonly("p0", [](const GateMove<double>& g) { return from(g.p0()); })
      .def_property_readonly("p1", [](const GateMove<double>& g) { return from(g.p1()); })
      .def_property_readonly("lift", &GateMove<double>::lift)
      .def_property_readonly("v_start", [](const GateMove<double>& g) { return from(g.v_start()); })
      .def_property_readonly("v_end", [](const GateMove<double>& g) { return from(g.v_end()); })
      .def(py::init([](V p0, V p1, double lift, double T, V vt) {
             return GateMove<double>(to(p0), to(p1), lift, T, to(vt));
           }),
           py::arg("p0"), py::arg("p1"), py::arg("lift"), py::arg("duration"),
           py::arg("v_track") = V{0, 0, 0})
      .def(py::init([](V p0, V p1, double lift, double T, V v0, V v1) {
             return GateMove<double>(to(p0), to(p1), lift, T, to(v0), to(v1));
           }),
           py::arg("p0"), py::arg("p1"), py::arg("lift"), py::arg("duration"), py::arg("v_start"),
           py::arg("v_end"))
      .def("duration", &GateMove<double>::duration)
      .def("end_point", [](const GateMove<double>& g) { return from(g.end_point()); })
      .def("eval",
           [](const GateMove<double>& g, double t) {
             auto s = g.eval(t);
             return std::array<V, 3>{from(s.p), from(s.v), from(s.a)};
           })
      .def("peak_accel", &GateMove<double>::peak_accel, py::arg("n") = 2001)
      .def_static(
          "plan",
          [](V p0, V target, double lift, double a_max, V v0, V v1) {
            return GateMove<double>::plan(to(p0), to(target), lift, a_max, to(v0), to(v1));
          },
          py::arg("p0"), py::arg("target"), py::arg("lift"), py::arg("a_max"),
          py::arg("v_start") = V{0, 0, 0}, py::arg("v_end") = V{0, 0, 0})
      .def_static("duration_for_accel", &GateMove<double>::duration_for_accel, py::arg("D"),
                  py::arg("H"), py::arg("a_max"), py::arg("n") = 801);

  py::class_<ZVShaper<double>>(m, "ZVShaper")
      .def_static("design", &ZVShaper<double>::design)
      .def_readonly("A1", &ZVShaper<double>::A1)
      .def_readonly("A2", &ZVShaper<double>::A2)
      .def_readonly("t2", &ZVShaper<double>::t2);

  // ---- MCU motion loop (mcu.hpp) ----
  using Cmd = MoveCommand<double>;
  using Cfg = McuConfig<double>;
  using M = Mcu<double>;
  py::enum_<Reject>(m, "Reject")
      .value("Ok", Reject::Ok).value("QueueFull", Reject::QueueFull).value("Faulted", Reject::Faulted)
      .value("StartInPast", Reject::StartInPast).value("Overlap", Reject::Overlap)
      .value("Discontinuous", Reject::Discontinuous).value("Unreachable", Reject::Unreachable)
      .value("JointLimit", Reject::JointLimit);
  py::enum_<Fault>(m, "Fault")
      .value("None_", Fault::None).value("FollowingError", Fault::FollowingError).value("IkFailure", Fault::IkFailure);

  py::class_<Cmd>(m, "MoveCommand")
      .def(py::init([](uint32_t id, uint64_t t_start_us, const GateMove<double>& g) {
             Cmd c;
             c.id = id;
             c.t_start_us = t_start_us;
             c.p0 = g.p0();
             c.p1 = g.p1();
             c.lift = g.lift();
             c.duration = g.duration();
             c.v_start = g.v_start();
             c.v_end = g.v_end();
             return c;
           }),
           py::arg("id"), py::arg("t_start_us"), py::arg("move"))
      .def_readwrite("id", &Cmd::id)
      .def_readwrite("t_start_us", &Cmd::t_start_us)
      .def_readwrite("duration", &Cmd::duration)
      .def_readwrite("lift", &Cmd::lift)
      .def_property_readonly("p0", [](const Cmd& c) { return from(c.p0); })
      .def_property_readonly("p1", [](const Cmd& c) { return from(c.p1); })
      .def_property_readonly("v_start", [](const Cmd& c) { return from(c.v_start); })
      .def_property_readonly("v_end", [](const Cmd& c) { return from(c.v_end); })
      .def("t_end_us", &Cmd::t_end_us)
      .def("move", &Cmd::move);

  py::class_<Cfg>(m, "McuConfig")
      .def(py::init([](double R, double r, double L1, double L2, V phi, double theta_min, double theta_max,
                       V theta_zero, double steps_per_rad, double following_error_stop, int encoder_counts,
                       V encoder_zero, uint32_t period_us, bool shaper_on, double shaper_f, double shaper_zeta) {
             Cfg c;
             c.geometry = Geometry<double>{R, r, L1, L2, {phi[0], phi[1], phi[2]}};
             c.theta_min = theta_min;
             c.theta_max = theta_max;
             for (int i = 0; i < 3; ++i) {
               c.theta_zero[i] = theta_zero[i];
               c.encoder_zero[i] = encoder_zero[i];
             }
             c.steps_per_rad = steps_per_rad;
             c.following_error_stop = following_error_stop;
             c.encoder_counts = encoder_counts;
             c.period_us = period_us;
             c.shaper_on = shaper_on;
             if (shaper_on) c.shaper = ZVShaper<double>::design(shaper_f, shaper_zeta);
             return c;
           }),
           py::arg("R"), py::arg("r"), py::arg("L1"), py::arg("L2"), py::arg("phi"), py::arg("theta_min"),
           py::arg("theta_max"), py::arg("theta_zero"), py::arg("steps_per_rad"), py::arg("following_error_stop"),
           py::arg("encoder_counts"), py::arg("encoder_zero"), py::arg("period_us"), py::arg("shaper_on"),
           py::arg("shaper_f") = 0.0, py::arg("shaper_zeta") = 0.0)
      .def_readonly("steps_per_rad", &Cfg::steps_per_rad)
      .def_readonly("period_us", &Cfg::period_us)
      .def_readonly("shaper_on", &Cfg::shaper_on)
      .def_property_readonly("shaper", [](const Cfg& c) { return c.shaper; });

  py::class_<TickOut<double>>(m, "TickOut")
      .def_property_readonly("steps", [](const TickOut<double>& o) { return std::array<int32_t, 3>{o.steps[0], o.steps[1], o.steps[2]}; })
      .def_property_readonly("steps_frac", [](const TickOut<double>& o) { return V{o.steps_frac[0], o.steps_frac[1], o.steps_frac[2]}; })
      .def_property_readonly("p_cmd", [](const TickOut<double>& o) { return from(o.p_cmd); })
      .def_property_readonly("theta_cmd", [](const TickOut<double>& o) { return V{o.theta_cmd[0], o.theta_cmd[1], o.theta_cmd[2]}; })
      .def_property_readonly("theta_enc", [](const TickOut<double>& o) { return V{o.theta_enc[0], o.theta_enc[1], o.theta_enc[2]}; })
      .def_property_readonly("following_error", [](const TickOut<double>& o) {
        return V{o.following_error[0], o.following_error[1], o.following_error[2]};
      })
      .def_readonly("active_id", &TickOut<double>::active_id)
      .def_readonly("fault", &TickOut<double>::fault);

  py::class_<M>(m, "Mcu")
      .def(py::init([](const Cfg& c, V home) { return M(c, to(home)); }), py::arg("config"), py::arg("home"))
      .def("push", &M::push, py::arg("cmd"), py::arg("now_us"))
      .def("tick", [](M& mcu, uint64_t now, std::array<int32_t, 3> enc) { return mcu.tick(now, enc.data()); })
      .def("waiting", &M::waiting)
      .def("fault", &M::fault)
      .def("stop", &M::stop)
      .def("clear_fault", [](M& mcu, V p) { mcu.clear_fault(to(p)); })
      .def("steps", [](const M& mcu) { return std::array<int32_t, 3>{mcu.steps()[0], mcu.steps()[1], mcu.steps()[2]}; })
      .def("path", [](const M& mcu, uint64_t t) {
        uint32_t id;
        const auto p = mcu.path(t, id);
        return py::make_tuple(from(p), id);
      })
      .def("to_steps", &M::to_steps)
      .def("from_steps", &M::from_steps)
      .def("encoder_angle", &M::encoder_angle)
      .def_property_readonly("config", &M::config);

  // ---- dynamics and per-move acceleration sizing (dynamics.hpp) ----
  using MM = MassModel<double>;
  using DL = DriveLimit<double>;
  py::class_<MM>(m, "MassModel")
      .def(py::init<>())
      .def_readwrite("m_platform", &MM::m_platform).def_readwrite("m_rod_bar", &MM::m_rod_bar)
      .def_readwrite("m_rod_end", &MM::m_rod_end).def_readwrite("I_arm", &MM::I_arm)
      .def_readwrite("arm_mx", &MM::arm_mx).def_readwrite("arm_mz", &MM::arm_mz)
      .def_readwrite("J_armature", &MM::J_armature).def_readwrite("gear", &MM::gear)
      .def_readwrite("ratio", &MM::ratio).def_readwrite("damping", &MM::damping)
      .def_readwrite("friction", &MM::friction).def_readwrite("g", &MM::g);
  py::class_<DL>(m, "DriveLimit")
      .def(py::init<>())
      .def_readwrite("kt", &DL::kt).def_readwrite("i_peak", &DL::i_peak).def_readwrite("R", &DL::R)
      .def_readwrite("L", &DL::L).def_readwrite("vbus", &DL::vbus).def_readwrite("pole_pairs", &DL::pole_pairs)
      .def_readwrite("margin", &DL::margin)
      .def("pullout", &DL::pullout);
  m.def("motor_torque", [](const Kinematics<double>& k, const MM& mm, double payload, V x, V xd, V xdd)
            -> std::optional<std::array<V, 2>> {
          double tm[3], wm[3];
          if (!motor_torque(k, mm, payload, to(x), to(xd), to(xdd), tm, wm)) return std::nullopt;
          return std::array<V, 2>{V{tm[0], tm[1], tm[2]}, V{wm[0], wm[1], wm[2]}};
        });
  m.def("drive_use", [](const GateMove<double>& g, const Kinematics<double>& k, const MM& mm, const DL& d,
                        double payload, int n) { return drive_use(g, k, mm, d, payload, n); },
        py::arg("move"), py::arg("kin"), py::arg("mass"), py::arg("drive"), py::arg("payload"), py::arg("n") = 101);
  m.def("size_move",
        [](V p0, V target, double lift, double a_max, V v0, V v1, const Kinematics<double>& k, const MM& mm,
           const DL& d, double payload) {
          double a_used;
          auto g = size_move(to(p0), to(target), lift, a_max, to(v0), to(v1), k, mm, d, payload, a_used);
          return py::make_tuple(g, a_used);
        },
        py::arg("p0"), py::arg("target"), py::arg("lift"), py::arg("a_max"), py::arg("v_start"), py::arg("v_end"),
        py::arg("kin"), py::arg("mass"), py::arg("drive"), py::arg("payload"));

  // ---- MCU cell I/O (cell_io.hpp) ----
  using CIO = CellIo<double>;
  using CIOC = CellIoConfig<double>;
  py::class_<TriggerEvent>(m, "TriggerEvent")
      .def(py::init<>())
      .def_readwrite("frame_id", &TriggerEvent::frame_id)
      .def_readwrite("conveyor_count", &TriggerEvent::conveyor_count)
      .def_readwrite("t_trigger_us", &TriggerEvent::t_trigger_us);
  py::class_<CIOC>(m, "CellIoConfig")
      .def(py::init<>())
      .def_readwrite("mm_per_step", &CIOC::mm_per_step).def_readwrite("trigger_steps", &CIOC::trigger_steps)
      .def_readwrite("clear_steps", &CIOC::clear_steps).def_readwrite("grip_kpa", &CIOC::grip_kpa)
      .def_readwrite("release_kpa", &CIOC::release_kpa).def_readwrite("dropped_kpa", &CIOC::dropped_kpa)
      .def_readwrite("grip_window_us", &CIOC::grip_window_us).def_readwrite("period_us", &CIOC::period_us);
  m.attr("VALVE_ON") = int(kValveOn);
  m.attr("GRIP_CONFIRMED") = int(kGripConfirmed);
  m.attr("GRIP_FAILED") = int(kGripFailed);
  m.attr("RELEASED") = int(kReleased);
  m.attr("DROPPED") = int(kDropped);
  py::class_<CIO>(m, "CellIo")
      .def(py::init<const CIOC&>())
      .def("set_conveyor_speed", &CIO::set_conveyor_speed)
      .def("valve_at", &CIO::valve_at)
      .def("tick", [](CIO& io, uint64_t now, bool beam, double kpa) -> std::optional<TriggerEvent> {
        TriggerEvent ev;
        if (io.tick(now, beam, kpa, ev)) return ev;
        return std::nullopt;
      })
      .def("conveyor_count", &CIO::conveyor_count)
      .def("valve", &CIO::valve)
      .def("vacuum_flags", &CIO::vacuum_flags)
      .def("frame_id", &CIO::frame_id)
      .def("armed", &CIO::armed);

  // ---- pick planner (planner.hpp) ----
  using PC = PlannerConfig<double>;
  using PL = Planner<double>;
  using PE = PickEvent<double>;
  py::enum_<PickReason>(m, "PickReason")
      .value("Placed", PickReason::Placed).value("TooLate", PickReason::TooLate)
      .value("GripFailed", PickReason::GripFailed).value("Dropped", PickReason::Dropped)
      .value("Unreachable", PickReason::Unreachable);
  py::class_<PC>(m, "PlannerConfig")
      .def(py::init([](double R, double r, double L1, double L2, V phi) {
             PC c;
             c.geometry = Geometry<double>{R, r, L1, L2, {phi[0], phi[1], phi[2]}};
             return c;
           }),
           py::arg("R"), py::arg("r"), py::arg("L1"), py::arg("L2"), py::arg("phi"))
      .def_readwrite("pick_z", &PC::pick_z).def_readwrite("place_z", &PC::place_z).def_readwrite("lift", &PC::lift)
      .def_readwrite("dwell", &PC::dwell).def_readwrite("a_max", &PC::a_max)
      .def_readwrite("window_x0", &PC::window_x0).def_readwrite("window_x1", &PC::window_x1)
      .def_readwrite("X0", &PC::X0).def_readwrite("Y0", &PC::Y0).def_readwrite("mm_per_step", &PC::mm_per_step)
      .def_readwrite("belt_speed", &PC::belt_speed).def_readwrite("lead_us", &PC::lead_us)
      .def_readwrite("grip_wait_us", &PC::grip_wait_us).def_readwrite("period_us", &PC::period_us)
      .def_readwrite("max_retries", &PC::max_retries).def_readwrite("sizing", &PC::sizing)
      .def_readwrite("tracking", &PC::tracking)
      .def_readwrite("mass", &PC::mass).def_readwrite("drive", &PC::drive).def_readwrite("payload", &PC::payload)
      .def("set_bin", [](PC& c, int i, V p) { c.bins[i] = to(p); })
      .def("set_park", [](PC& c, V p) { c.park = to(p); });
  py::class_<PE>(m, "PickEvent")
      .def_readonly("track_id", &PE::track_id).def_readonly("bin", &PE::bin)
      .def_readonly("grip_confirmed", &PE::grip_confirmed).def_readonly("success", &PE::success)
      .def_readonly("reason", &PE::reason).def_readonly("attempts", &PE::attempts)
      .def_readonly("t_pick_us", &PE::t_pick_us).def_readonly("t_done_us", &PE::t_done_us)
      .def_readonly("cycle_time_s", &PE::cycle_time_s).def_readonly("x_pick", &PE::x_pick)
      .def_readonly("y_pick", &PE::y_pick);
  py::class_<PL>(m, "Planner")
      .def(py::init([](const PC& c, V start) { return PL(c, to(start)); }))
      .def("add", [](PL& p, uint32_t id, double x_c_mm, double y_c_mm, int64_t ref, int bin, uint64_t t_us) {
        CapIn<double> c;
        c.track_id = id;
        c.x_c_mm = x_c_mm;
        c.y_c_mm = y_c_mm;
        c.conveyor_ref = ref;
        c.bin = uint8_t(bin);
        c.t_received_us = t_us;
        p.add(c);
      })
      .def("pending", &PL::pending)
      .def("target", &PL::target)
      .def("phase", &PL::phase)
      .def("belt_rate", &PL::belt_rate)
      .def("update", [](PL& p, uint64_t t_us, int64_t count, int flags, bool fault) {
        McuView v;
        v.t_us = t_us;
        v.conveyor_count = count;
        v.vacuum_flags = uint8_t(flags);
        v.fault = fault;
        std::vector<MoveCommand<double>> moves;
        std::vector<IoCommand> io;
        std::vector<PE> ev;
        p.update(v, moves, io, ev);
        std::vector<std::pair<uint64_t, bool>> io_out;
        for (const auto& c : io) io_out.emplace_back(c.t_us, c.valve);
        return py::make_tuple(moves, io_out, ev);
      });
}
