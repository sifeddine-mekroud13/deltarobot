// motion node (ROS 2 structure doc 2): CapDecisions -> robot frame, pick order, MoveCommands and valve
// IoCommands to the MCU (or the sim), PickEvents and Faults out. The planning itself is
// core/include/delta_core/planner.hpp, the same code the no-ROS task runs; this node only moves messages.
//
// Clock: everything the planner sees is on the MCU clock (McuState.t_mcu). Header stamps are PC time
// (sim time under use_sim_time). PC time of an MCU instant = t_mcu + McuState.mcu_to_pc_offset_us.
//
// Parameters: the PlannerConfig, flattened (delta_sim_py/ros_params.py writes them from robot.yaml, the MJCF
// and the run options), plus sim_sync: in the sim, acknowledge every McuState and decision on /sim/sync/motion
// so the sim can step in lockstep with this node (the real MCU does not wait).
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "delta_core/planner.hpp"
#include "delta_interfaces/msg/cap_decision.hpp"
#include "delta_interfaces/msg/fault.hpp"
#include "delta_interfaces/msg/io_command.hpp"
#include "delta_interfaces/msg/mcu_state.hpp"
#include "delta_interfaces/msg/move_command.hpp"
#include "delta_interfaces/msg/pick_event.hpp"
#include "delta_interfaces/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "std_msgs/msg/u_int64_multi_array.hpp"

using delta_interfaces::msg::CapDecision;
using delta_interfaces::msg::Fault;
using delta_interfaces::msg::IoCommand;
using delta_interfaces::msg::McuState;
using delta_interfaces::msg::MoveCommand;
using delta_interfaces::msg::PickEvent;
using delta_interfaces::srv::SetMode;
using Planner = delta::Planner<double>;
using Config = delta::PlannerConfig<double>;

namespace {

void to_array(const delta::Vec3<double>& v, std::array<double, 3>& a) {
  a[0] = v.x;
  a[1] = v.y;
  a[2] = v.z;
}

}  // namespace

class MotionNode : public rclcpp::Node {
 public:
  MotionNode() : Node("motion") {
    cfg_ = read_config();
    const auto start = declare_parameter<std::vector<double>>("start");
    planner_ = std::make_unique<Planner>(cfg_, delta::Vec3<double>{start.at(0), start.at(1), start.at(2)});
    sim_sync_ = declare_parameter<bool>("sim_sync", false);

    const auto reliable = rclcpp::QoS(10).reliable();
    cmd_pub_ = create_publisher<MoveCommand>("/mcu/command", rclcpp::QoS(50).reliable());
    io_pub_ = create_publisher<IoCommand>("/mcu/io", rclcpp::QoS(50).reliable());
    event_pub_ = create_publisher<PickEvent>("/cell/events", rclcpp::QoS(50).reliable());
    fault_pub_ = create_publisher<Fault>("/cell/faults", rclcpp::QoS(50).reliable());
    target_pub_ = create_publisher<std_msgs::msg::UInt32>("/motion/target", reliable);   // debug: the overlay's line
    if (sim_sync_)
      sync_pub_ = create_publisher<std_msgs::msg::UInt64MultiArray>("/sim/sync/motion", rclcpp::QoS(50).reliable());
    // a sim in lockstep must not lose a state; the real MCU stream is best effort (structure doc 3)
    const auto state_qos = sim_sync_ ? rclcpp::QoS(10).reliable() : rclcpp::QoS(10).best_effort();
    state_sub_ = create_subscription<McuState>("/mcu/state", state_qos,
                                               [this](McuState::ConstSharedPtr m) { on_state(*m); });
    decision_sub_ = create_subscription<CapDecision>("/perception/decisions", rclcpp::QoS(50).reliable(),
                                                     [this](CapDecision::ConstSharedPtr d) { on_decision(*d); });
    mode_srv_ = create_service<SetMode>(
        "/motion/set_mode", [this](const SetMode::Request::SharedPtr rq, SetMode::Response::SharedPtr rs) {
          set_mode(*rq, *rs);
        });
    RCLCPP_INFO(get_logger(), "motion: a_max %.1f m/s^2, window %.0f..%.0f mm, tracking %s, sim_sync %s", cfg_.a_max,
                cfg_.window_x0 * 1e3, cfg_.window_x1 * 1e3, cfg_.tracking ? "on" : "off", sim_sync_ ? "on" : "off");
  }

 private:
  Config read_config() {
    Config c;
    auto d = [this](const std::string& n) { return declare_parameter<double>(n); };
    auto v = [this](const std::string& n) { return declare_parameter<std::vector<double>>(n); };
    auto i = [this](const std::string& n) { return declare_parameter<int64_t>(n); };
    auto b = [this](const std::string& n) { return declare_parameter<bool>(n); };
    const auto phi = v("geometry_phi");
    c.geometry = delta::Geometry<double>{d("geometry_R"), d("geometry_r"), d("geometry_L1"), d("geometry_L2"),
                                         {phi.at(0), phi.at(1), phi.at(2)}};
    c.pick_z = d("pick_z");
    c.place_z = d("place_z");
    c.lift = d("lift");
    c.dwell = d("dwell");
    c.a_max = d("a_max");
    const auto bins = v("bins");
    for (int k = 0; k < 4; ++k) c.bins[k] = delta::Vec3<double>{bins.at(3 * k), bins.at(3 * k + 1), bins.at(3 * k + 2)};
    c.window_x0 = d("window_x0");
    c.window_x1 = d("window_x1");
    c.X0 = d("X0");
    c.Y0 = d("Y0");
    c.mm_per_step = d("mm_per_step");
    c.belt_speed = d("belt_speed");
    c.lead_us = uint32_t(i("lead_us"));
    c.grip_wait_us = uint32_t(i("grip_wait_us"));
    c.period_us = uint32_t(i("period_us"));
    c.max_retries = int(i("max_retries"));
    c.tracking = b("tracking");
    c.sizing = b("sizing");
    const auto park = v("park");
    c.park = delta::Vec3<double>{park.at(0), park.at(1), park.at(2)};
    c.mass.m_platform = d("mass_m_platform");
    c.mass.m_rod_bar = d("mass_m_rod_bar");
    c.mass.m_rod_end = d("mass_m_rod_end");
    c.mass.I_arm = d("mass_I_arm");
    c.mass.arm_mx = d("mass_arm_mx");
    c.mass.arm_mz = d("mass_arm_mz");
    c.mass.J_armature = d("mass_J_armature");
    c.mass.gear = d("mass_gear");
    c.mass.ratio = d("mass_ratio");
    c.mass.damping = d("mass_damping");
    c.mass.friction = d("mass_friction");
    c.mass.g = d("mass_g");
    c.drive.kt = d("drive_kt");
    c.drive.i_peak = d("drive_i_peak");
    c.drive.R = d("drive_R");
    c.drive.L = d("drive_L");
    c.drive.vbus = d("drive_vbus");
    c.drive.pole_pairs = int(i("drive_pole_pairs"));
    c.drive.margin = d("drive_margin");
    c.payload = d("payload");
    return c;
  }

  void on_decision(const CapDecision& m) {
    delta::CapIn<double> c;
    c.track_id = m.track_id;
    c.x_c_mm = m.x_c;
    c.y_c_mm = m.y_c;
    c.conveyor_ref = m.conveyor_ref;
    c.bin = m.bin;
    c.t_received_us = t_mcu_;
    ++decisions_;
    decision_pc_us_[m.track_id] = m.t_decision_pc;
    if (mode_ == SetMode::Request::MODE_STOP) {
      RCLCPP_WARN(get_logger(), "stopped: decision for track %u dropped", m.track_id);
    } else if (mode_ == SetMode::Request::MODE_PAUSE) {
      held_.push_back(c);   // planned once the mode is RUN again (if still reachable)
    } else {
      planner_->add(c);
    }
    ack();
  }

  void on_state(const McuState& s) {
    t_mcu_ = s.t_mcu;
    offset_us_ = s.mcu_to_pc_offset_us;
    if (s.fault != McuState::FAULT_NONE && !latched_) {
      latched_ = true;   // STOP fault: the cell stays stopped until RESET_FAULT
      fault(Fault::SEVERITY_STOP, s.fault, "MCU fault " + std::to_string(s.fault) + ": motion stopped", s.t_mcu);
    }
    delta::McuView v;
    v.t_us = s.t_mcu;
    v.conveyor_count = s.conveyor_count;
    v.vacuum_flags = s.vacuum_flags;
    v.fault = latched_ || mode_ == SetMode::Request::MODE_STOP;
    moves_.clear();
    io_.clear();
    events_.clear();
    planner_->update(v, moves_, io_, events_);
    for (const auto& mv : moves_) {
      MoveCommand m;
      m.id = mv.id;
      m.t_start_mcu = mv.t_start_us;
      to_array(mv.p0, m.p0);
      to_array(mv.p1, m.p1);
      m.duration = float(mv.duration);
      m.lift = float(mv.lift);
      to_array(mv.v_start, m.v_start);
      to_array(mv.v_end, m.v_end);
      cmd_pub_->publish(m);
      ++moves_sent_;
    }
    for (const auto& c : io_) {
      IoCommand m;
      m.t_apply_mcu = c.t_us;
      m.target = IoCommand::TARGET_VALVE;
      m.on = c.valve;
      io_pub_->publish(m);
      ++io_sent_;
    }
    for (const auto& e : events_) publish_event(e);
    const uint32_t target = planner_->target();
    if (target != last_target_) {
      std_msgs::msg::UInt32 t;
      t.data = target;
      target_pub_->publish(t);
      last_target_ = target;
    }
    ack();
  }

  void publish_event(const delta::PickEvent<double>& e) {
    PickEvent m;
    m.header.stamp = now();
    m.header.frame_id = "robot";
    m.track_id = e.track_id;
    m.bin = e.bin;
    m.grip_confirmed = e.grip_confirmed;
    m.success = e.success;
    m.reason = uint8_t(e.reason);
    m.attempts = uint8_t(e.attempts);
    m.t_pick_mcu = e.t_pick_us;
    m.cycle_time = float(e.cycle_time_s);
    const auto it = decision_pc_us_.find(e.track_id);
    if (it != decision_pc_us_.end() && e.t_pick_us > 0)
      m.latency = float((double(int64_t(e.t_pick_us) + offset_us_) - double(it->second)) * 1e-6);
    m.pick_xy = {e.x_pick, e.y_pick};
    switch (e.reason) {
      case delta::PickReason::Placed: break;
      case delta::PickReason::TooLate: m.error = "intercept past the pick window"; break;
      case delta::PickReason::Unreachable: m.error = "outside the workspace"; break;
      case delta::PickReason::GripFailed:
        m.error = "no grip after the retry";
        fault(Fault::SEVERITY_INFO, Fault::CODE_GRIP_FAILED, "track " + std::to_string(e.track_id) + ": " + m.error,
              e.t_done_us);
        break;
      case delta::PickReason::Dropped:
        m.error = "vacuum lost during the transfer";
        fault(Fault::SEVERITY_WARN, Fault::CODE_CAP_DROPPED, "track " + std::to_string(e.track_id) + ": " + m.error,
              e.t_done_us);
        break;
    }
    event_pub_->publish(m);
  }

  void fault(uint8_t severity, uint16_t code, const std::string& text, uint64_t t_mcu) {
    Fault f;
    f.header.stamp = now();
    f.source = get_name();
    f.severity = severity;
    f.code = code;
    f.text = text;
    f.t_mcu = t_mcu;
    fault_pub_->publish(f);
    if (severity == Fault::SEVERITY_STOP) RCLCPP_ERROR(get_logger(), "%s", text.c_str());
  }

  void set_mode(const SetMode::Request& rq, SetMode::Response& rs) {
    switch (rq.mode) {
      case SetMode::Request::MODE_RUN:
      case SetMode::Request::MODE_PAUSE:   // the caps already queued are finished, new decisions held
      case SetMode::Request::MODE_STOP:
        if (latched_ && rq.mode == SetMode::Request::MODE_RUN) {
          rs.ok = false;
          rs.message = "a STOP fault is latched: RESET_FAULT first";
          return;
        }
        mode_ = rq.mode;
        if (mode_ == SetMode::Request::MODE_RUN)
          for (const auto& c : held_) planner_->add(c);
        if (mode_ != SetMode::Request::MODE_PAUSE) held_.clear();
        rs.ok = true;
        rs.message = rq.mode == SetMode::Request::MODE_STOP ? "stopped: no further commands" : "ok";
        if (rq.mode == SetMode::Request::MODE_PAUSE) rs.message = "paused: queued caps are finished, new ones held";
        return;
      case SetMode::Request::MODE_RESET_FAULT:
        latched_ = false;
        mode_ = SetMode::Request::MODE_STOP;
        rs.ok = true;
        rs.message = "fault cleared; the cell stays stopped until RUN";
        return;
      case SetMode::Request::MODE_HOME:
        rs.ok = false;
        rs.message = "HOME is the MCU homing routine (encoders); not available in the sim";
        return;
      default:
        rs.ok = false;
        rs.message = "unknown mode";
    }
  }

  void ack() {
    if (!sim_sync_) return;
    std_msgs::msg::UInt64MultiArray a;
    a.data = {t_mcu_, moves_sent_, io_sent_, decisions_};
    sync_pub_->publish(a);
  }

  Config cfg_;
  std::unique_ptr<Planner> planner_;
  bool sim_sync_{false}, latched_{false};
  uint8_t mode_{SetMode::Request::MODE_RUN};
  uint64_t t_mcu_{0}, moves_sent_{0}, io_sent_{0}, decisions_{0};
  int64_t offset_us_{0};
  uint32_t last_target_{0};
  std::map<uint32_t, uint64_t> decision_pc_us_;
  std::vector<delta::CapIn<double>> held_;
  std::vector<delta::MoveCommand<double>> moves_;
  std::vector<delta::IoCommand> io_;
  std::vector<delta::PickEvent<double>> events_;
  rclcpp::Publisher<MoveCommand>::SharedPtr cmd_pub_;
  rclcpp::Publisher<IoCommand>::SharedPtr io_pub_;
  rclcpp::Publisher<PickEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<Fault>::SharedPtr fault_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64MultiArray>::SharedPtr sync_pub_;
  rclcpp::Subscription<McuState>::SharedPtr state_sub_;
  rclcpp::Subscription<CapDecision>::SharedPtr decision_sub_;
  rclcpp::Service<SetMode>::SharedPtr mode_srv_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotionNode>());
  rclcpp::shutdown();
  return 0;
}
