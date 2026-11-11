"""perception node, perception:=model. PLACEHOLDER: the AI team's model is not delivered yet, so this node
publishes no observations and no decisions (the robot then picks nothing). It keeps the topics of the AI sheet
and the structure doc so the AI team only replaces the inside of on_trigger():
  in:  /mcu/trigger (TriggerEvent), the camera (in the sim: /sim/camera/image, stamp = t_trigger_mcu)
  out: /perception/observations (CapObservationArray), /perception/decisions (CapDecision)
In the sim (sim_sync) it acknowledges every frame on /sim/sync/perception so the sim does not wait for it.
"""
import signal
import sys

import rclpy
import rclpy.executors
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from delta_interfaces.msg import CapDecision, CapObservationArray, TriggerEvent
from std_msgs.msg import UInt64MultiArray


def reliable(depth=10):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)


class Placeholder(Node):
    def __init__(self):
        super().__init__("perception")
        self.declare_parameter("run_dir", "")
        self.sync = self.declare_parameter("sim_sync", True).value
        self.p_obs = self.create_publisher(CapObservationArray, "/perception/observations", reliable(10))
        self.p_dec = self.create_publisher(CapDecision, "/perception/decisions", reliable(50))
        self.p_sync = self.create_publisher(UInt64MultiArray, "/sim/sync/perception", reliable(50))
        self.create_subscription(TriggerEvent, "/mcu/trigger", self.on_trigger, reliable(10))
        self.started = False
        self.ready = self.create_timer(0.2, self.say_ready, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().warn("perception=model: the AI team's model is not available yet; "
                               "this placeholder publishes nothing")

    def say_ready(self):
        if self.started:
            self.ready.cancel()
        elif self.sync:
            self.p_sync.publish(UInt64MultiArray(data=[0, 0, 0, 0]))

    def on_trigger(self, m):
        self.started = True
        if self.sync:
            self.p_sync.publish(UInt64MultiArray(data=[int(m.frame_id), int(m.t_trigger_mcu), 0, 0]))



def _first_sigint(signum, frame):
    """Ctrl+C: the terminal and then the launch each send SIGINT. Stop on the first, ignore the next ones so
    the node can finish its cleanup (viewer, summary, files)."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt

def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    signal.signal(signal.SIGINT, _first_sigint)
    node = Placeholder()
    try:
        while rclpy.ok():                    # short slices: Ctrl+C is handled within 0.2 s
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # the launch sends a second one during cleanup
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
