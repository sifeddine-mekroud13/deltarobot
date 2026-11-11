"""camera_window node (sim only, not headless): the live overhead view with what the robot receives drawn on it
(delta_perception_sim.overlay, the same drawing as the no-ROS demo). Everything comes from topics:
/sim/camera/live (image), /perception/observations, /perception/decisions, /mcu/state (conveyor count, cup position
from the encoder angles), /motion/target (the cap the robot is going for), /sim/counters (ground truth).
Close the window or press q to hide it (the run goes on).
"""
import json
import os
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
import rclpy.clock
import rclpy.executors
import yaml
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from delta_interfaces.msg import CapDecision, CapObservationArray, McuState
from sensor_msgs.msg import Image
from std_msgs.msg import String, UInt32

from delta_sim_py import config as C
from delta_sim_py.robot import Robot

WINDOW = "delta cell camera"
REFRESH_S = 0.1        # wall clock


def reliable(depth=10):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)


class CameraWindow(Node):
    def __init__(self):
        super().__init__("camera_window")
        run = self.declare_parameter("run_dir", "").value
        self.o = C.resolve([f"from={os.path.join(run, 'config_resolved.yaml')}"])
        from delta_perception_sim.frames import Calibration, FrameC
        from delta_perception_sim.overlay import Overlay
        self.robot = Robot.from_yaml()
        fc = FrameC(self.robot.cfg)
        path = os.path.join(run, "camera.yaml")
        t_end = time.monotonic() + 120
        while not os.path.isfile(path) and time.monotonic() < t_end:
            time.sleep(0.1)
        cal = Calibration(yaml.safe_load(open(path)), fc)
        self.ov = Overlay(cal, fc, self.robot.cfg, self.o["colours"])
        self.img = None
        self.obs, self.obs_count = [], 0
        self.decisions = {}
        self.state = None
        self.target = 0
        self.counters = {}
        self.create_subscription(Image, "/sim/camera/live", self.on_image, QoSProfile(depth=1))
        self.create_subscription(CapObservationArray, "/perception/observations", self.on_obs, reliable(10))
        self.create_subscription(CapDecision, "/perception/decisions", self.on_dec, reliable(50))
        self.create_subscription(McuState, "/mcu/state",
                                 self.on_state, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(UInt32, "/motion/target", self.on_target, reliable(10))
        self.create_subscription(String, "/sim/counters", self.on_counters, reliable(1))
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        self.open = True
        self.create_timer(REFRESH_S, self.draw, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))

    def on_image(self, m):
        shape = (m.height, m.width) if m.encoding == "mono8" else (m.height, m.width, 3)
        self.img = np.frombuffer(m.data, np.uint8).reshape(shape)

    def on_obs(self, m):
        if m.observations:
            self.obs, self.obs_count = list(m.observations), m.observations[0].conveyor_count

    def on_dec(self, m):
        self.decisions[m.track_id] = m

    def on_state(self, m):
        self.state = m

    def on_target(self, m):
        self.target = m.data

    def on_counters(self, m):
        self.counters = json.loads(m.data)

    def draw(self):
        if not self.open or self.img is None or self.state is None:
            return
        count = self.state.conveyor_count
        ov, o = self.ov, self.o
        if o["overlay"]:
            left = ov.camera(self.img, self.obs, self.obs_count, count, self.target)
        else:
            left = cv2.resize(cv2.cvtColor(self.img, cv2.COLOR_RGB2BGR), None, fx=ov.scale, fy=ov.scale)
        p = self.robot.kin.fk(list(self.state.encoder_angle))
        cup = p[:2] if p is not None else None
        # decided caps still upstream of the bins (the planner drops the others)
        decs = list(self.decisions.values())
        right = ov.panel(left.shape[0], decs if o["overlay"] else [], count, cup if o["overlay"] else None,
                         self.target, o["pick_window"], self.counters if o["overlay"] else {})
        cv2.imshow(WINDOW, ov.compose(left, right))
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q") or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
            self.open = False
            cv2.destroyAllWindows()



def _first_sigint(signum, frame):
    """Ctrl+C: the terminal and then the launch each send SIGINT. Stop on the first, ignore the next ones so
    the node can finish its cleanup (viewer, summary, files)."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt

def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    signal.signal(signal.SIGINT, _first_sigint)
    node = CameraWindow()
    try:
        while rclpy.ok():                    # short slices: Ctrl+C is handled within 0.2 s
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # the launch sends a second one during cleanup
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
