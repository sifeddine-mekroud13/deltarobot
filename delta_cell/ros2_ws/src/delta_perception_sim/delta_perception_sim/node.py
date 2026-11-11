"""perception node for the sim (perception:=truth or classic): the AI sheet's contract on the structure doc's topics.
  in:  /mcu/trigger (TriggerEvent), /sim/camera/image (the frame of each trigger, matched by its stamp =
       t_trigger_mcu), /sim/ground_truth (truth mode only; classic never subscribes to it)
  out: /perception/observations (CapObservationArray, every frame), /perception/decisions (CapDecision, one per
       cap), /perception/preview (JPEG of each frame, < 2 Hz), /cell/faults
The pipelines are the ROS-free library of this package (truth.py, classic.py), the same objects the no-ROS run uses.

Timing, on the sim clock (use_sim_time): a frame is available at the end of its trigger tick and its results are
published processing time later: latency_ms in truth mode, the measured CPU time of the pipeline in classic mode
(the no-ROS rule). t_decision_pc is the sim time of publication. With sim_sync the node tells the sim, as soon as a
frame is processed, when its results will come out (/sim/sync/perception), so the sim steps in lockstep with it.
"""
import os
import pickle
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
import yaml
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from delta_interfaces.msg import CapDecision, CapObservation, CapObservationArray, Fault, GroundTruth, TriggerEvent
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import UInt64MultiArray

from delta_sim_py import config as C
from delta_sim_py.robot import Robot

from .contract import TriggerEvent as Trig
from .frames import Calibration, FrameC

DECISION_DEADLINE_MS = 200        # AI sheet 1.3: after the cap's last fully visible frame
FILE_WAIT_S = 120.0


def reliable(depth=10):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)


def wait_file(path, timeout=FILE_WAIT_S):
    t_end = time.monotonic() + timeout
    while not os.path.isfile(path):
        if time.monotonic() > t_end:
            raise RuntimeError(f"perception: {path} not written by the sim after {timeout:.0f} s")
        time.sleep(0.1)
    return path


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        run = self.declare_parameter("run_dir", "").value
        self.sync = self.declare_parameter("sim_sync", True).value
        self.o = o = C.resolve([f"from={os.path.join(run, 'config_resolved.yaml')}"])
        self.mode = o["perception"]
        cfg = Robot.from_yaml().cfg
        self.period_us = int(round(1e6 / cfg["motion"]["rate_hz"]))
        fc = FrameC(cfg)
        cal = Calibration(yaml.safe_load(open(wait_file(os.path.join(run, "camera.yaml")))), fc)
        if self.mode == "truth":
            from .truth import TruthPerception
            self.algo = TruthPerception(fc, cal.view_x, o, np.random.default_rng(int(o["seed"]) + 1))
            self.delay_us = int(float(o["latency_ms"]) * 1e3)
        elif self.mode == "classic":
            from .classic import ClassicPerception
            path = wait_file(os.path.join(run, "calibration_frames.pkl"))
            frames = pickle.load(open(path, "rb"))
            self.algo = ClassicPerception(cal, fc, o).fit(frames)
            os.remove(path)          # 36 MB; the sim renders the same frames again from the seed on a replay
            self.delay_us = None                        # measured
        else:
            raise RuntimeError(f"delta_perception_sim runs perception=truth or classic, not {self.mode}")

        self.p_obs = self.create_publisher(CapObservationArray, "/perception/observations", reliable(10))
        self.p_dec = self.create_publisher(CapDecision, "/perception/decisions", reliable(50))
        self.p_prev = self.create_publisher(CompressedImage, "/perception/preview",
                                            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.p_fault = self.create_publisher(Fault, "/cell/faults", reliable(50))
        self.p_sync = self.create_publisher(UInt64MultiArray, "/sim/sync/perception", reliable(50))
        self.create_subscription(TriggerEvent, "/mcu/trigger", self.on_trigger, reliable(10))
        self.create_subscription(Image, "/sim/camera/image", self.on_image, reliable(5))
        if self.mode == "truth":
            self.create_subscription(GroundTruth, "/sim/ground_truth", self.on_truth, reliable(10))
        self.create_subscription(ClockMsg, "/clock", self.on_clock, reliable(10))
        self.trig, self.img, self.gt = {}, {}, {}
        self.out = []                                   # (release us, trigger, observations, decisions)
        self.now_us = 0
        self.n_decisions = 0
        self.started = False
        # tell the sim we are fitted and listening (wall-clock timer: sim time does not run yet)
        self.ready_timer = self.create_timer(0.2, self.say_ready, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"perception: {self.mode}, sim_sync {'on' if self.sync else 'off'}")

    def say_ready(self):
        if self.started:
            self.ready_timer.cancel()
            return
        if self.sync:
            self.p_sync.publish(UInt64MultiArray(data=[0, 0, 0, 0]))

    # ---- inputs -------------------------------------------------------------------------------------
    def on_trigger(self, m):
        self.started = True
        self.trig[m.frame_id] = m
        self.try_process(m.frame_id)

    def on_image(self, m):
        t_us = m.header.stamp.sec * 1_000_000 + m.header.stamp.nanosec // 1000
        if m.height == 0:
            img = None                                  # frame lost
        elif m.encoding == "mono8":
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
        else:
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        self.img[t_us] = img
        for fid, tr in list(self.trig.items()):
            if tr.t_trigger_mcu == t_us:
                self.try_process(fid)

    def on_truth(self, m):
        self.gt[m.frame_id] = [dict(id=c.cap_id, colour=c.colour, cls=c.colour_class, expected_bin=c.expected_bin,
                                    world=list(c.position), pixel=list(c.pixel), diameter=c.diameter, height=c.height,
                                    fully_visible=c.fully_visible) for c in m.caps]
        self.try_process(m.frame_id)

    def on_clock(self, m):
        self.now_us = m.clock.sec * 1_000_000 + m.clock.nanosec // 1000
        self.flush()

    # ---- processing ---------------------------------------------------------------------------------
    def try_process(self, fid):
        tr = self.trig.get(fid)
        if tr is None or tr.t_trigger_mcu not in self.img or (self.mode == "truth" and fid not in self.gt):
            return
        img = self.img.pop(tr.t_trigger_mcu)
        gt = self.gt.pop(fid, None)
        del self.trig[fid]
        trig = Trig(int(tr.frame_id), int(tr.conveyor_count), int(tr.t_trigger_mcu))
        if img is None:
            self.fault(Fault.SEVERITY_INFO, Fault.CODE_FRAME_LOST, f"frame {fid}: trigger without image")
        w = time.perf_counter()
        obs, decs = self.algo.process(trig, img, gt)
        cpu_us = int((time.perf_counter() - w) * 1e6)
        t_avail = max(self.now_us, trig.t_trigger_mcu + self.period_us)     # end of the trigger tick
        t_rel = t_avail + (self.delay_us if self.delay_us is not None else cpu_us)
        self.n_decisions += len(decs)
        self.out.append((t_rel, trig, obs, decs))
        if self.sync:
            self.p_sync.publish(UInt64MultiArray(data=[int(fid), int(t_rel), self.n_decisions, cpu_us]))
        if img is not None:
            self.preview(img, tr)
        self.flush()

    def flush(self):
        keep = []
        for t_rel, trig, obs, decs in self.out:
            if t_rel > self.now_us:
                keep.append((t_rel, trig, obs, decs))
                continue
            a = CapObservationArray()
            a.header.stamp, a.header.frame_id = self.get_clock().now().to_msg(), "frame_c"
            a.observations = [CapObservation(frame_id=o.frame_id, conveyor_count=o.conveyor_count,
                                             t_trigger_mcu=o.t_trigger_mcu, track_id=o.track_id, x_c=float(o.x_c),
                                             y_c=float(o.y_c), diameter=float(o.diameter),
                                             colour_class=int(o.colour_class), colour_conf=float(o.colour_conf),
                                             fully_visible=bool(o.fully_visible)) for o in obs]
            self.p_obs.publish(a)
            for d in decs:
                d.t_decision_pc = self.now_us
                self.p_dec.publish(CapDecision(track_id=d.track_id, x_c=float(d.x_c), y_c=float(d.y_c),
                                               conveyor_ref=int(d.conveyor_ref), bin=int(d.bin),
                                               confidence=float(d.confidence), n_frames=int(d.n_frames),
                                               t_decision_pc=int(d.t_decision_pc), model_version=d.model_version))
                late_ms = (self.now_us - trig.t_trigger_mcu) * 1e-3
                if late_ms > DECISION_DEADLINE_MS:
                    self.fault(Fault.SEVERITY_WARN, Fault.CODE_DECISION_LATE,
                               f"track {d.track_id}: decision {late_ms:.0f} ms after its frame")
        self.out = keep

    def preview(self, img, tr):
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if img.ndim == 3 else img
        small = cv2.resize(bgr, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            m = CompressedImage(format="jpeg", data=jpg.tobytes())
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(int(tr.t_trigger_mcu), 1_000_000)
            m.header.stamp.nanosec *= 1000
            m.header.frame_id = "overhead_camera"
            self.p_prev.publish(m)

    def fault(self, severity, code, text):
        f = Fault(source="perception", severity=severity, code=code, text=text)
        f.header.stamp = self.get_clock().now().to_msg()
        self.p_fault.publish(f)



def _first_sigint(signum, frame):
    """Ctrl+C: the terminal and then the launch each send SIGINT. Stop on the first, ignore the next ones so
    the node can finish its cleanup (viewer, summary, files)."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt

def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    signal.signal(signal.SIGINT, _first_sigint)
    node = PerceptionNode()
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
