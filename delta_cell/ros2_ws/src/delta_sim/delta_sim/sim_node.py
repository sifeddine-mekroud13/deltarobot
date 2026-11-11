"""sim node (ROS 2 structure doc 2): replaces mcu_bridge and the real cell. Publishes and subscribes the
mcu_bridge topics, so no other node can tell it from the robot:
  out: /mcu/state (McuState, 500 Hz), /mcu/trigger (TriggerEvent), /cell/faults (Fault)
  in:  /mcu/command (MoveCommand), /mcu/io (IoCommand), service /mcu/set_conveyor
plus what only a sim has:
  /clock                 the sim time (every node runs on use_sim_time; MCU clock = PC clock = sim time here,
                         so McuState.mcu_to_pc_offset_us = 0)
  /sim/camera/image      the frame of each trigger (sensor_msgs/Image, stamp = trigger time; 0 x 0 = frame lost);
                         the real camera is wired to the perception PC, this topic stands in for that cable
  /sim/ground_truth      the caps of each frame (debug: scoring, truth perception and the window's counters only)
  /sim/camera/live       5 Hz live view for the camera window (not headless), /sim/counters (JSON, 2 Hz)
It also scores the run from ground truth (/perception/decisions and /cell/events are read for that only) and
writes picks.csv and summary.json into the run folder, then exits; the launch file then stops everything.

Lockstep (sim_sync): the sim steps 1 ms at a time and waits, before going on, for
  - the motion node to acknowledge each McuState (/sim/sync/motion: last t_mcu, moves and io sent, decisions
    received) and for those commands to arrive, so moves reach the MCU as they would over the 1 ms USB link;
  - perception to finish each frame (/sim/sync/perception: frame_id, release time, decisions so far, CPU us),
    and, once the sim time reaches the release, for its decisions to reach motion and the scorer.
So the result does not depend on how fast each process runs, and speed=max runs as fast as the slowest one.
"""
import json
import os
import pickle
import signal
import sys
import time
from types import SimpleNamespace

import numpy as np
import rclpy
import rclpy.executors
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import delta_core
from builtin_interfaces.msg import Time
from delta_interfaces.msg import (CapTruth, Fault, GroundTruth, IoCommand, McuState, MoveCommand, PickEvent,
                                  TriggerEvent)
from delta_interfaces.msg import CapDecision
from delta_interfaces.srv import SetConveyor
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import String, UInt64MultiArray

from delta_sim_py import config as C
from delta_sim_py.cell import CellSim
from delta_sim_py.robot import Robot
from delta_sim_py.scoring import Scoring

STATE_PERIOD_US = 2000          # McuState at 500 Hz (structure doc 3)
LIVE_PERIOD_US = 200_000        # camera window frames, sim time
COUNTERS_PERIOD_US = 500_000
SYNC_TIMEOUT_S = 30.0           # wall time to wait for a node before giving up on lockstep with it
DONE_GRACE_US = 5_000_000       # caps mode: after the last cap came to rest, wait this long for the last events
FAULT_CODE = {int(delta_core.Fault.FollowingError): Fault.CODE_FOLLOWING_ERROR,
              int(delta_core.Fault.IkFailure): Fault.CODE_IK}


def stamp(t_us):
    return Time(sec=int(t_us // 1_000_000), nanosec=int(t_us % 1_000_000) * 1000)


def reliable(depth=10):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)


class Log:
    def __init__(self, path, logger):
        self.f, self.logger = open(path, "a"), logger

    def __call__(self, *a):
        s = " ".join(str(x) for x in a)
        self.logger.info(s)
        self.f.write(s + "\n")
        self.f.flush()


class SimNode(Node):
    def __init__(self):
        super().__init__("sim")
        self.run = self.declare_parameter("run_dir", "").value
        self.sync = self.declare_parameter("sim_sync", True).value
        if not self.run or not os.path.isfile(os.path.join(self.run, "config_resolved.yaml")):
            raise RuntimeError("sim: run_dir with config_resolved.yaml required (the launch file writes it)")
        self.o = o = C.resolve([f"from={os.path.join(self.run, 'config_resolved.yaml')}"])
        self.log = Log(os.path.join(self.run, "log.txt"), self.get_logger())
        self.robot = Robot.from_yaml()
        colours = yaml.safe_load(open(C.COLOURS))
        self.cell = cell = CellSim(self.robot, o, colours, seed=int(o["seed"]))
        # what a calibrated camera gives perception; classic also gets labelled frames (the AI team's training
        # data). Rendered here, from the cell's random stream, exactly as the no-ROS task does.
        intr = cell.camera.intrinsics()
        with open(os.path.join(self.run, "camera.yaml"), "w") as f:
            yaml.safe_dump(intr, f)
        if o["perception"] == "classic":
            frames = cell.calibration_frames(12)
            with open(os.path.join(self.run, "calibration_frames.pkl.tmp"), "wb") as f:
                pickle.dump(frames, f)
            os.replace(os.path.join(self.run, "calibration_frames.pkl.tmp"),
                       os.path.join(self.run, "calibration_frames.pkl"))
        from delta_perception_sim.frames import FrameC
        self.fc = FrameC(self.robot.cfg)
        self.score = Scoring(cell, self.fc, o)
        # what Scoring.summary reads from a task
        self.decisions, self.events, self.mcu_rejects, self.cpu_ms = {}, [], [], []
        self.out = None
        self.mono = cell.camera.mono if hasattr(cell.camera, "mono") else False

        # ---- topics
        state_qos = reliable(10) if self.sync else QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.p_clock = self.create_publisher(Clock, "/clock", reliable(10))
        self.p_state = self.create_publisher(McuState, "/mcu/state", state_qos)
        self.p_trigger = self.create_publisher(TriggerEvent, "/mcu/trigger", reliable(10))
        self.p_fault = self.create_publisher(Fault, "/cell/faults", reliable(50))
        self.p_image = self.create_publisher(Image, "/sim/camera/image", reliable(5))
        self.p_truth = self.create_publisher(GroundTruth, "/sim/ground_truth", reliable(10))
        self.p_live = self.create_publisher(Image, "/sim/camera/live", QoSProfile(depth=1))
        self.p_counters = self.create_publisher(String, "/sim/counters", reliable(1))
        self.create_subscription(MoveCommand, "/mcu/command", self.on_move, reliable(50))
        self.create_subscription(IoCommand, "/mcu/io", self.on_io, reliable(50))
        self.create_subscription(CapDecision, "/perception/decisions", self.on_decision, reliable(50))
        self.create_subscription(PickEvent, "/cell/events", self.on_event, reliable(50))
        self.create_subscription(UInt64MultiArray, "/sim/sync/motion", self.on_sync_motion, reliable(50))
        self.create_subscription(UInt64MultiArray, "/sim/sync/perception", self.on_sync_perception, reliable(50))
        self.create_service(SetConveyor, "/mcu/set_conveyor", self.on_set_conveyor)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self)

        # ---- lockstep state
        self.moves_in = self.io_in = 0
        self.motion_ack = (0, 0, 0, 0)          # t_mcu, moves sent, io sent, decisions received
        self.perc_ready = None                  # perception fitted and listening
        self.frames_waiting = []                # frame ids published, not yet processed by perception
        self.releases = []                      # (release us, decisions total)
        self.perc_decisions_total = 0
        self.decisions_in = 0
        self.lockstep = dict(motion=self.sync, perception=self.sync)
        self.t_done = None
        self.n_artifacts = 0

    # ---- callbacks ---------------------------------------------------------------------------------
    def on_move(self, m):
        self.moves_in += 1
        g = delta_core.GateMove(list(m.p0), list(m.p1), float(m.lift), float(m.duration), list(m.v_start),
                                list(m.v_end))
        r = self.cell.sim.push(delta_core.MoveCommand(int(m.id), int(m.t_start_mcu), g))
        if r != delta_core.Reject.Ok:
            self.mcu_rejects.append((self.cell.sim.t_us, m.id, str(r)))
            self.log(f"t={self.cell.sim.t:.3f} MCU rejected move {m.id}: {r}")
            self.fault(Fault.SEVERITY_WARN, Fault.CODE_MOVE_REJECTED, f"move {m.id}: {str(r).split('.')[-1]}")

    def on_io(self, m):
        self.io_in += 1
        if m.target == IoCommand.TARGET_VALVE:
            self.cell.io.valve_at(int(m.t_apply_mcu), bool(m.on))
        elif m.target == IoCommand.TARGET_CONVEYOR:
            self.set_belt(m.conveyor_speed if m.on else 0.0)
        # TARGET_PUMP: the sim's vacuum reservoir is always ready

    def on_set_conveyor(self, rq, rs):
        self.set_belt(rq.speed)
        rs.ok, rs.message = True, f"belt {rq.speed * 1e3:.1f} mm/s"
        return rs

    def set_belt(self, v):
        self.cell.io.set_conveyor_speed(float(v) * 1e3)      # CellIo counts in mm/s
        self.cell.belt_speed = float(v)

    def on_decision(self, m):
        self.decisions_in += 1
        d = SimpleNamespace(track_id=m.track_id, x_c=m.x_c, y_c=m.y_c, conveyor_ref=m.conveyor_ref, bin=m.bin,
                            confidence=m.confidence, n_frames=m.n_frames, t_decision_pc=m.t_decision_pc,
                            model_version=m.model_version)
        self.decisions[m.track_id] = d
        self.score.decision(d)

    def on_event(self, m):
        e = SimpleNamespace(track_id=m.track_id, bin=m.bin, grip_confirmed=m.grip_confirmed, success=m.success,
                            reason=delta_core.PickReason(m.reason), attempts=m.attempts, t_pick_us=m.t_pick_mcu,
                            cycle_time_s=m.cycle_time, x_pick=m.pick_xy[0], y_pick=m.pick_xy[1])
        self.events.append(e)
        self.score.pick(e)

    def on_sync_motion(self, m):
        self.motion_ack = tuple(int(v) for v in m.data)

    def on_sync_perception(self, m):
        frame_id, t_release, total, cpu_us = (int(v) for v in m.data)
        if frame_id == 0:                       # ready message
            self.perc_ready = True
            return
        if frame_id in self.frames_waiting:
            self.frames_waiting.remove(frame_id)
        self.releases.append((t_release, total))
        self.perc_decisions_total = max(self.perc_decisions_total, total)
        if self.o["perception"] == "classic":
            self.cpu_ms.append(cpu_us * 1e-3)

    # ---- helpers ------------------------------------------------------------------------------------
    def fault(self, severity, code, text):
        f = Fault(source="sim", severity=severity, code=code, text=text, t_mcu=int(self.cell.sim.t_us))
        f.header.stamp = stamp(self.cell.sim.t_us)
        self.p_fault.publish(f)

    def wait(self, cond, who):
        """Spin until cond() (lockstep with `who`); give up on that node after SYNC_TIMEOUT_S of wall time."""
        if not self.lockstep[who] or cond():
            return
        t_end = time.monotonic() + SYNC_TIMEOUT_S
        while not cond():
            self.ex.spin_once(timeout_sec=0.01)
            if time.monotonic() > t_end:
                self.log(f"t={self.cell.sim.t:.3f} no answer from {who} for {SYNC_TIMEOUT_S:.0f} s: "
                         f"lockstep with it switched off")
                self.lockstep[who] = False
                return

    def spin_some(self):
        self.ex.spin_once(timeout_sec=0.0)

    def publish_frame(self, ev, img, gt):
        t_us = int(ev.t_trigger_us)
        tr = GroundTruth(frame_id=int(ev.frame_id), conveyor_count=int(ev.conveyor_count), t_trigger_mcu=t_us)
        tr.header.stamp, tr.header.frame_id = stamp(t_us), "robot"
        for g in gt:
            tr.caps.append(CapTruth(cap_id=int(g["id"]), colour_class=int(g["cls"]), colour=str(g["colour"]),
                                    expected_bin=int(g["expected_bin"]), position=[float(v) for v in g["world"]],
                                    diameter=float(g["diameter"]), height=float(g["height"]),
                                    pixel=[float(v) for v in g["pixel"]], fully_visible=bool(g["fully_visible"])))
        self.p_truth.publish(tr)
        im = Image()
        im.header.stamp, im.header.frame_id = stamp(t_us), "overhead_camera"
        if img is not None:
            im.height, im.width = int(img.shape[0]), int(img.shape[1])
            im.encoding = "mono8" if img.ndim == 2 else "rgb8"
            im.step = im.width * (1 if img.ndim == 2 else 3)
            im.data = np.ascontiguousarray(img).tobytes()
        self.p_image.publish(im)
        self.p_trigger.publish(TriggerEvent(frame_id=int(ev.frame_id), conveyor_count=int(ev.conveyor_count),
                                            t_trigger_mcu=t_us))

    def publish_state(self, out):
        cell, t = self.cell, self.cell.sim.t_us
        s = McuState(t_mcu=t, mcu_to_pc_offset_us=0, offset_uncertainty_us=0.0,
                     step_target=[int(v) for v in out.steps], encoder_angle=[float(v) for v in out.theta_enc],
                     following_error=[float(v) for v in out.following_error],
                     conveyor_count=int(cell.io.conveyor_count()), conveyor_speed=float(cell.belt_speed),
                     frame_id=int(cell.io.frame_id()), vacuum=float(cell.vacuum_kpa),
                     vacuum_flags=int(cell.io.vacuum_flags()), active_move_id=int(out.active_id),
                     queue_free=int(max(0, 8 - cell.sim.mcu.waiting(t))), fault=int(FAULT_CODE.get(int(out.fault), 0)),
                     estop=False)
        s.header.stamp, s.header.frame_id = stamp(t), "robot"
        self.p_state.publish(s)

    def publish_live(self):
        img = self.cell.camera.render_live()
        im = Image(height=int(img.shape[0]), width=int(img.shape[1]), encoding="rgb8" if img.ndim == 3 else "mono8")
        im.step = im.width * (3 if img.ndim == 3 else 1)
        im.header.stamp, im.header.frame_id = stamp(self.cell.sim.t_us), "overhead_camera"
        im.data = np.ascontiguousarray(img).tobytes()
        self.p_live.publish(im)

    def publish_counters(self):
        s = self.score.summary(self)
        c = {"t": f"{self.t:.1f} s", "caps seen": len(self.decisions), "picked": s["caps_in_bins"],
             "sorted correctly": s["sorted_correctly"], "missed": s["missed"],
             "picks/min": f"{s['picks_per_min']:.1f}", "perception": self.o["perception"]}
        self.p_counters.publish(String(data=json.dumps(c)))

    @property
    def t(self):
        return self.cell.sim.t

    # ---- main loop ------------------------------------------------------------------------------------
    def step(self):
        cell = self.cell
        self.out = out = cell.tick(log=False)
        now = cell.sim.t_us
        state_tick = now % STATE_PERIOD_US == 0
        due = [r for r in self.releases if r[0] <= now]
        # /clock on the McuState ticks and when perception results fall due (their publication time is the
        # first tick at or after the release, as in the no-ROS run); not on every tick: the clock drives every
        # node's callbacks, and a 1 kHz clock costs the Python nodes more than the sim
        if state_tick or due or cell.frames:
            self.p_clock.publish(Clock(clock=stamp(now)))
        for ev, img, gt in cell.frames:
            self.score.frame(SimpleNamespace(frame_id=int(ev.frame_id), conveyor_count=int(ev.conveyor_count),
                                             t_trigger_mcu=int(ev.t_trigger_us)), gt)
            self.frames_waiting.append(int(ev.frame_id))
            self.publish_frame(ev, img, gt)
        if int(out.fault) and not getattr(self, "_fault_sent", False):
            self._fault_sent = True
            self.fault(Fault.SEVERITY_STOP, FAULT_CODE.get(int(out.fault), 0), f"MCU fault {out.fault}")
        n_art = cell.stats.get("sim_artifacts", 0)
        if n_art > self.n_artifacts:
            self.n_artifacts = n_art
            self.fault(Fault.SEVERITY_INFO, Fault.CODE_SIM_ARTIFACT, "cap parked by the launch guard")
        # perception: every frame processed before going on, its decisions delivered at their release time
        if cell.frames:
            self.wait(lambda: not self.frames_waiting, "perception")
            more = [r for r in self.releases if r[0] <= now and r not in due]    # released in this very tick
            if more:
                due += more
        if due:
            self.releases = [r for r in self.releases if r[0] > now]
            need = max(total for _, total in due)
            self.wait(lambda: self.decisions_in >= need and self.motion_ack[3] >= need, "perception")
        # motion: each MCU state answered, and its commands in the MCU queue, before the next tick
        if state_tick:
            self.publish_state(out)
            self.wait(lambda: self.motion_ack[0] >= now and self.moves_in >= self.motion_ack[1]
                      and self.io_in >= self.motion_ack[2], "motion")
        elif not self.lockstep["motion"]:
            self.spin_some()
        return out

    def finished(self):
        if self.o["caps"] is None:
            return self.t >= float(self.o["duration"])
        if not self.cell.done():
            return False
        if self.t_done is None:
            self.t_done = self.cell.sim.t_us
        return len(self.events) >= len(self.decisions) or self.cell.sim.t_us - self.t_done > DONE_GRACE_US

    def wait_for_nodes(self):
        """Every subscriber connected and perception fitted, so the first messages are not lost."""
        t_end = time.monotonic() + 120.0
        need_perc = self.sync
        while time.monotonic() < t_end:
            self.ex.spin_once(timeout_sec=0.05)
            ok = self.p_state.get_subscription_count() > 0 and self.p_trigger.get_subscription_count() > 0
            if ok and (self.perc_ready or not need_perc):
                return True
        self.log("sim: motion or perception not connected after 120 s; running anyway without lockstep")
        self.lockstep = dict(motion=False, perception=False)
        return False

    def main(self):
        o = self.o
        windows = not o["headless"]
        viewer = None
        if windows and o["viewer"]:
            from delta_sim_py.viewer import LiveViewer
            viewer = LiveViewer(self.cell.sim, speed=0, follow=o["follow_cam"])
        live = windows and o["camera_window"]
        self.wait_for_nodes()
        speed = None if o["speed"] == "max" else float(o["speed"])
        self.log(f"running: {'duration ' + C.fmt_value(o['duration']) + ' s' if o['caps'] is None else str(o['caps']) + ' caps'}, "
                 f"perception={o['perception']}, speed={C.fmt_value(o['speed'])}, lockstep={'on' if self.sync else 'off'}")
        wall0, t0 = time.perf_counter(), self.t
        next_view = 0
        try:
            while rclpy.ok() and not self.finished():
                self.step()
                t_us = self.cell.sim.t_us
                if viewer is not None and t_us >= next_view:
                    next_view = t_us + 50_000
                    viewer(self.cell.sim)
                if live and t_us % LIVE_PERIOD_US == 0:
                    self.publish_live()
                if t_us % COUNTERS_PERIOD_US == 0:
                    self.publish_counters()
                if speed:
                    ahead = (self.t - t0) / speed - (time.perf_counter() - wall0)
                    if ahead > 0.002:
                        time.sleep(ahead)
                if t_us % 10_000_000 == 0:
                    s = self.score.summary(self)
                    self.log(f"t={self.t:6.1f} s  caps {s['caps_spawned']}  sorted {s['sorted_correctly']}  "
                             f"missed {s['missed']}  picks/min {s['picks_per_min']:.1f}")
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):   # Ctrl+C, viewer closed
            signal.signal(signal.SIGINT, signal.SIG_IGN)     # the launch sends a second one: finish the cleanup
            self.log("interrupted")
        finally:
            if viewer is not None:
                viewer.close()
        # last messages in flight (events of the last pick)
        for _ in range(20):
            if not rclpy.ok():
                break
            try:
                self.ex.spin_once(timeout_sec=0.01)
            except rclpy.executors.ExternalShutdownException:
                break
        s = self.score.write(self, self.run)
        s["wall_s"] = time.perf_counter() - wall0
        json.dump(s, open(os.path.join(self.run, "summary.json"), "w"), indent=1, default=float)
        self.log(json.dumps(s, indent=1, default=float))
        self.log(f"wall time {s['wall_s']:.1f} s for {self.t:.1f} s simulated; results in {self.run}")



def _first_sigint(signum, frame):
    """Ctrl+C: the terminal and then the launch each send SIGINT. Stop on the first, ignore the next ones so
    the node can finish its cleanup (viewer, summary, files)."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    raise KeyboardInterrupt

def main(argv=None):
    rclpy.init(args=argv if argv is not None else sys.argv)
    signal.signal(signal.SIGINT, _first_sigint)
    node = SimNode()
    try:
        if os.environ.get("DELTA_PROFILE"):           # cProfile of the sim process -> <run>/sim.prof
            import cProfile
            cProfile.runctx("node.main()", globals(), locals(), os.path.join(node.run, "sim.prof"))
        else:
            node.main()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
