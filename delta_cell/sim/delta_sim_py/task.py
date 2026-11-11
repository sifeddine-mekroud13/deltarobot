"""The task without ROS: cell sim + perception (truth / classic / model) + motion planner, exchanging the
same messages the ROS 2 nodes will (Milestone 4): TriggerEvent + image -> perception -> CapObservationArray
and CapDecision -> planner -> MoveCommand / valve commands -> MCU; PickEvents back. The robot only ever sees
the published decisions; ground truth goes to the scoring and the overlay counters only (in ROS: the
/sim/ground_truth debug topic, which perception in classic or model mode never reads).

Timing on the simulated clock (the PC clock is the sim clock here): a frame's decisions reach the planner
latency_ms after the trigger in truth mode; in classic mode after the pipeline's measured processing time.
"""
import time

import numpy as np
import yaml

import delta_core

from . import config as C
from .cell import CellSim
from .dynamics import drive_limit, mass_model
from .robot import Robot, conveyor_mm_per_step
from .scoring import Scoring


def planner_config(robot, opts, sim):
    cfg = robot.cfg
    g, c, mo = cfg["geometry"], cfg["cell"], cfg["motion"]
    pc = delta_core.PlannerConfig(R=g["R"], r=g["r"], L1=g["L1"], L2=g["L2"], phi=list(np.deg2rad(g["phi_deg"])))
    # pick height: the cup tip at the top of the shortest cap; taller caps compress the bellows
    pc.pick_z = c["belt_z"] + c["caps"]["height"][0] + g["tcp_offset"]
    pc.place_z = c["pick_z"]
    pc.lift, pc.dwell, pc.a_max = opts["lift"] * 1e-3, opts["dwell"] * 1e-3, float(opts["a_max"])
    for k, bx in enumerate(c["bins_x"]):
        pc.set_bin(k, [bx, c["bins_y"], c["pick_z"]])
    pc.window_x0, pc.window_x1 = (v * 1e-3 for v in opts["pick_window"])
    pc.X0, pc.Y0 = c["camera_pos"][0], c["camera_pos"][1]
    pc.mm_per_step = conveyor_mm_per_step(cfg)
    pc.belt_speed = opts["belt_speed"] * 1e-3
    pc.grip_wait_us = int(c["vacuum"]["grip_window_ms"] * 1e3)
    pc.period_us = sim.period_us
    pc.tracking = bool(opts["tracking"])
    pc.set_park(list(sim.home))
    pc.sizing = True
    pc.mass = mass_model(cfg)
    pc.drive = drive_limit(sim.params, cfg)
    pc.payload = cfg["masses"]["payload_design"]
    return pc


class Task:
    def __init__(self, opts, log=print):
        self.o, self.log = opts, log
        self.robot = Robot.from_yaml()
        colours = yaml.safe_load(open(C.COLOURS))
        self.cell = CellSim(self.robot, opts, colours, seed=int(opts["seed"]))
        from delta_perception_sim.frames import Calibration, FrameC
        self.fc = FrameC(self.robot.cfg)
        self.cal = Calibration(self.cell.camera.intrinsics(), self.fc)
        mode = opts["perception"]
        rng = np.random.default_rng(int(opts["seed"]) + 1)
        if mode == "truth":
            from delta_perception_sim.truth import TruthPerception
            self.perception = TruthPerception(self.fc, self.cal.view_x, opts, rng)
        elif mode == "classic":
            from delta_perception_sim.classic import ClassicPerception
            self.perception = ClassicPerception(self.cal, self.fc, opts).fit(self.cell.calibration_frames(12))
        else:
            self.perception = None
            log("perception=model: the AI team's model is not available yet; the placeholder publishes nothing")
        sim = self.cell.sim
        self.planner = delta_core.Planner(planner_config(self.robot, opts, sim), list(sim.home))
        self.score = Scoring(self.cell, self.fc, opts)
        self.pending = []           # (release time us, frame trigger, decisions)
        self.observations = []      # latest frame's CapObservationArray contents
        self.last_obs_count = 0
        self.decisions = {}         # track_id -> CapDecision (published)
        self.events = []
        self.mcu_rejects = []
        self.cpu_ms = []
        self.out = None

    @property
    def t(self):
        return self.cell.sim.t

    def step(self):
        cell = self.cell
        from delta_perception_sim.contract import TriggerEvent
        self.out = out = cell.tick(log=False)
        now = cell.sim.t_us
        for ev, img, gt in cell.frames:
            trig = TriggerEvent(int(ev.frame_id), int(ev.conveyor_count), int(ev.t_trigger_us))
            self.score.frame(trig, gt)
            if self.perception is None:
                continue
            w = time.perf_counter()
            obs, decs = self.perception.process(trig, img, gt if self.o["perception"] == "truth" else None)
            cpu = time.perf_counter() - w
            self.cpu_ms.append(cpu * 1e3)
            delay_us = int(self.o["latency_ms"] * 1e3) if self.o["perception"] == "truth" else int(cpu * 1e6)
            self.pending.append((now + delay_us, trig, obs, decs))
        keep = []
        for t_rel, trig, obs, decs in self.pending:
            if t_rel > now:
                keep.append((t_rel, trig, obs, decs))
                continue
            self.observations, self.last_obs_count = obs, trig.conveyor_count
            for d in decs:
                d.t_decision_pc = now
                self.decisions[d.track_id] = d
                self.score.decision(d)
                self.planner.add(d.track_id, d.x_c, d.y_c, d.conveyor_ref, d.bin, now)
        self.pending = keep
        moves, io, events = self.planner.update(now, cell.io.conveyor_count(), cell.io.vacuum_flags(), int(out.fault) != 0)
        for mv in moves:
            r = cell.sim.push(mv)
            if r != delta_core.Reject.Ok:
                self.mcu_rejects.append((now, mv.id, str(r)))
                self.log(f"t={self.t:.3f} MCU rejected move {mv.id}: {r}")
        for t_io, on in io:
            cell.io.valve_at(int(t_io), bool(on))
        for e in events:
            self.events.append(e)
            self.score.pick(e)
        return out

    def finished(self):
        if self.o["caps"] is not None:
            return self.cell.done() and self.planner.pending() == 0 and self.planner.phase() == 0
        return self.t >= float(self.o["duration"])

    def summary(self):
        return self.score.summary(self)
