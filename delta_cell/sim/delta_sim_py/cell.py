"""The whole cell, without ROS: robot (DeltaSim), conveyor, caps, beam sensor, camera, suction, and the MCU's
cell I/O (delta_core.CellIo, the firmware's conveyor counter, camera trigger, valve and vacuum flags).

Per 1 ms MCU tick:
  1. MCU cell I/O at time t: conveyor steps, beam input, vacuum reading -> maybe a TriggerEvent; valve
     commands due switch the valve;
  2. caps due at the upstream end are spawned;
  3. a trigger captures a camera frame of the state at t (faults: missed_trigger drops the trigger and its
     frame, drop_frames loses the image but keeps the trigger message);
  4. robot tick (MCU motion loop + 5 physics steps); before each physics step the belt tiles are moved to
     the conveyor position, riding caps are carried, and the suction model steps;
  5. the caps' life is updated (falling, in a bin, in the overflow tote).
Everything runs on the MCU clock; randomness from one seeded generator.

Riding caps: a cap resting on the belt only rides it (static friction holds it at belt speed), so it is
carried kinematically, exactly with the conveyor count, with its collisions off. It becomes a physical
body (and stays one) as soon as something can happen to it: the cup comes within CATCH of it, it reaches
the drive roller, or a slip fault moves it. With ~20 caps on the belt this keeps the contact solver to the
caps that matter (about 6x faster); caps resting in bins fall asleep.
"""
import math

import mujoco
import numpy as np

import delta_core

from .camera import Camera
from .caps import CapPool, Spawner
from .cell_model import TILE_LEN, n_tiles
from .sim import DeltaSim
from .robot import conveyor_mm_per_step
from .suction import Suction

CATCH_XY, CATCH_Z = 0.030, 0.030   # m: the cup this close (horizontally / above the cap top) makes a cap physical


def cell_io_config(cfg, period_us):
    c = cfg["cell"]
    v = c["vacuum"]
    io = delta_core.CellIoConfig()
    s_b = conveyor_mm_per_step(cfg)
    io.mm_per_step = s_b
    io.trigger_steps = int(round(c["trigger_every_mm"] / s_b))
    io.clear_steps = int(round(c["belt_clear_mm"] / s_b))
    io.grip_kpa, io.release_kpa, io.dropped_kpa = v["grip_kpa"], v["release_kpa"], v["dropped_kpa"]
    io.grip_window_us = int(round(v["grip_window_ms"] * 1e3))
    io.period_us = int(period_us)
    return io


class CellSim:
    def __init__(self, robot, opts, colours_cfg, seed=0, camera=True):
        self.robot, self.cfg, self.o = robot, robot.cfg, opts
        c = self.cfg["cell"]
        # one random stream per part, all from the seed: what one part draws (a grip retry, a calibration
        # frame) never shifts another's, so the same seed gives the same caps whatever the robot and the
        # perception mode do
        caps_ss, cam_ss, suction_ss, calib_ss = np.random.SeedSequence([int(seed), 1]).spawn(4)
        self.rng = np.random.default_rng(seed)              # sim seed and injected faults (per trigger)
        self.calib_seed = calib_ss
        self.colours_cfg = colours_cfg
        self.sim = DeltaSim(robot, cell=True, seed=int(self.rng.integers(1 << 31)), shaper=opts["shaper"],
                            stepper_model=opts["stepper_model"], microsteps=int(opts["microsteps"]),
                            drive_current=float(opts["drive_current"]),
                            following_error_stop_deg=float(opts["following_error_stop"]),
                            encoder_noise=opts["encoder_noise"])
        mdl = self.sim.mdl
        self.m, self.d = mdl.m, mdl.d
        self.m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_SLEEP      # parked and resting caps sleep
        self.pool = CapPool(self.m, self.d)
        self.spawner = Spawner(self.cfg, opts, colours_cfg, np.random.default_rng(caps_ss))
        self.suction = Suction(self.cfg, mdl, self.pool, np.random.default_rng(suction_ss), float(opts["vacuum_delay_ms"]),
                               grip_fail=float(opts["grip_fail"]))
        self.camera = Camera(self.cfg, mdl, self.pool, np.random.default_rng(cam_ss),
                             float(opts["lighting_jitter"])) if camera else None
        self.io = delta_core.CellIo(cell_io_config(self.cfg, self.sim.period_us))
        self.belt_speed = float(opts["belt_speed"]) * 1e-3                  # m/s
        self.io.set_conveyor_speed(float(opts["belt_speed"]))
        # belt tiles
        self.tile_q = [self.m.jnt_qposadr[self.m.joint(f"tile{k}").id] for k in range(n_tiles(self.cfg))]
        self.tile_v = [self.m.jnt_dofadr[self.m.joint(f"tile{k}").id] for k in range(n_tiles(self.cfg))]
        self.tile_q, self.tile_v = np.array(self.tile_q), np.array(self.tile_v)
        self._tile_k = np.arange(len(self.tile_q)) * TILE_LEN
        self.tile_g = [self.m.geom(f"tile{k}").id for k in range(n_tiles(self.cfg))]
        self.x0, self.x1 = c["belt_x_range"]
        self.W = len(self.tile_q) * TILE_LEN
        self.mm_per_step = conveyor_mm_per_step(self.cfg)
        self.sim.pre_substep = self._pre_substep
        self._cap_v = np.array(self.pool.vadr)[:, None] + np.arange(6)
        self._travel0 = 0.0
        self._riding = []
        self._ride_key = None
        # beam
        self.beam_x, self.beam_z = c["beam_x"], c["belt_z"] + c["beam_height"]
        # bins and tote (for the caps' life)
        info = mdl.cell_info
        self.bins = [(bx, c["bins_y"]) for bx in c["bins_x"]]
        self.bin_half, self.bins_top = c["bin_size"] / 2, info["bins_top"]
        self.tote = info["tote"]
        self.caps_total = None if opts.get("caps") in (None, "", "none") else int(opts["caps"])
        self.caps = []                       # every cap spawned (Cap objects)
        self.triggers, self.frames = [], []  # this tick's outputs
        self.slip_mm = float(opts["cap_slip"])
        self.drop_frames, self.missed_trigger = float(opts["drop_frames"]), float(opts["missed_trigger"])
        self.stats = dict(triggers=0, triggers_lost=0, frames_lost=0)
        self.vacuum_kpa = 0.0
        self._place_tiles(0.0)

    # ---- belt ------------------------------------------------------------------------------------
    def travel(self):
        """Belt travel (m) from the MCU conveyor count."""
        return self.io.conveyor_count() * self.mm_per_step * 1e-3

    def _place_tiles(self, s):
        """Tiles follow the belt and wrap round once they have passed the drive roller."""
        u = (self._tile_k + s) % self.W
        self.d.qpos[self.tile_q] = self.x1 - self.W + u + TILE_LEN / 2 - self.x0      # slide from the body at x0
        self.d.qvel[self.tile_v] = self.belt_speed

    def _pre_substep(self, sim, j):
        dt = self.m.opt.timestep
        s = self._travel0 + self.belt_speed * j * dt
        self._place_tiles(s)
        self._carry(s)
        self.suction.step(dt)

    def _carry(self, s):
        """Riding caps: one vectorised write per physics step (index arrays rebuilt when the set changes)."""
        if not self._riding:
            return
        key = tuple(id(c) for c in self._riding)
        if key != self._ride_key:
            pool = self.pool
            q = np.array([pool.qadr[c.slot] for c in self._riding])
            v = np.array([pool.vadr[c.slot] for c in self._riding])
            self._ride_q = (q[:, None] + np.arange(7)).ravel()
            self._ride_v = (v[:, None] + np.arange(6)).ravel()
            self._ride_b = np.array([c.b for c in self._riding])
            self._ride_pose = np.array([[0, c.y, c.z, 1, 0, 0, 0] for c in self._riding], dtype=float)
            vel = np.zeros((len(self._riding), 6))
            vel[:, 0] = self.belt_speed
            self._ride_vel = vel.ravel()
            self._ride_key = key
        pose = self._ride_pose
        pose[:, 0] = self._ride_b + s
        self.d.qpos[self._ride_q] = pose.ravel()
        self.d.qvel[self._ride_v] = self._ride_vel

    def _make_physical(self, cap):
        cap.riding = False
        self.pool.set_physical(cap, True)
        self._riding.remove(cap)

    def _check_riding(self):
        tip = self.d.site_xpos[self.sim.mdl.tcp]
        end = self.x1 - 0.003
        for cap in list(self._riding):
            q = self.pool.qadr[cap.slot]
            p = self.d.qpos[q:q + 3]          # xpos lags a step behind a freshly spawned cap
            near = (abs(tip[0] - p[0]) < CATCH_XY + cap.diameter / 2 and abs(tip[1] - p[1]) < CATCH_XY + cap.diameter / 2
                    and tip[2] - (p[2] + cap.height / 2) < CATCH_Z)
            if near or p[0] + cap.diameter / 2 > end:
                self._make_physical(cap)
        # a physical cap that is back at rest on the belt, upright, at belt speed, cup away: riding again
        vb = self.belt_speed
        for cap in self.pool.caps:
            if cap is None or cap.riding or cap.state != "belt" or cap is self.suction.sealed:
                continue
            k = cap.slot
            q, v = self.pool.qadr[k], self.pool.vadr[k]
            p, w = self.d.qpos[q:q + 3], self.d.qvel[v:v + 6]
            rest = self.cfg["cell"]["belt_z"] + cap.height / 2
            far = (abs(tip[0] - p[0]) > CATCH_XY + cap.diameter / 2 + 0.01 or abs(tip[1] - p[1]) > CATCH_XY + cap.diameter / 2 + 0.01
                   or tip[2] - (p[2] + cap.height / 2) > CATCH_Z + 0.01)
            if (far and p[0] + cap.diameter / 2 < end - 0.01 and abs(p[2] - rest) < 0.001 and abs(self.d.qpos[q + 3]) > 0.9998
                    and abs(w[0] - vb) < 0.002 and abs(w[1]) < 0.002 and abs(w[2]) < 0.002 and np.abs(w[3:]).max() < 0.05):
                cap.riding, cap.b, cap.y, cap.z = True, float(p[0]) - self.travel(), float(p[1]), rest
                self.pool.set_physical(cap, False)
                self._riding.append(cap)

    # ---- one MCU tick --------------------------------------------------------------------------------
    def beam_broken(self):
        for cap in self.pool.caps:
            if cap is None or cap.state != "belt":
                continue
            p = self.pool.pos(cap)
            if abs(p[0] - self.beam_x) <= cap.diameter / 2 and p[2] - cap.height / 2 <= self.beam_z <= p[2] + cap.height / 2:
                return True
        return False

    def tick(self, log=True):
        t_us = self.sim.t_us
        self.triggers, self.frames = [], []
        self.vacuum_kpa = self.suction.reading()          # the MCU's sensor sample this tick
        ev = self.io.tick(t_us, self.beam_broken(), self.vacuum_kpa)
        self.suction.set_valve(self.io.valve())
        self._travel0 = self.travel()
        self._spawn(t_us * 1e-6)
        if ev is not None:
            self.stats["triggers"] += 1
            if self.rng.random() < self.missed_trigger:
                self.stats["triggers_lost"] += 1
            else:
                self.triggers.append(ev)
                if self.camera is not None:
                    img, gt = self.camera.capture()
                    if self.rng.random() < self.drop_frames:
                        self.stats["frames_lost"] += 1
                        img = None
                    self.frames.append((ev, img, gt))
                    self._slip(gt)
        self._check_riding()
        self._guard(t_us * 1e-6)
        out = self.sim.tick(log=log)
        if t_us % 2000 == 0:
            self._update_caps(t_us * 1e-6)
        return out

    def _spawn(self, t):
        if self.caps_total is not None and len(self.caps) >= self.caps_total:
            return
        if not self.spawner.due(self.travel()):
            return
        for cap, pos, vel in self.spawner.row(self.travel(), t, self.belt_speed, float(self.o["lighting_jitter"])):
            if self.caps_total is not None and len(self.caps) >= self.caps_total:
                break
            slot = self.pool.free_slot()
            if slot is None:
                cap.notes.append("no free pool slot")
                continue
            cap.slot = slot
            self.pool.place(cap, pos, vel)
            cap.b = float(pos[0]) - self.travel()
            cap.y, cap.z = float(pos[1]), self.cfg["cell"]["belt_z"] + cap.height / 2   # resting on the belt
            self.pool.set_physical(cap, False)
            self._riding.append(cap)
            self.caps.append(cap)

    def _slip(self, gt):
        """Fault: a cap shifts on the belt once, after the photo in which it was last fully visible."""
        if self.slip_mm <= 0:
            return
        for g in gt:
            cap = next((c for c in self.pool.caps if c is not None and c.id == g["id"]), None)
            if cap is None or cap.slipped_mm or cap.state != "belt":
                continue
            if g["pixel"][1] - g["radius_px"] < self.camera.h * 0.15:     # about to leave the view
                a = self.rng.uniform(0, 2 * math.pi)
                r = self.rng.uniform(0.5, 1.0) * self.slip_mm * 1e-3
                q = self.pool.qadr[cap.slot]
                if cap.riding:
                    self._make_physical(cap)
                self.d.qpos[q:q + 2] += [r * math.cos(a), r * math.sin(a)]
                cap.slipped_mm = r * 1e3

    def _guard(self, t):
        """No cap moves faster than 3 m/s (or spins faster than 200 rad/s) in this cell: such a cap is a contact
        solver artefact. It is parked before it can blow the step up, and counted (summary faults_injected.
        sim_artifacts), not hidden."""
        qv = self.d.qvel[self._cap_v]
        bad = (np.abs(qv[:, :3]).max(1) > 3.0) | (np.abs(qv[:, 3:]).max(1) > 200.0)
        for k in np.flatnonzero(bad):
            cap = self.pool.caps[k]
            if cap is None or cap is self.suction.gripped:
                continue
            if cap.state not in ("bin", "overflow", "lost"):
                # past the drive roller a cap can only end in the tote: it is scored as overflow
                cap.state, cap.t_done = ("overflow" if cap.off_belt else "lost"), t
            cap.notes.append("sim artefact: launched by the contact solver")
            self.stats["sim_artifacts"] = self.stats.get("sim_artifacts", 0) + 1
            self.pool.park(cap)

    def _update_caps(self, t):
        """Caps' life. A cap past the chute end is overflow at once and is parked when it drops into the tote;
        a bin keeps its last 2 caps visible; a cap below the tote floor is lost. Parking frees the pool slot
        and the contact solver."""
        tx0, tx1, ty0, ty1, tz0, tz1 = self.tote
        x_chute_start, _, x_chute_end, _ = self.sim.mdl.cell_info["chute"]
        for cap in self.pool.caps:
            if cap is None:
                continue
            if cap.state == "lost" and t - cap.t_done > 1.0:
                self.pool.park(cap)
                continue
            if cap.state == "overflow" and (self.pool.pos(cap)[2] < tz1 or t - cap.t_done > 1.0):
                # scored already; parked once it drops into the tote (its landing among the convex-mesh
                # contacts of the tote spun caps up)
                self.pool.park(cap)
                continue
            if cap.state in ("gripped", "bin", "overflow", "lost"):
                continue
            p = self.pool.pos(cap)
            if cap.state in ("belt", "falling") and p[0] > x_chute_start and not cap.off_belt:
                # over the head of the chute (the real belt has turned down round the roller by then): the cap
                # stops touching the belt tiles, which overhang the chute and would press it through
                cap.off_belt = True
                self.pool.set_physical(cap, True, belt=False)
            if cap.state == "belt" and p[0] > self.x1 and p[2] < self.cfg["cell"]["belt_z"] - 0.005:
                cap.state = "falling"
            if cap.state != "falling":
                continue
            slow = np.linalg.norm(self.pool.vel(cap)) < 0.02
            for k, (bx, by) in enumerate(self.bins):
                over = abs(p[0] - bx) < self.bin_half + 0.005 and abs(p[1] - by) < self.bin_half + 0.005
                if over and not cap.off_belt:
                    # over a bin (beside the belt): static shapes only, as in the chute and the tote; caps
                    # piling up in a bin pressed through each other and the floor until the solver diverged
                    cap.off_belt = True
                    self.pool.set_physical(cap, True, belt=False)
                if abs(p[0] - bx) < self.bin_half and abs(p[1] - by) < self.bin_half and p[2] < self.bins_top and slow:
                    cap.state, cap.bin, cap.t_done = "bin", k, t
                    inside = sorted((c for c in self.pool.caps if c is not None and c.state == "bin" and c.bin == k),
                                    key=lambda c: c.t_done)
                    for old in inside[:-2]:
                        self.pool.park(old)
            if cap.state == "falling" and (p[0] > x_chute_end or (tx0 < p[0] < tx1 and p[2] < tz1)):
                cap.state, cap.t_done = "overflow", t
            if cap.state == "falling" and p[2] < tz0 - 0.05:
                cap.state, cap.t_done = "lost", t

    # ---- labelled frames for perception training (before the run starts) ---------------------------
    def calibration_frames(self, n_frames=12):
        """Frames of known caps (each class and off-colours, random sizes and shades) placed in the camera
        view, with their ground-truth labels: the labelled data a vision pipeline is fitted on. The caps are
        parked again afterwards; call before the run."""
        c = self.cfg["cell"]
        rng = np.random.default_rng(self.calib_seed)        # its own stream: the run's caps stay the same
        spawner = Spawner(self.cfg, self.o, self.colours_cfg, rng)
        cam_rng, self.camera.rng = self.camera.rng, rng
        frames, k = [], 0
        cam_x = c["camera_pos"][0]
        for f in range(n_frames):
            placed = []
            for j, lane in enumerate(range(len(c["lanes_y"]))):
                for row in (-0.035, 0.035):
                    cap, _, _ = spawner.row(0.0, 0.0, 0.0, float(self.o["lighting_jitter"]))[0]
                    cap.id, cap.slot = -1 - k, self.pool.free_slot()
                    k += 1
                    pos = np.array([cam_x + row + rng.uniform(-0.004, 0.004), c["lanes_y"][lane],
                                    c["belt_z"] + cap.height / 2])
                    self.pool.place(cap, pos, np.zeros(3))
                    placed.append(cap)
            mujoco.mj_forward(self.m, self.d)
            img, gt = self.camera.capture()
            frames.append((img, gt))
            for cap in placed:
                self.pool.park(cap)
        self.camera.rng = cam_rng
        mujoco.mj_forward(self.m, self.d)
        return frames

    # ---- what the MCU reports (McuState in Milestone 4) ---------------------------------------------
    def mcu_state(self, out):
        return dict(t_us=self.sim.t_us, conveyor_count=self.io.conveyor_count(), vacuum_kpa=self.vacuum_kpa,
                    vacuum_flags=self.io.vacuum_flags(), fault=int(out.fault), steps=list(out.steps),
                    theta_enc=list(out.theta_enc), following_error=list(out.following_error),
                    frame_id=self.io.frame_id())

    def done(self):
        """All caps spawned, and every one of them has come to rest somewhere."""
        if self.caps_total is None or len(self.caps) < self.caps_total:
            return False
        return all(c.state in ("bin", "overflow", "lost") for c in self.caps)
