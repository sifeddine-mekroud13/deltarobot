"""Suction cup, valve and vacuum sensor (Technical Sheet 11; XGZP6847-class sensor between valve and cup).

Pressure (kPa of vacuum) in the line, first order:
  valve open, cup sealed on a cap: rises toward the reservoir vacuum, time constant set so it crosses
    the grip threshold vacuum_delay_ms after the valve opens;
  valve open, no seal: settles at the leak level;
  valve closed: falls toward 0, time constant so it is below release_kpa release_ms after closing.
Seal: valve open, cup centre within the capture tolerance of the cap centre (xy), and the cup lip between
  seal_gap above the cap top and bellows_stroke below it (the bellows absorbs taller caps).
Grip: when sealed and the vacuum passes grip_kpa, a weld fixes the cap to the platform where it is;
  it lets go when the vacuum falls below release_kpa. A grip_fail fault stops the cup from sealing for
  that pick attempt.
"""
import math

import mujoco
import numpy as np


class Suction:
    def __init__(self, cfg, model, pool, rng, vacuum_delay_ms, grip_fail=0.0, noise=True):
        c = cfg["cell"]
        v, cup = c["vacuum"], c["cup"]
        self.m, self.d = model.m, model.d
        self.pool, self.rng = pool, rng
        self.p_res, self.p_grip, self.p_rel, self.p_leak = v["reservoir_kpa"], v["grip_kpa"], v["release_kpa"], v["leak_kpa"]
        self.tau_on = vacuum_delay_ms * 1e-3 / math.log(self.p_res / (self.p_res - self.p_grip))
        self.tau_off = v["release_ms"] * 1e-3 / math.log(self.p_res / self.p_rel)
        self.noise = v["sensor_noise_kpa"] if noise else 0.0
        self.capture, self.gap, self.stroke = cup["capture_tolerance"], cup["seal_gap"], cup["bellows_stroke"]
        self.grip_fail = float(grip_fail)
        self.tcp = model.tcp
        self.platform = model.platform
        self.eq = self.m.equality("grip").id
        self.p = 0.0
        self.valve = False
        self.sealed = None              # Cap the cup is sealed on
        self.gripped = None             # Cap welded to the platform
        self.attempt_fails = False

    def set_valve(self, on):
        if on and not self.valve:
            self.attempt_fails = self.rng.random() < self.grip_fail      # this pick attempt will not seal
        self.valve = on

    def reading(self):
        """Sensor value the MCU reads (kPa vacuum)."""
        return self.p + (self.rng.normal(0, self.noise) if self.noise else 0.0)

    def _find_seal(self):
        tip = self.d.site_xpos[self.tcp]
        for cap in self.pool.caps:
            if cap is None or cap.state != "belt":
                continue
            pc = self.pool.pos(cap)
            if math.hypot(tip[0] - pc[0], tip[1] - pc[1]) > self.capture:
                continue
            top = pc[2] + cap.height / 2
            if -self.stroke <= tip[2] - top <= self.gap:
                return cap
        return None

    def step(self, dt):
        """Advance by one physics step (before mj_step)."""
        if self.valve:
            if self.sealed is None and not self.attempt_fails:
                self.sealed = self._find_seal()
            target, tau = (self.p_res, self.tau_on) if self.sealed is not None else (self.p_leak, self.tau_on)
        else:
            self.sealed = None if self.gripped is None else self.sealed
            target, tau = 0.0, self.tau_off
        self.p += (target - self.p) * (1 - math.exp(-dt / tau))
        if self.gripped is None and self.sealed is not None and self.p >= self.p_grip:
            self._weld(self.sealed)
        elif self.gripped is not None and self.p < self.p_rel:
            self._unweld()

    def _weld(self, cap):
        m, d = self.m, self.d
        b1, b2 = self.platform, self.pool.body[cap.slot]
        # relative pose of the cap in the platform frame, so the weld holds it where it is
        p1, q1 = d.xpos[b1], d.xquat[b1]
        p2, q2 = d.xpos[b2], d.xquat[b2]
        q1inv = np.zeros(4)
        mujoco.mju_negQuat(q1inv, q1)
        rel_p = np.zeros(3)
        mujoco.mju_rotVecQuat(rel_p, p2 - p1, q1inv)
        rel_q = np.zeros(4)
        mujoco.mju_mulQuat(rel_q, q1inv, q2)
        m.eq_obj2id[self.eq] = b2
        m.eq_data[self.eq, 0:3] = 0                # anchor at the cap's origin
        m.eq_data[self.eq, 3:6] = rel_p
        m.eq_data[self.eq, 6:10] = rel_q
        m.eq_data[self.eq, 10] = 1.0               # torque scale
        d.eq_active[self.eq] = 1
        self.gripped = cap
        cap.state = "gripped"

    def _unweld(self):
        self.d.eq_active[self.eq] = 0
        self.gripped.state = "falling"
        self.gripped = None
        self.sealed = None
