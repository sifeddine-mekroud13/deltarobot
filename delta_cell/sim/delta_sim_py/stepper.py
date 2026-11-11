"""Stepper motor + TMC2209 driver, one per arm (Technical Sheet 7.2).

The driver commands an integer microstep position. The rotor is held near it by the magnetic
torque of a two-phase hybrid stepper,

    tau_m = T_max(w) * sin(delta),   delta = p * (theta_cmd_motor - theta_motor)   (electrical rad)

so the small-angle stiffness is p * T_max (from the holding torque), and the torque peaks at
delta = 90 deg electrical = one full step of load angle. Past that the rotor cannot be held: it slips
to the next stable point, 360 deg electrical = 4 full steps away, and keeps that offset. That is a
step loss; it is counted and logged here (the MCU only sees it through the encoders).

T_max(w) is the pull-out torque: the current the TMC2209 can still push through the winding against
back-EMF and inductance at 24 V, times Kt. Formula from analysis/stepper_budget.py, values from
config/robot.yaml (drive.motor):
    V^2 = (I R + Ke w)^2 + (I p w L)^2,  I(w) = min(I_set, root),  T_max = Kt I(w),  Kt = Ke = T_hold / (sqrt2 I_rated)

The rotor inertia is the hinge armature in the MJCF and the viscous damping of the motor goes into
the hinge damping (both integrated implicitly by MuJoCo); this module only returns the magnetic
torque at the motor shaft, which the MJCF actuator multiplies by ratio x belt efficiency.

model = "realistic": as above. model = "ideal": a linear spring with 5x the holding stiffness and damping
at half critical on the speed error (like a servo), no torque limit, no speed fall-off, never loses
steps (the motor does what it is told, up to a small lag)."""

IDEAL_STIFFNESS_X = 5.0
IDEAL_ZETA = 0.5
"""
"""
import math
from dataclasses import dataclass

import numpy as np

TWO_PI = 2 * math.pi


@dataclass
class StepperParams:
    holding_torque: float      # Nm, both phases at rated current
    rated_current: float       # A RMS
    drive_current: float       # A RMS set on the TMC2209
    R: float                   # ohm
    L: float                   # H
    pole_pairs: int
    vbus: float                # V
    steps_per_rev: int
    microsteps: int
    ratio: float               # motor turns per arm turn
    viscous_damping: float     # Nm s/rad at the motor shaft
    model: str = "realistic"

    @classmethod
    def from_robot(cls, cfg, microsteps=None, drive_current=None, model="realistic", viscous_damping=None):
        d, m = cfg["drive"], cfg["drive"]["motor"]
        if model not in ("realistic", "ideal"):
            raise ValueError(f"stepper_model must be 'realistic' or 'ideal', not {model!r}")
        return cls(holding_torque=m["holding_torque"], rated_current=m["rated_current"],
                   drive_current=m["drive_current_rms"] if drive_current is None else drive_current,
                   R=m["phase_resistance"], L=m["phase_inductance"], pole_pairs=m["pole_pairs"], vbus=d["vbus"],
                   steps_per_rev=d["steps_per_rev"], microsteps=d["microsteps"] if microsteps is None else microsteps,
                   ratio=d["ratio"], model=model,
                   viscous_damping=m["viscous_damping"] if viscous_damping is None else viscous_damping)

    @property
    def kt(self):
        """Nm per A peak (= Ke, V s/rad)."""
        return self.holding_torque / (np.sqrt(2) * self.rated_current)

    @property
    def i_peak(self):
        return self.drive_current * np.sqrt(2)

    @property
    def microstep_rad(self):
        """One microstep, at the motor shaft (rad)."""
        return 2 * np.pi / (self.steps_per_rev * self.microsteps)

    @property
    def full_step_rad(self):
        return 2 * np.pi / self.steps_per_rev

    def pullout(self, w_motor):
        """Pull-out torque (Nm) at motor speed w (rad/s); analysis/stepper_budget.py:pullout()."""
        w = np.abs(np.asarray(w_motor, dtype=float))
        we = self.pole_pairs * w
        E = self.kt * w
        a = self.R ** 2 + (we * self.L) ** 2
        disc = (self.R * E) ** 2 - a * (E ** 2 - self.vbus ** 2)
        current = np.clip((-self.R * E + np.sqrt(np.clip(disc, 0, None))) / a, 0, self.i_peak)
        return self.kt * current


class MicroPlyer:
    """TMC2209 step interpolation (MicroPlyer): each incoming 1/16 step is spread over 16 steps of 1/256,
    timed from the interval between the two previous steps, so the motor sees a ramp, not a staircase.
    Positions in input microsteps (float, resolution 1/16 of a microstep)."""

    SUB = 16              # 1/16 -> 1/256
    MAX_RAMP = 0.02       # s, longest interpolation (at lower step rates the driver stops interpolating)

    def __init__(self, n0):
        # plain Python floats: this runs at the physics rate on 3 values, where numpy calls cost more than the maths
        n0 = [float(x) for x in n0]
        self.out, self.start, self.target = list(n0), list(n0), list(n0)
        self.t0 = [0.0] * 3
        self.dur = [1e-9] * 3
        self.last_step = [None] * 3
        self.interval = [self.MAX_RAMP] * 3

    def __call__(self, n_in, t):
        out = self.out
        for i in range(3):
            n = float(n_in[i])
            tgt = self.target[i]
            if n != tgt:
                # expected time to the next step = the last measured step interval
                ls = self.last_step[i]
                self.interval[i] = self.MAX_RAMP if ls is None else min(t - ls, self.MAX_RAMP)
                steps = max(abs(n - tgt), 1.0)
                # Each new step finishes the previous interpolation at once, so the output is at most one
                # input step behind. Several steps within one sample arrived spread over it: all but the
                # newest are done; the newest is ramped over the per-step interval.
                self.start[i] = n - (1.0 if n > tgt else -1.0)
                self.t0[i] = t
                self.dur[i] = self.interval[i] / steps
                self.target[i] = n
                self.last_step[i] = t
            f = (t - self.t0[i]) / self.dur[i]
            f = 0.0 if f < 0.0 else (1.0 if f > 1.0 else f)
            st = self.start[i]
            out[i] = round((st + (self.target[i] - st) * f) * self.SUB) / self.SUB
        return out


class Steppers:
    """The three arm motors. Angles are joint-side unless named _motor."""

    def __init__(self, params: StepperParams, theta_zero):
        self.p = params
        self.theta_zero = np.asarray(theta_zero, dtype=float)   # joint angle at microstep 0 (homing)
        self.slips = np.zeros(3, dtype=int)                      # electrical periods lost, signed
        self.events = []                                         # (t, arm, full steps lost)
        self._J = np.ones(3)                                     # joint inertia, set by the sim (ideal model)
        self._kt, self._ipk = params.kt, params.i_peak
        self._tz = [float(x) for x in self.theta_zero]

    def motor_angle(self, theta_joint):
        return self.p.ratio * (np.asarray(theta_joint) - self.theta_zero)

    def load_angle(self, n_cmd, theta_joint):
        """Electrical load angle (rad), command minus rotor, before unwrapping the slips."""
        return self.p.pole_pairs * (np.asarray(n_cmd) * self.p.microstep_rad - self.motor_angle(theta_joint))

    def ideal_gains(self, joint_inertia):
        """Ideal motor: stiffness per electrical rad, damping (Nm s/rad at the motor) at IDEAL_ZETA."""
        k_e = IDEAL_STIFFNESS_X * self.p.kt * self.p.i_peak            # Nm per electrical rad
        k_m = k_e * self.p.pole_pairs                                    # Nm per motor rad
        J_m = np.asarray(joint_inertia) / self.p.ratio ** 2              # inertia seen at the motor
        return k_e, 2 * IDEAL_ZETA * np.sqrt(k_m * J_m)

    def torque(self, n_cmd, theta_joint, omega_joint, t=0.0, omega_cmd_joint=None, ideal_c=None):
        """Magnetic torque at the motor shafts (Nm) and the pull-out torque available at this speed."""
        p = self.p
        if p.model == "ideal":
            w_motor = p.ratio * np.asarray(omega_joint)
            delta = self.load_angle(n_cmd, theta_joint)
            k_e, c = self.ideal_gains(self._J) if ideal_c is None else ideal_c
            w_cmd = p.ratio * np.asarray(omega_cmd_joint if omega_cmd_joint is not None else omega_joint)
            return k_e * delta + c * (w_cmd - w_motor), np.full(3, np.inf)
        # scalar maths: runs at the physics rate on 3 values (same equations as load_angle / pullout)
        tau, t_max = [0.0] * 3, [0.0] * 3
        pp, us, ratio = p.pole_pairs, p.microstep_rad, p.ratio
        for i in range(3):
            delta = pp * (n_cmd[i] * us - ratio * (theta_joint[i] - self._tz[i]))
            tm = self._pullout1(ratio * omega_joint[i])
            # The rotor settles in the electrical period nearest to it. slips = round(delta / 2 pi): each
            # change is a slip of one period (positive = rotor fell behind the command).
            k = round((delta - TWO_PI * self.slips[i]) / TWO_PI)
            if k:
                self.events.append((float(t), i, int(4 * k)))     # 4 full steps per electrical period
                self.slips[i] += k
            tau[i] = tm * math.sin(delta)
            t_max[i] = tm
        return tau, t_max

    def _pullout1(self, w_motor):
        """StepperParams.pullout for one speed, in scalar maths (called at the physics rate)."""
        p = self.p
        w = abs(w_motor)
        we = p.pole_pairs * w
        E = self._kt * w
        a = p.R * p.R + (we * p.L) ** 2
        disc = (p.R * E) ** 2 - a * (E * E - p.vbus * p.vbus)
        i = (-p.R * E + math.sqrt(disc if disc > 0 else 0.0)) / a
        return self._kt * (0.0 if i < 0 else (self._ipk if i > self._ipk else i))

    @property
    def missed_full_steps(self):
        """Net full steps lost per arm (signed: + = rotor behind the command)."""
        return 4 * self.slips

    @property
    def slipped_full_steps(self):
        """Every slip counted, whatever its direction (a slip forward then back nets to 0 but is two step losses)."""
        out = np.zeros(3, dtype=int)
        for _, arm, n in self.events:
            out[arm] += abs(n)
        return out

    def joint_damping(self):
        """Motor viscous damping reflected to the joint, for the MJCF hinge damping (Nm s/rad)."""
        return self.p.viscous_damping * self.p.ratio ** 2
