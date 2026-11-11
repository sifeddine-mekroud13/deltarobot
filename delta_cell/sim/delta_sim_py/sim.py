"""Robot simulation: MuJoCo physics at robot.yaml sim.timestep (5 kHz), the virtual MCU at
motion.rate_hz (1 kHz), stepper motors, encoders and the platform accelerometer.

Deterministic: everything runs on the simulated MCU clock (t_us), randomness from one seeded
generator, no wall-clock time anywhere in the loop.

Per MCU tick:
  1. read the encoders (hinge angles, AS5600 quantisation and noise);
  2. MCU tick: following-error check, shaped path, IK -> microstep targets for the next tick;
  3. n_sub physics steps: the step timers move each motor toward its target, the stepper model
     turns microstep command + rotor state into motor torque, MuJoCo integrates.
"""
import math

import mujoco
import numpy as np

from . import sensors
from .model import Model
from .robot import Robot
from .stepper import MicroPlyer, StepperParams, Steppers
from .virtual_mcu import StepTimers, mcu_config

import delta_core


class Log:
    """One row per MCU tick, written into preallocated arrays (appending copies to lists cost more
    than the physics). finish() returns the filled part as a dict of arrays."""

    FIELDS = dict(
        t=(),                # s, MCU time at the tick
        p_cmd=(3,),          # shaped command for t + 1 tick (platform ball plane)
        platform=(3,),       # platform body origin (ball plane centre), world, at t + 1 tick
        tcp=(3,),            # suction cup tip site, world
        tilt_deg=(),
        theta=(3,),          # hinge angles (rad)
        theta_cmd=(3,),      # from the step targets
        following_error=(3,),  # as the MCU measures it (rad)
        tau=(3,),            # motor torque, largest |value| in the tick (Nm)
        tau_avail=(3,),      # pull-out torque at that instant's speed (Nm)
        w_motor=(3,),        # rad/s at the motor shaft
        accel=(3,),          # platform linear acceleration, world (m/s^2)
        active_id=(),
        fault=(),
    )

    def __init__(self, capacity=4096):
        self.n = 0
        self.a = {k: np.zeros((capacity,) + sh) for k, sh in self.FIELDS.items()}

    def row(self):
        """Index of a new row (grows the arrays when full)."""
        if self.n == len(self.a["t"]):
            self.a = {k: np.concatenate([v, np.zeros_like(v)]) for k, v in self.a.items()}
        self.n += 1
        return self.n - 1

    def __len__(self):
        return self.n

    @property
    def t(self):
        return self.a["t"][:self.n]

    def finish(self):
        out = {k: v[:self.n].copy() for k, v in self.a.items()}
        out["active_id"] = out["active_id"].astype(np.int64)
        out["fault"] = out["fault"].astype(np.int64)
        return out


class DeltaSim:
    def __init__(self, robot=None, *, shaper=False, stepper_model="realistic", microsteps=None, drive_current=None,
                 following_error_stop_deg=None, encoder_noise=True, seed=0, shaper_f_hz=None, shaper_zeta=None,
                 motor_damping=None, microplyer=None, belt=True, cell=False):
        self.robot = robot or Robot.from_yaml()
        cfg = self.robot.cfg
        if shaper_f_hz is not None or shaper_zeta is not None:      # override (identification, sweeps)
            cfg = {**cfg, "motion": {**cfg["motion"], "shaper_f_hz": shaper_f_hz, "shaper_zeta": shaper_zeta}}
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self.mdl = Model(belt=belt, cfg=cfg, cell=cell)
        m, d = self.mdl.m, self.mdl.d
        if abs(m.opt.timestep - cfg["sim"]["timestep"]) > 1e-12:
            raise ValueError("MJCF timestep differs from robot.yaml sim.timestep")
        period = 1.0 / cfg["motion"]["rate_hz"]
        self.n_sub = int(round(period / m.opt.timestep))
        if abs(self.n_sub * m.opt.timestep - period) > 1e-12:
            raise ValueError("control period is not a whole number of physics steps")
        self.period_us = int(round(period * 1e6))

        # Home = the reference pose of the MJCF (platform at the build pose); step count 0 there.
        self.home = d.xpos[self.mdl.platform].copy()
        theta_zero = self.robot.kin.ik(list(self.home))
        if theta_zero is None or np.abs(np.array(theta_zero) - self.mdl.theta).max() > 1e-6:
            raise ValueError("MJCF reference pose does not match the IK of its platform position")
        self.theta_zero = np.array(theta_zero)

        self.params = StepperParams.from_robot(cfg, microsteps=microsteps, drive_current=drive_current,
                                               model=stepper_model, viscous_damping=motor_damping)
        self.steppers = Steppers(self.params, self.theta_zero)
        self.mdl.add_hinge_damping(self.steppers.joint_damping())
        if stepper_model == "ideal":
            # hinge inertia incl. rotor, reflected through gear = ratio x efficiency
            self.steppers._J = self._joint_inertia() / (self.mdl.gear / self.params.ratio)
            self._ideal = self.steppers.ideal_gains(self.steppers._J)
            self.mdl.set_torque_limit(1e3)
        else:
            self.mdl.set_torque_limit(self.params.kt * self.params.i_peak)
        self.encoders = sensors.Encoders(cfg, self.rng, noise=encoder_noise)
        self.mcu = delta_core.Mcu(mcu_config(cfg, self.theta_zero, [self.encoders.zero] * 3, shaper=shaper,
                                             microsteps=microsteps, following_error_stop_deg=following_error_stop_deg),
                                  list(self.home))
        self.n_prev = np.array(self.mcu.steps(), dtype=np.int64)
        self.timers = StepTimers(self.n_prev)          # starts at the home target (integer = fractional there)
        use_mp = cfg["drive"].get("microplyer", False) if microplyer is None else microplyer
        self.microplyer = MicroPlyer(self.n_prev) if use_mp else None
        self.t_us = 0
        self.log = Log()
        self._ideal = getattr(self, "_ideal", None)
        # the stepper sees the motor side (rotor hinge with the belt model)
        self._qadr, self._vadr = [int(a) for a in self.mdl.mqadr], [int(a) for a in self.mdl.mvadr]
        self._act = [int(a) for a in self.mdl.act]
        self.on_substep = None      # optional fn(sim, j) after every physics step (physics-rate logging)
        self.pre_substep = None     # optional fn(sim, j) before every physics step (cell: belt, suction)

    def _joint_inertia(self):
        M = np.zeros((self.mdl.m.nv, self.mdl.m.nv))
        d = self.mdl.d
        mujoco.mj_fullM(self.mdl.m, d, M)   # hinge rows only: arm + rotor (armature), loop closure not included
        v, mv = self.mdl.vadr, self.mdl.mvadr
        return M[v, v] + (self.mdl.m.dof_armature[mv] if self.mdl.belt else 0.0)

    @property
    def t(self):
        return self.t_us * 1e-6

    def push(self, cmd):
        return self.mcu.push(cmd, self.t_us)

    def tick(self, log=True):
        m, d, mdl = self.mdl.m, self.mdl.d, self.mdl
        qadr, vadr, act = self._qadr, self._vadr, self._act
        qpos, qvel, ctrl = d.qpos, d.qvel, d.ctrl
        enc = self.encoders.read(qpos[mdl.qadr])
        out = self.mcu.tick(self.t_us, enc.tolist())
        n_next = np.array(out.steps, dtype=np.int64)
        # commanded joint speed over this tick (steps issued / tick), for the ideal motor's damping
        w_cmd = (n_next - self.n_prev) * self.params.microstep_rad / self.params.ratio / (self.period_us * 1e-6)
        ideal = self._ideal
        tau_pk, avail = [0.0, 0.0, 0.0], [math.inf] * 3
        t0, dt = self.t, m.opt.timestep
        # plain Python values in this loop: it runs at the physics rate on 3 values
        for j, n_cmd in enumerate(self.timers.tick(out.steps_frac, self.n_sub).tolist()):
            theta = [qpos[a] for a in qadr]
            omega = [qvel[a] for a in vadr]
            if self.microplyer is not None:
                n_cmd = self.microplyer(n_cmd, t0 + (j + 0.5) * dt)
            tau, t_max = self.steppers.torque(n_cmd, theta, omega, t=t0 + j * dt, omega_cmd_joint=w_cmd, ideal_c=ideal)
            for i in range(3):
                ti = float(tau[i])
                ctrl[act[i]] = ti
                if abs(ti) > abs(tau_pk[i]):
                    tau_pk[i], avail[i] = ti, float(t_max[i])
            if self.pre_substep is not None:
                self.pre_substep(self, j)
            mujoco.mj_step(m, d)
            if self.on_substep is not None:
                self.on_substep(self, j)
        self.n_prev = n_next
        if log:
            L = self.log
            k = L.row()
            a = L.a
            a["t"][k] = t0
            a["p_cmd"][k] = out.p_cmd
            a["platform"][k] = d.xpos[mdl.platform]
            a["tcp"][k] = d.site_xpos[mdl.tcp]
            a["tilt_deg"][k] = 2 * math.degrees(math.acos(min(1.0, abs(d.xquat[mdl.platform, 0]))))
            a["theta"][k] = qpos[mdl.qadr]
            a["theta_cmd"][k] = out.theta_cmd
            a["following_error"][k] = out.following_error
            a["tau"][k] = tau_pk
            a["tau_avail"][k] = avail
            a["w_motor"][k] = self.params.ratio * qvel[mdl.mvadr]
            a["accel"][k] = sensors.platform_linear_accel(m, d, mdl.imu, mdl.acc_adr)
            a["active_id"][k] = out.active_id
            a["fault"][k] = int(out.fault)
        self.t_us += self.period_us
        return out

    def run_until(self, t_end_s, feed=None, log=True, on_tick=None):
        """Tick until MCU time t_end_s. feed(sim) is called before every tick to stream moves."""
        while self.t_us < int(round(t_end_s * 1e6)):
            if feed is not None:
                feed(self)
            out = self.tick(log=log)
            if on_tick is not None:
                on_tick(self)
            if out.fault != delta_core.Fault.None_ and feed is not None and getattr(feed, "stop_on_fault", True):
                break
        return self

    def missed_steps(self):
        """Full steps lost per arm, every slip counted (see Steppers.slipped_full_steps)."""
        return self.steppers.slipped_full_steps
