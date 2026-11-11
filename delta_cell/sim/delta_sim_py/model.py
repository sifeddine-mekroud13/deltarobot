"""Loads the MJCF copied from the CAD (sim/models/delta_cell.xml) and applies the sim-side settings.

The file itself is never edited. Changes on the loaded model only:
  - belt (belt=True, default): the MJCF couples motor and arm rigidly (gear + hinge armature). Each arm
    gets a rotor hinge on its axis carrying the armature (rotor + 20T pulley, reflected), driven by the
    motor, and joined to the arm hinge by a fixed-tendon spring of the GT2 belt stiffness
    k = 2 EA r^2 / span (robot.yaml drive.belt). The AS5600 stays on the arm shaft.
  - cell (cell=True, Milestone 3): belt tiles, caps, bins, chute, tote, camera, lights (cell_model.py)
  - hinge damping += motor viscous damping reflected through the belt (on the rotor hinge)
  - actuator ctrlrange = the torque the stepper model can produce (the stepper model limits it)
Frame compliance is not modelled: the base is fixed to the world.
"""
import os

import mujoco
import numpy as np

from .robot import ROOT, load

MJCF = os.path.join(ROOT, "sim", "models", "delta_cell.xml")
HINGES = ("j1", "j2", "j3")
MOTORS = ("m1", "m2", "m3")


def belt_stiffness(cfg):
    """GT2 arm stage stiffness at the arm (Nm/rad): 2 EA r^2 / span."""
    b = cfg["drive"]["belt"]
    return 2 * b["EA"] * b["r_arm_pulley"] ** 2 / b["span"]


def _add_belt(spec, k):
    for i in (1, 2, 3):
        arm, j = spec.body(f"arm{i}"), spec.joint(f"j{i}")
        rotor = spec.worldbody.add_body(name=f"rotor{i}", pos=arm.pos, quat=arm.quat)
        rotor.mass, rotor.inertia, rotor.ipos = 1e-6, [1e-12] * 3, [0, 0, 0]   # inertia: the armature below
        rotor.add_joint(name=f"r{i}", type=mujoco.mjtJoint.mjJNT_HINGE, axis=j.axis, ref=j.ref,
                        armature=j.armature)
        j.armature = 0.0
        t = spec.add_tendon(name=f"belt{i}", stiffness=k, springlength=[0.0, 0.0])
        t.wrap_joint(f"r{i}", 1.0)
        t.wrap_joint(f"j{i}", -1.0)
        spec.actuator(f"m{i}").target = f"r{i}"


class Model:
    def __init__(self, path=MJCF, belt=True, cfg=None, cell=False):
        cfg = cfg or load()
        self.belt, self.cell = belt, cell
        self.k_belt = belt_stiffness(cfg) if belt else None
        self.cell_info = None
        if belt or cell:
            spec = mujoco.MjSpec.from_file(path)
            if belt:
                _add_belt(spec, self.k_belt)
            if cell:
                from .cell_model import add_cell
                self.cell_info = add_cell(spec, cfg, path)
            self.m = spec.compile()
        else:
            self.m = mujoco.MjModel.from_xml_path(path)
        self.d = mujoco.MjData(self.m)
        m = self.m
        if cell:
            from .cell_model import strip_sample_caps
            mujoco.mj_forward(m, self.d)
            self.cell_info["sample_cap_faces_removed"] = strip_sample_caps(m, self.d, cfg)
        self.qadr = np.array([m.joint(j).qposadr[0] for j in HINGES])      # arm hinges (encoders)
        self.vadr = np.array([m.joint(j).dofadr[0] for j in HINGES])
        motor_j = ("r1", "r2", "r3") if belt else HINGES                      # where the motors act
        self.mqadr = np.array([m.joint(j).qposadr[0] for j in motor_j])
        self.mvadr = np.array([m.joint(j).dofadr[0] for j in motor_j])
        self.act = np.array([m.actuator(a).id for a in MOTORS])
        self.gear = m.actuator_gear[self.act, 0].copy()
        self.platform = m.body("platform").id
        self.tcp = m.site("platform_tcp").id
        self.imu = m.site("platform_imu").id
        self.acc_adr = m.sensor_adr[m.sensor("imu_acc").id]
        mujoco.mj_forward(m, self.d)

    def add_hinge_damping(self, c):
        """Motor-side damping: on the rotor hinge with the belt, else on the arm hinge."""
        self.m.dof_damping[self.mvadr] += c

    def set_torque_limit(self, tau_max):
        self.m.actuator_ctrlrange[self.act] = [-tau_max, tau_max]

    @property
    def theta(self):
        return self.d.qpos[self.qadr].copy()

    @property
    def omega(self):
        return self.d.qvel[self.vadr].copy()

    @property
    def motor_theta(self):
        """Motor side, in arm-angle units (the rotor hinge with the belt)."""
        return self.d.qpos[self.mqadr].copy()
