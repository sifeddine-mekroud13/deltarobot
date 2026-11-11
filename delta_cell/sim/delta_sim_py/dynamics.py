"""Mass model for delta_core's inverse dynamics and move sizing (core/include/delta_core/dynamics.hpp),
built from the MJCF bodies (CAD masses, centres and inertias) and robot.yaml (drive, payload, margin).

Each rod is split into a uniform bar plus a point mass at each end so that mass, centre and transverse
inertia equal the CAD rod's: I_perp = m L^2/12 + m_end L^2/3  ->  m_end = 3 (I_perp - m L^2/12) / L^2.
"""
import mujoco
import numpy as np

import delta_core

from .model import MJCF


def mass_model(cfg, mjcf=MJCF, motor_damping=None):
    """MassModel from the CAD bodies. motor_damping (Nm s/rad, motor side) defaults to robot.yaml."""
    m = mujoco.MjModel.from_xml_path(mjcf)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    g = cfg["geometry"]
    mm = delta_core.MassModel()
    mm.m_platform = float(m.body_mass[m.body("platform").id])
    # rod (all six are the same part)
    r = m.body("rod1a").id
    mass, L2 = float(m.body_mass[r]), g["L2"]
    I_perp = float(np.sort(m.body_inertia[r])[1:].mean())          # the two transverse principal moments
    m_end = 3 * (I_perp - mass * L2 ** 2 / 12) / L2 ** 2
    mm.m_rod_end, mm.m_rod_bar = m_end, mass - 2 * m_end
    # upper arm about its hinge (body y axis through the body origin)
    a = m.body("arm1").id
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.body_iquat[a])
    R = R.reshape(3, 3)
    I_body = R @ np.diag(m.body_inertia[a]) @ R.T                     # inertia at the centre, body axes
    c, ma = m.body_ipos[a], float(m.body_mass[a])
    mm.I_arm = float(I_body[1, 1] + ma * (c[0] ** 2 + c[2] ** 2))
    mm.arm_mx, mm.arm_mz = ma * float(c[0]), ma * float(c[2])
    j = m.joint("j1")
    mm.J_armature = float(m.dof_armature[j.dofadr[0]])
    mm.gear = float(m.actuator_gear[m.actuator("m1").id, 0])
    mm.ratio = float(cfg["drive"]["ratio"])
    c_m = cfg["drive"]["motor"]["viscous_damping"] if motor_damping is None else motor_damping
    mm.damping = float(m.dof_damping[j.dofadr[0]]) + c_m * mm.ratio ** 2
    mm.friction = float(m.dof_frictionloss[j.dofadr[0]])
    mm.g = float(-m.opt.gravity[2])
    return mm


def drive_limit(params, cfg):
    """DriveLimit (pull-out curve and margin) from the stepper parameters and robot.yaml."""
    dl = delta_core.DriveLimit()
    dl.kt, dl.i_peak, dl.R, dl.L, dl.vbus = params.kt, params.i_peak, params.R, params.L, params.vbus
    dl.pole_pairs = int(params.pole_pairs)
    dl.margin = float(cfg["drive"]["pullout_margin"])
    return dl


class Sizer:
    """Per-move acceleration sizing (delta_core.size_move): a move's a_max is lowered until the
    rigid-body motor torque stays <= drive.pullout_margin x pull-out at every instant (Technical Sheet 7.2).
    Transfers carry robot.yaml masses.payload_design; approaches carry nothing."""

    def __init__(self, robot, params=None, motor_damping=None):
        from .stepper import StepperParams
        cfg = robot.cfg
        self.kin = robot.kin
        self.mass = mass_model(cfg, motor_damping=motor_damping)
        self.drive = drive_limit(params or StepperParams.from_robot(cfg), cfg)
        self.payload = float(cfg["masses"]["payload_design"])

    def plan(self, p0, target, lift, a_max, v_start, v_end, carrying):
        g, a_used = delta_core.size_move(list(p0), list(target), lift, a_max, list(v_start), list(v_end),
                                         self.kin, self.mass, self.drive, self.payload if carrying else 0.0)
        return g, a_used

    def use(self, move, carrying, n=401):
        """Peak |tau| / pull-out over the move (the margin is 1 / this)."""
        return delta_core.drive_use(move, self.kin, self.mass, self.drive, self.payload if carrying else 0.0, n) \
            * self.drive.margin
