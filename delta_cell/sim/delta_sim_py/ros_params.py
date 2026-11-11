"""Parameters for the ROS 2 nodes, derived from robot.yaml, the MJCF and the run options (Milestone 4).

The motion node (C++) gets the PlannerConfig as flat ROS parameters. They are computed here with the same
planner_config() the no-ROS task uses, so both runs plan with identical numbers; the launch file writes them
to <run>/motion_params.yaml. The mass model comes from the MJCF bodies and the pull-out curve from the stepper
parameters (drive_current, microsteps, stepper_model), as in the sim.
"""
import numpy as np
import yaml

from .robot import Robot
from .sim import DeltaSim
from .task import planner_config


def motion_params(opts):
    robot = Robot.from_yaml()
    cfg = robot.cfg
    # the same stepper parameters as the cell sim; no cell needed for the home pose and the period
    sim = DeltaSim(robot, shaper=opts["shaper"], stepper_model=opts["stepper_model"],
                   microsteps=int(opts["microsteps"]), drive_current=float(opts["drive_current"]),
                   following_error_stop_deg=float(opts["following_error_stop"]), encoder_noise=False)
    pc = planner_config(robot, opts, sim)
    g, c = cfg["geometry"], cfg["cell"]
    mm, dl = pc.mass, pc.drive
    bins = [[float(bx), float(c["bins_y"]), float(c["pick_z"])] for bx in c["bins_x"]]
    p = dict(
        geometry_R=g["R"], geometry_r=g["r"], geometry_L1=g["L1"], geometry_L2=g["L2"],
        geometry_phi=[float(v) for v in np.deg2rad(g["phi_deg"])],
        pick_z=pc.pick_z, place_z=pc.place_z, lift=pc.lift, dwell=pc.dwell, a_max=pc.a_max,
        bins=[v for b in bins for v in b],
        window_x0=pc.window_x0, window_x1=pc.window_x1, X0=pc.X0, Y0=pc.Y0,
        mm_per_step=pc.mm_per_step, belt_speed=pc.belt_speed,
        lead_us=int(pc.lead_us), grip_wait_us=int(pc.grip_wait_us), period_us=int(pc.period_us),
        max_retries=int(pc.max_retries), tracking=bool(pc.tracking), sizing=bool(pc.sizing),
        park=[float(v) for v in sim.home], start=[float(v) for v in sim.home],
        mass_m_platform=mm.m_platform, mass_m_rod_bar=mm.m_rod_bar, mass_m_rod_end=mm.m_rod_end,
        mass_I_arm=mm.I_arm, mass_arm_mx=mm.arm_mx, mass_arm_mz=mm.arm_mz, mass_J_armature=mm.J_armature,
        mass_gear=mm.gear, mass_ratio=mm.ratio, mass_damping=mm.damping, mass_friction=mm.friction, mass_g=mm.g,
        drive_kt=dl.kt, drive_i_peak=dl.i_peak, drive_R=dl.R, drive_L=dl.L, drive_vbus=dl.vbus,
        drive_pole_pairs=int(dl.pole_pairs), drive_margin=dl.margin,
        payload=pc.payload,
    )
    return {k: (float(v) if isinstance(v, (float, np.floating)) else v) for k, v in p.items()}


def write_motion_params(opts, path, node="motion"):
    yaml.safe_dump({node: {"ros__parameters": motion_params(opts)}}, open(path, "w"), sort_keys=False)
    return path
