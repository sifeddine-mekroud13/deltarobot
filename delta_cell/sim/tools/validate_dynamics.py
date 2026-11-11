"""Checks delta_core's inverse dynamics (core/include/delta_core/dynamics.hpp) against MuJoCo
(Technical Sheet 15, validation 1: simulated joint torques must match the dynamic model within a few percent).

The MJCF's three motors are switched, on the loaded model only, to stiff PD servos on the tracking
error that MuJoCo integrates implicitly (natural frequency ~300 Hz, critically damped). They make the hinges follow the IK
of a planned move closely, and the actuator force they need is the motor torque the mechanism requires
for that motion (friction, damping, armature and gravity included). It is compared with
delta_core.motor_torque() evaluated on the planned move.

  python sim/tools/validate_dynamics.py     # several layout moves -> results/m2/dynamics_check.json
"""
import json
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import delta_core  # noqa: E402
from delta_sim_py.dynamics import mass_model  # noqa: E402
from delta_sim_py.model import Model  # noqa: E402
from delta_sim_py.robot import ROOT, Robot  # noqa: E402

F_SERVO_HZ = 300.0


def compare(robot, p0, p1, lift, a_max, payload=0.0, v0=(0, 0, 0), v1=(0, 0, 0)):
    mdl = Model(belt=False)          # rigid drive: the model is rigid-body
    m, d = mdl.m, mdl.d
    J = 1.5e-3                                                    # hinge-side inertia scale for the gains (kg m^2)
    k_joint = J * (2 * np.pi * F_SERVO_HZ) ** 2
    gear = mdl.gear[0]
    kp, kv = k_joint / gear ** 2, 2 * np.sqrt(k_joint * J) / gear ** 2
    # Euler for this check (only joint damping implicit): implicitfast treats the servo's velocity gain implicitly,
    # which acts like an extra inertia kv gear^2 dt (~1e-3 kg m^2 per joint here) that the reported
    # actuator force then includes. The robot sim itself has no velocity gain on its actuators.
    m.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
    for a in mdl.act:
        m.actuator_gaintype[a] = mujoco.mjtGain.mjGAIN_FIXED
        m.actuator_gainprm[a, 0] = kp
        m.actuator_biastype[a] = mujoco.mjtBias.mjBIAS_AFFINE
        m.actuator_biasprm[a, :3] = [0.0, -kp, -kv]
        m.actuator_ctrlrange[a] = [-1e3, 1e3]
    if payload:
        m.body_mass[mdl.platform] += payload
    kin = robot.kin
    home = d.xpos[mdl.platform].copy()
    hold = np.array(kin.ik(list(home)))

    def run(t_end, target):
        """target(t) -> (theta, theta_dot). MuJoCo's affine bias damps the absolute speed; adding
        (kv/kp) theta_dot to the set point makes it damp the speed error instead (a PD on the error)."""
        out = []
        while d.time < t_end - 1e-12:
            th, thd = target(d.time + m.opt.timestep)
            d.ctrl[mdl.act] = gear * (th + kv / kp * thd)
            mujoco.mj_step(m, d)
            out.append((d.time, d.actuator_force[mdl.act].copy()))
        return out

    def follow(g, t0):
        def f(t):
            p, v, a = g.eval(min(max(t - t0, 0.0), g.duration()))
            th, thd, _ = kin.ik_rates(p, v, a)
            return np.array(th), (np.array(thd) if 0 <= t - t0 <= g.duration() else np.zeros(3))
        return f

    run(0.2, lambda t: (hold, np.zeros(3)))
    g = delta_core.GateMove.plan(list(home), list(p0), 0.0, 10.0)            # go to the start
    run(d.time + g.duration() + 0.2, follow(g, d.time))
    mv = delta_core.GateMove.plan(list(p0), list(p1), lift, a_max, v_start=list(v0), v_end=list(v1))
    t0 = d.time
    rec = run(t0 + mv.duration(), follow(mv, t0))
    mm = mass_model(robot.cfg, motor_damping=0.0)       # the MJCF hinge damping only, as in this model
    t = np.array([r[0] for r in rec]) - t0
    sim_tau = np.array([r[1] for r in rec])
    model_tau = np.array([delta_core.motor_torque(kin, mm, payload, *mv.eval(tk))[0] for tk in t])
    k = (t > 0.005) & (t < mv.duration() - 0.005)           # leave out the servo's start transient
    peak = np.abs(model_tau[k]).max(0)
    err = np.abs(sim_tau[k] - model_tau[k]).max(0)
    rms = np.sqrt(np.mean((sim_tau[k] - model_tau[k]) ** 2, axis=0))
    return dict(D_mm=float(np.hypot(*(np.array(p1) - p0)[:2]) * 1e3), T_s=mv.duration(), payload_kg=payload,
                peak_model_Nm=peak.tolist(), peak_sim_Nm=np.abs(sim_tau[k]).max(0).tolist(),
                max_err_Nm=err.tolist(), max_err_pct_of_peak=(100 * err / peak.max()).tolist(),
                rms_err_pct_of_peak=(100 * rms / peak.max()).tolist())


def main():
    robot = Robot.from_yaml()
    cases = [((0, 0.08, 0), "transfer lane 0 x=+80 -> bin 0", 0.020),
             ((2, -0.08, 3), "transfer lane 2 x=-80 -> bin 3", 0.020),
             ((1, 0.0, 1), "transfer lane 1 x=0 -> bin 1", 0.0)]
    out = []
    for (lane, x, b), name, payload in cases:
        r = compare(robot, robot.pick_point(x, lane), robot.bin_point(b), robot.cfg["motion"]["lift"],
                    robot.cfg["motion"]["a_max"], payload=payload)
        r["case"] = name
        out.append(r)
        print(f"{name:34s} payload {payload*1e3:4.0f} g: peak model {max(r['peak_model_Nm']):.3f} Nm, "
              f"sim {max(r['peak_sim_Nm']):.3f} Nm; max error {max(r['max_err_pct_of_peak']):.1f} % of peak, "
              f"rms {max(r['rms_err_pct_of_peak']):.1f} %")
    os.makedirs(os.path.join(ROOT, "results", "m2"), exist_ok=True)
    json.dump(out, open(os.path.join(ROOT, "results", "m2", "dynamics_check.json"), "w"), indent=1)
    return out


if __name__ == "__main__":
    main()
