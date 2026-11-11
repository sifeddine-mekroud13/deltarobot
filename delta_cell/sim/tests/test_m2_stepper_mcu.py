"""Milestone 2: stepper + TMC2209 model, virtual MCU, and the robot running in MuJoCo."""
import os
import sys

import mujoco
import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "analysis"))
sys.path.insert(0, os.path.join(ROOT, "sim", "tools"))
import delta_core  # noqa: E402
from delta_sim_py.cycles import Feeder, plan_sequence  # noqa: E402
from delta_sim_py.model import MJCF  # noqa: E402
from delta_sim_py.robot import Robot  # noqa: E402
from delta_sim_py.sensors import Encoders  # noqa: E402
from delta_sim_py.sim import DeltaSim  # noqa: E402
from delta_sim_py.stepper import MicroPlyer, StepperParams, Steppers  # noqa: E402
from delta_sim_py.virtual_mcu import StepTimers  # noqa: E402

ROBOT = Robot.from_yaml()
CFG = ROBOT.cfg
P = StepperParams.from_robot(CFG)
WORST = (0, 0.080, 0)


# ---------------------------------------------------------------- stepper and driver models

def test_pullout_is_the_stepper_budget_formula():
    import stepper_budget as sb   # analysis/stepper_budget.py (its motor constants match robot.yaml drive.motor)
    # the analysis assumed 1.5 A RMS; robot.yaml now sets 1.4 A, so compare the formula at the analysis' current
    p_sb = StepperParams.from_robot(CFG, drive_current=sb.I_PK / np.sqrt(2))
    for rpm in (0, 300, 552, 748, 803, 836, 1000, 1500):
        w = rpm * 2 * np.pi / 60
        assert p_sb.pullout(w) == pytest.approx(float(sb.pullout(w)), rel=1e-12)
    assert P.pullout(0.0) == pytest.approx(P.kt * P.drive_current * np.sqrt(2))


def test_scalar_pullout_matches_vector():
    s = Steppers(P, np.zeros(3))
    for w in np.linspace(0, 150, 31):
        assert s._pullout1(w) == pytest.approx(float(P.pullout(w)), rel=1e-12)


def test_holding_stiffness_and_pullout_angle():
    s = Steppers(P, np.zeros(3))
    tmax = P.pullout(0.0)
    # small load angle: stiffness p * T_max per motor radian
    th = -1e-5 / P.ratio
    tau, _ = s.torque([0.0, 0.0, 0.0], [th] * 3, [0.0] * 3)
    assert tau[0] / 1e-5 == pytest.approx(P.pole_pairs * tmax, rel=1e-6)
    # torque peaks at one full step of load angle (90 deg electrical)
    full = P.full_step_rad / P.ratio
    tau_full, _ = Steppers(P, np.zeros(3)).torque([0.0] * 3, [-full] * 3, [0.0] * 3)
    assert tau_full[0] == pytest.approx(tmax, rel=1e-9)


def test_slip_counts_four_full_steps():
    s = Steppers(P, np.zeros(3))
    # rotor falls 3 full steps behind (270 deg electrical): it now sits nearer the next equilibrium
    behind = 3 * P.full_step_rad / P.ratio
    s.torque([0.0] * 3, [-behind, 0.0, 0.0], [0.0] * 3, t=0.5)
    assert s.missed_full_steps.tolist() == [4, 0, 0]
    assert s.events == [(0.5, 0, 4)]
    # and it slips back: net 0, but two step losses
    s.torque([0.0] * 3, [0.0, 0.0, 0.0], [0.0] * 3, t=0.6)
    assert s.missed_full_steps.tolist() == [0, 0, 0]
    assert s.slipped_full_steps.tolist() == [8, 0, 0]


def test_step_timers_space_pulses_evenly():
    tm = StepTimers([0.0, 0.0, 0.0])
    issued = []
    for k in range(40):                                   # 0.27 microsteps per ms, fractional targets
        issued += tm.tick([0.27 * (k + 1)] * 3, 5)[:, 0].tolist()
    t_steps = np.flatnonzero(np.diff(issued)) * 0.2       # ms
    gaps = np.diff(t_steps)
    # 1 / 0.27 = 3.7 ms, within the 0.2 ms physics sampling (integer targets gave 3 and 4 ms bursts)
    assert gaps.min() >= 3.7 - 0.2 - 1e-9 and gaps.max() <= 3.7 + 0.2 + 1e-9
    assert tm.pos[0] == pytest.approx(0.27 * 40)


def test_microplyer_ramps_and_never_lags_more_than_one_step():
    mp = MicroPlyer([0, 0, 0])
    tm = StepTimers([0.0, 0.0, 0.0])
    out, inp = [], []
    for k in range(60):
        for j, n in enumerate(tm.tick([0.5 * (k + 1)] * 3, 5).tolist()):
            o = mp(n, k * 1e-3 + (j + 0.5) * 2e-4)
            out.append(o[0])
            inp.append(n[0])
    out, inp = np.array(out), np.array(inp)
    assert (np.abs(inp - out) <= 1.0 + 1e-12).all()
    assert (np.diff(out) >= 0).all()                          # monotonic for a monotonic input
    assert np.allclose(out * 16, np.round(out * 16))          # 1/256 resolution
    assert len(np.unique(out)) > 4 * len(np.unique(inp))       # interpolated, not a staircase


def test_encoders_quantise_to_12_bits():
    enc = Encoders(CFG, np.random.default_rng(0), noise=False)
    th = np.array([0.0, 0.5, 1.2])
    c = enc.read(th)
    assert enc.counts == 4096
    assert np.all((c >= 0) & (c < 4096))
    assert np.allclose(enc.zero + (c + 0.5) * enc.lsb, th, atol=enc.lsb / 2 + 1e-12)


# ---------------------------------------------------------------- sim set-up

def test_rates_and_inertia_are_not_doubled():
    sim = DeltaSim(ROBOT, belt=False)
    assert sim.n_sub == 5 and sim.period_us == 1000                     # 5 kHz physics, 1 kHz MCU
    raw = mujoco.MjModel.from_xml_path(MJCF)
    assert np.allclose(sim.mdl.m.dof_armature, raw.dof_armature)        # rotor inertia only in the MJCF armature
    extra = sim.mdl.m.dof_damping[sim.mdl.vadr] - raw.dof_damping[sim.mdl.vadr]
    assert np.allclose(extra, CFG["drive"]["motor"]["viscous_damping"] * CFG["drive"]["ratio"] ** 2)


def test_belt_is_a_series_spring_with_the_armature_on_the_motor_side():
    from delta_sim_py.model import belt_stiffness
    b = CFG["drive"]["belt"]
    k = 2 * b["EA"] * b["r_arm_pulley"] ** 2 / b["span"]
    assert belt_stiffness(CFG) == pytest.approx(k) and 2000 < k < 2700        # ~2335 Nm/rad at the arm
    sim = DeltaSim(ROBOT)
    raw = mujoco.MjModel.from_xml_path(MJCF)
    m = sim.mdl.m
    arm, rot = sim.mdl.vadr, sim.mdl.mvadr
    assert np.allclose(m.dof_armature[arm], 0) and np.allclose(m.dof_armature[rot], raw.dof_armature[raw.joint("j1").dofadr[0]])
    assert np.allclose([m.tendon_stiffness[m.tendon(f"belt{i}").id] for i in (1, 2, 3)], k)
    # the motors drive the rotor hinges; holding still, rotor: gear tau_m = k (q_rotor - q_arm)
    sim.run_until(0.3)
    stretch = sim.mdl.d.qpos[sim.mdl.mqadr] - sim.mdl.d.qpos[sim.mdl.qadr]
    tau_rotor = sim.mdl.d.actuator_force[sim.mdl.act] * sim.mdl.gear
    assert np.allclose(stretch, tau_rotor / k, atol=2e-6)


def test_dynamics_model_matches_mujoco():
    import validate_dynamics
    r = validate_dynamics.compare(ROBOT, ROBOT.pick_point(0.08, 0), ROBOT.bin_point(0), CFG["motion"]["lift"],
                                  CFG["motion"]["a_max"], payload=0.02)
    assert max(r["rms_err_pct_of_peak"]) < 5.0                    # Section 15: within a few percent
    assert max(r["peak_sim_Nm"]) == pytest.approx(max(r["peak_model_Nm"]), rel=0.03)


def test_sizing_keeps_every_layout_move_within_the_pullout_margin():
    from delta_sim_py.dynamics import Sizer
    import report_m2
    sz = Sizer(ROBOT)
    lay = report_m2.layout_cycles(ROBOT, sz)
    unsized = report_m2.layout_cycles(ROBOT, None)
    assert lay["moves_reduced"] > 0 and lay["a_min"] < CFG["motion"]["a_max"]
    assert lay["worst_cycle_s"] >= unsized["worst_cycle_s"]
    c = CFG["cell"]
    for lane, b, x in ((0, 0, 0.08), (2, 3, -0.08), (1, 1, 0.0)):
        segs = plan_sequence(ROBOT, ROBOT.pick_point(x, lane), [(lane, x, b)] * 2, 0, sizer=sz)
        for s in segs:
            if s.kind in ("approach", "transfer"):
                assert sz.use(s.move, s.kind == "transfer") <= CFG["drive"]["pullout_margin"] + 1e-6
                assert s.a_used <= CFG["motion"]["a_max"]


def test_shaper_uses_identified_mode():
    f, z = CFG["motion"]["shaper_f_hz"], CFG["motion"]["shaper_zeta"]
    assert f is not None and z is not None, "run sim/tools/identify_mode.py --write"
    assert DeltaSim(ROBOT).mcu.config.shaper_on is False                # off by default
    sh = DeltaSim(ROBOT, shaper=True).mcu.config.shaper
    assert sh.t2 == pytest.approx(1 / (2 * f * np.sqrt(1 - z * z)))


def test_hold_under_gravity():
    lsb = 360.0 / CFG["encoder"]["counts_per_rev"]
    sim = DeltaSim(ROBOT, seed=0, encoder_noise=False).run_until(0.3)
    L = sim.log.finish()
    assert np.linalg.norm(L["platform"][-1] - sim.home) < 0.15e-3
    assert np.degrees(np.abs(L["following_error"]).max()) < 1.5 * lsb       # quantisation only
    assert sim.mcu.fault() == delta_core.Fault.None_
    noisy = DeltaSim(ROBOT, seed=0).run_until(0.3).log.finish()
    fe = np.degrees(np.abs(noisy["following_error"]).max())
    assert fe < 0.5 * CFG["motion"]["following_error_stop_deg"]             # noise never trips the stop


def _run(caps, a_max, seed=0, sized=True, **kw):
    from delta_sim_py.dynamics import Sizer
    sim = DeltaSim(ROBOT, seed=seed, **kw)
    sim.run_until(0.1)
    segs = plan_sequence(ROBOT, sim.home, caps, sim.t_us + 5000, a_max=a_max,
                         sizer=Sizer(ROBOT, sim.params) if sized else None)
    sim.run_until(segs[-1].t1 + 0.05, feed=Feeder(segs))
    return sim, segs


def test_deterministic():
    a, _ = _run([(1, 0.0, 2)], 40.0, seed=3)
    b, _ = _run([(1, 0.0, 2)], 40.0, seed=3)
    La, Lb = a.log.finish(), b.log.finish()
    for k in ("platform", "tau", "theta", "following_error"):
        assert np.array_equal(La[k], Lb[k])


def test_worst_case_cycles_at_40_no_missed_steps():
    import report_m2
    sim, segs = _run([WORST, WORST], 40.0)
    s = report_m2.analyze(sim, segs, ROBOT)[0]
    assert sim.mcu.fault() == delta_core.Fault.None_
    assert sim.missed_steps().tolist() == [0, 0, 0]
    assert s["cycles_done"] == 2
    assert s["move_path_err_max_mm"] < 0.5
    assert s["pick_xy_contact_max_mm"] < 0.5          # capture tolerance is +-4.5 mm (Section 11.1)
    assert s["residual_osc_max_mm"] < 0.2              # Section 10 criterion
    assert 0.3 < s["util_max"] < 1.0
    # the cup lands on the bin and holds
    L = sim.log.finish()
    assert np.linalg.norm(L["platform"][-1] - ROBOT.bin_point(0)) < 0.2e-3


def test_sizing_prevents_the_step_loss_at_60():
    sim, _ = _run([WORST, WORST], 60.0)
    assert sim.missed_steps().tolist() == [0, 0, 0] and sim.mcu.fault() == delta_core.Fault.None_


def test_following_error_stop_when_steps_are_lost():
    sim, _ = _run([WORST], 60.0, sized=False)
    L = sim.log.finish()
    assert sim.missed_steps().sum() > 0
    assert sim.mcu.fault() == delta_core.Fault.FollowingError
    k = int(np.argmax(L["fault"] > 0))
    assert np.degrees(np.abs(L["following_error"][k]).max()) > CFG["motion"]["following_error_stop_deg"]
    # targets frozen after the stop
    assert np.array_equal(L["theta_cmd"][k], L["theta_cmd"][-1])


def test_identify_mode_fit_recovers_a_known_mode():
    import identify_mode
    t = np.arange(0, 0.25, 2e-4)
    a = identify_mode.damped(t, 30.0, 0.05, 74.0, 0.4, 0.0)
    r = identify_mode.fit(t, a)
    assert r["f_hz"] == pytest.approx(74.0, rel=1e-3) and r["zeta"] == pytest.approx(0.05, rel=1e-2)
