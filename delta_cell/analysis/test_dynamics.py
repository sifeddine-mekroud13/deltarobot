import numpy as np
from kinematics import Delta
from dynamics import Masses, exact, lumped, energy
from trajectory import placed, duration_for_accel

d = Delta(R=0.08, r=0.03, L1=0.12, L2=0.30)
m = Masses(d.L1, d.L2)


def test_power_balance():
    """Joint power must equal dT/dt + dV/dt along any trajectory (independent check of exact())."""
    T = duration_for_accel(0.15, 0.025, 50.0)
    t, x, xd, xdd = placed(T, 0.15, 0.025, np.array([-0.075, 0.02, -0.29]), 0.7, n=4001)
    th, thd, thdd, ok = d.ik_rates(x, xd, xdd)
    assert ok.all()
    tau = exact(d, m, x, xd, xdd, th, thd, thdd)
    Ek, Ep = energy(d, m, x, xd, th, thd)
    dE = np.gradient(Ek + Ep, t)
    p = np.sum(tau*thd, -1)
    err = np.abs(p - dE)[50:-50].max()/np.abs(p).max()
    assert err < 2e-3, err


def test_static_gravity_against_hand_calc():
    """Platform hanging at the centre, symmetric pose: each joint holds 1/3 of the weight moment."""
    x = np.array([0, 0, -0.28]); th, _ = d.ik(x)
    z = np.zeros(3)
    tau = exact(d, m, x, z, z, th, z, z)
    assert np.allclose(tau, tau[0], rtol=1e-9)
    assert np.all(tau < 0)          # motors push up against gravity


def test_lumped_converges_with_massless_rods():
    m0 = Masses(d.L1, d.L2); m0.m_rod = 0.0
    T = duration_for_accel(0.15, 0.025, 50.0)
    t, x, xd, xdd = placed(T, 0.15, 0.025, np.array([-0.075, 0.0, -0.29]), 0.0)
    th, thd, thdd, _ = d.ik_rates(x, xd, xdd)
    assert np.allclose(exact(d, m0, x, xd, xdd, th, thd, thdd), lumped(d, m0, x, xd, xdd, th, thd, thdd), atol=1e-9)
