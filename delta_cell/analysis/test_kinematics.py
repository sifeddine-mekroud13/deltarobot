import numpy as np
from kinematics import Delta, task_points

rng = np.random.default_rng(0)
d = Delta(R=0.08, r=0.03, L1=0.12, L2=0.30)


def sample(n):
    return np.column_stack([rng.uniform(-.12, .12, n), rng.uniform(-.12, .12, n), rng.uniform(-.36, -.22, n)])


def test_fk_ik_roundtrip():
    x = sample(10000)
    th, ok = d.ik(x)
    assert ok.mean() > 0.95
    err = np.linalg.norm(d.fk(th[ok]) - x[ok], axis=-1).max()
    assert err < 1e-9, err


def test_jacobian_vs_finite_difference():
    for x in sample(50):
        th, ok = d.ik(x)
        if not ok: continue
        J = d.jacobian(x, th)
        h = 1e-7
        Jn = np.column_stack([(d.fk(th + h*e) - d.fk(th - h*e))/(2*h) for e in np.eye(3)])
        assert np.allclose(J, Jn, rtol=1e-5, atol=1e-8)


def test_ik_rates_consistent_with_fk_rates():
    for x in sample(50):
        th, ok = d.ik(x)
        if not ok: continue
        thd = rng.normal(size=3)*5; thdd = rng.normal(size=3)*200
        x2, xd, xdd = d.fk_rates(th, thd, thdd)
        th2, thd2, thdd2, _ = d.ik_rates(x2, xd, xdd)
        assert np.allclose(thd2, thd, atol=1e-8) and np.allclose(thdd2, thdd, atol=1e-6)


def test_elbow_out_branch():
    th, ok = d.ik(np.array([0, 0, -0.28]))
    assert ok and np.all(th > np.deg2rad(-40)) and np.all(th < np.deg2rad(90))
