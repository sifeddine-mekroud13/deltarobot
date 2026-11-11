"""Benchmark pick-and-place move: horizontal transfer D with lift H ("gate" path).
Both axes use the 7th-order rest-to-rest polynomial (zero velocity, acceleration and jerk at the ends),
the vertical lift rises over the first half and falls over the second half, which blends the corners.
The duration T is solved so the peak Cartesian acceleration equals a_max."""
import numpy as np


def q7(tau):
    t = np.clip(tau, 0, 1)
    return np.stack([35*t**4 - 84*t**5 + 70*t**6 - 20*t**7,
                     140*t**3 - 420*t**4 + 420*t**5 - 140*t**6,
                     420*t**2 - 1680*t**3 + 2100*t**4 - 840*t**5])


def gate(T, D, H, n=801):
    t = np.linspace(0, T, n)
    s, sd, sdd = q7(t/T); sd, sdd = sd/T, sdd/T**2
    h = T/2
    up = q7(t/h); dn = q7((T - t)/h)
    z = np.where(t <= h, up[0], dn[0])*H
    zd = np.where(t <= h, up[1]/h, -dn[1]/h)*H
    zdd = np.where(t <= h, up[2]/h**2, dn[2]/h**2)*H
    return t, np.stack([D*s, 0*s, z], -1), np.stack([D*sd, 0*s, zd], -1), np.stack([D*sdd, 0*s, zdd], -1)


def duration_for_accel(D, H, a_max):
    _, _, _, a1 = gate(1.0, D, H)
    return np.sqrt(np.linalg.norm(a1, axis=-1).max()/a_max)


def placed(T, D, H, start, heading, n=801):
    """Gate move starting at 'start' (3,), heading angle in the xy plane."""
    t, p, v, a = gate(T, D, H, n)
    c, s = np.cos(heading), np.sin(heading)
    Rm = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return t, p @ Rm.T + start, v @ Rm.T, a @ Rm.T
