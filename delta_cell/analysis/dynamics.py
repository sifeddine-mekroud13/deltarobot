"""Inverse dynamics by the principle of virtual work.

exact():   every lower arm is a uniform slender rod between elbow E and platform joint P
           (consistent mass terms m/3, m/6), upper arm tube as a rod from the fixed pivot,
           point masses for blocks/ball joints, platform as a translating point mass.
           Exact for rigid slender links (rod spin about its own axis neglected).
lumped():  textbook simplification: lower-arm mass split, fraction f at the elbow,
           (1-f) at the platform. Used to show which simplification is safe for feedforward.
Both return joint-side torque (Nm), positive = drives theta positive (arm down).
"""
import numpy as np
import params as P
from kinematics import ROT


class Masses:
    def __init__(self, L1, L2, payload=P.M_PAYLOAD, I_joint_extra=0.0):
        self.m_rod = P.LAMBDA_LOWER*L2 + P.M_SPRINGS          # per arm
        self.m_tube = P.LAMBDA_UPPER*L1
        self.m_elbow = P.M_ELBOW_BLOCK + 2*P.M_BALL             # at E
        self.m_plat = P.M_PLATFORM + P.M_TOOL + payload + 6*P.M_BALL
        self.I_hub = P.I_HUB + I_joint_extra                    # pivot-centred inertia (hub, pulley)


def _common(d, x, xd, xdd, th, thd, thdd):
    E = [d.elbow(i, th[..., i]) for i in range(3)]
    dE = [d.d_elbow(i, th[..., i]) for i in range(3)]
    ddE = [d.dd_elbow(i, th[..., i]) for i in range(3)]
    Edd = [dE[i]*thdd[..., i][..., None] + ddE[i]*thd[..., i][..., None]**2 for i in range(3)]
    J = d.jacobian(x, th)                                      # (...,3,3) dx/dtheta
    return E, dE, Edd, J


def exact(d, m, x, xd, xdd, th, thd, thdd, return_rod_forces=False):
    E, dE, Edd, J = _common(d, x, xd, xdd, th, thd, thdd)
    g = P.GVEC
    fP_total = m.m_plat*(xdd - g)
    tau = np.zeros(th.shape)
    fP_rods = []
    for i in range(3):
        fE = m.m_rod*(Edd[i]/3 + xdd/6 - g/2)                  # rod, elbow end
        fP = m.m_rod*(Edd[i]/6 + xdd/3 - g/2)                  # rod, platform end
        fP_rods.append(fP)
        fP_total = fP_total + fP
        fE = fE + m.m_elbow*(Edd[i] - g) + m.m_tube*(Edd[i]/3 - g/2)   # elbow block + upper tube
        tau[..., i] = np.sum(fE*dE[i], -1) + m.I_hub*thdd[..., i]
    tau = tau + np.einsum('...ji,...j->...i', J, fP_total)
    if not return_rod_forces:
        return tau
    # axial rod forces from platform equilibrium: sum F_i u_i = m_p (xdd - g) + sum fP_i
    U = np.stack([d.pjoint(i, x) - E[i] for i in range(3)], -1)/d.L2   # columns u_i (E->P)
    F = np.linalg.solve(U, (m.m_plat*(xdd - g) + sum(fP_rods))[..., None])[..., 0]   # >0 compression
    return tau, F, E, U


def lumped(d, m, x, xd, xdd, th, thd, thdd, f=0.5):
    E, dE, Edd, J = _common(d, x, xd, xdd, th, thd, thdd)
    g = P.GVEC
    mp = m.m_plat + 3*(1 - f)*m.m_rod
    tau = np.zeros(th.shape)
    I_arm = m.I_hub + m.m_tube*d.L1**2/3 + (m.m_elbow + f*m.m_rod)*d.L1**2
    for i in range(3):
        grav = -(m.m_tube*d.L1/2 + (m.m_elbow + f*m.m_rod)*d.L1)*P.G*np.cos(th[..., i])
        tau[..., i] = I_arm*thdd[..., i] + grav
    tau = tau + np.einsum('...ji,...j->...i', J, mp*(xdd - g))
    return tau


def energy(d, m, x, xd, th, thd):
    """Kinetic + potential energy with the same mass model as exact() (for the power-balance test)."""
    T = 0.5*m.m_plat*np.sum(xd*xd, -1)
    V = m.m_plat*P.G*x[..., 2]
    for i in range(3):
        E = d.elbow(i, th[..., i]); vE = d.d_elbow(i, th[..., i])*thd[..., i][..., None]
        T += m.m_rod/6*(np.sum(vE*vE, -1) + np.sum(vE*xd, -1) + np.sum(xd*xd, -1))
        T += 0.5*m.m_elbow*np.sum(vE*vE, -1) + m.m_tube/6*np.sum(vE*vE, -1)
        T += 0.5*m.I_hub*thd[..., i]**2
        V += P.G*(m.m_rod*(E[..., 2] + x[..., 2])/2 + m.m_elbow*E[..., 2] + m.m_tube*E[..., 2]/2)
    return T, V
