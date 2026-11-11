"""Budget drivetrain check: NEMA 17 stepper (17HS19-2004S1) + TMC2209 + GT2 belt, same geometry and moves.
Pull-out torque from the phase equation of a 2-phase PM machine with the drive at full bus voltage:
  V^2 = (I R + E)^2 + (I w_e L)^2,  E = Ke w_m,  T = Kt I   (Kt = Ke, peak phase quantities)
Steppers lose steps instead of saturating gracefully, so the load must stay below DERATE x pull-out torque."""
import json, os
import numpy as np
import params as P
from kinematics import Delta
from dynamics import Masses
from design import moves, joint_traj, OUT

T_HOLD, I_RATED, R_PH, L_PH = 0.59, 2.0, 1.6, 3.0e-3       # StepperOnline 17HS19-2004S1 datasheet
POLE_PAIRS = 50                                            # 1.8 deg hybrid stepper
J_ROT = 8.2e-6                                             # kg m^2 ASSUMPTION, typical 48 mm NEMA17 (82 g cm^2)
KT = T_HOLD/(np.sqrt(2)*I_RATED)                           # Nm per A peak (holding torque is 2 phases at I_rated)
I_PK = 1.5*np.sqrt(2)                                      # TMC2209 set to 1.5 A RMS (2 A RMS max, passive cooling)
VBUS = 24.0                                                # TMC2209 max 29 V
DERATE = 0.5
Z_SMALL, PITCH = 20, 0.002                                 # GT2 20T motor pulley
RHO_PULLEY = 700.0; PULLEY_T = 0.010


def pullout(w_m):
    w_e = POLE_PAIRS*np.abs(w_m)
    E = KT*np.abs(w_m)
    a = R_PH**2 + (w_e*L_PH)**2
    disc = (R_PH*E)**2 - a*(E**2 - VBUS**2)
    I = np.clip((-R_PH*E + np.sqrt(np.clip(disc, 0, None)))/a, 0, I_PK)
    return KT*I


def check(d, z_top, N, a_max, m):
    T, mvs = moves(d, z_top, a_max)
    zb = N*Z_SMALL; rb = zb*PITCH/(2*np.pi); rs = Z_SMALL*PITCH/(2*np.pi)
    Ib = 0.5*RHO_PULLEY*np.pi*PULLEY_T*rb**4; Is = 0.5*2700*np.pi*PULLEY_T*rs**4
    util = 0; nmax = 0; Fb = 0; tj_pk = 0
    for mv in mvs:
        jt = joint_traj(d, mv, m)
        tj = jt['tau'] + Ib*jt['thdd'] + P.TAU_FRICTION_JOINT*np.sign(jt['thd'])
        tm = tj/(N*0.95) + (J_ROT + Is)*N*jt['thdd']
        wm = N*jt['thd']
        util = max(util, (np.abs(tm)/(DERATE*pullout(wm))).max())
        nmax = max(nmax, np.abs(wm).max()*60/(2*np.pi)); tj_pk = max(tj_pk, np.abs(tj).max())
        Fb = max(Fb, np.abs(tj).max()/rb)
    return dict(N=N, a=a_max, util=float(util), n_max_rpm=float(nmax), belt_F=float(Fb), r_big_mm=rb*1e3,
                T_move=T, ppm=60/(2*(T + P.DWELL)), tau_joint_peak=float(tj_pk))


if __name__ == '__main__':
    o = json.load(open(os.path.join(OUT, 'design.json'))); g = o['chosen']
    d = Delta(g['R'], P.R_PLATFORM, g['L1'], g['L2'])
    m = Masses(d.L1, d.L2)
    curve = [dict(rpm=n, T=float(pullout(n*2*np.pi/60))) for n in (0, 100, 200, 300, 400, 600, 800, 1000, 1500, 2000)]
    res = dict(pullout_curve=curve, T_max_lowspeed=float(KT*I_PK))
    best = {}
    for N in (1, 2, 3, 4, 5, 6):
        lo, hi = 1.0, 120.0
        for _ in range(25):                                # bisection on the highest feasible acceleration
            mid = 0.5*(lo + hi)
            (lo, hi) = (mid, hi) if check(d, g['z_top'], N, mid, m)['util'] <= 1 else (lo, mid)
        best[N] = check(d, g['z_top'], N, lo, m)
    res['max_accel_by_ratio'] = best
    res['at_50'] = {N: check(d, g['z_top'], N, 50.0, m) for N in (3, 4)}
    json.dump(res, open(os.path.join(OUT, 'stepper_budget.json'), 'w'), indent=1, default=float)
    print(json.dumps(res, indent=1, default=float))
