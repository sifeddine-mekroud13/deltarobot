"""Geometry synthesis + drive sizing. Run: python3 design.py  -> results/design.json + figures."""
import json, itertools, os
import numpy as np
import params as P
from kinematics import Delta, task_points, ROT
from dynamics import Masses, exact, lumped
from trajectory import placed, duration_for_accel

OUT = os.path.join(os.path.dirname(__file__), 'results'); os.makedirs(OUT, exist_ok=True)


# ------------------------------------------------------------------ stage 1: kinematic synthesis
def kin_metrics(d, pts):
    th, ok = d.ik(pts)
    if not ok.all(): return None
    if (th < P.THETA_MIN).any() or (th > P.THETA_MAX).any(): return None
    worst_cone = 0.0
    for i in range(3):
        s = np.stack([d.pjoint(i, x) for x in pts]) - d.elbow(i, th[:, i])
        t = ROT[i][:, 1]
        dev = np.arcsin(np.abs(s @ t)/d.L2)
        worst_cone = max(worst_cone, dev.max())
    if worst_cone > P.BALL_CONE: return None
    J = d.jacobian(pts, th)
    sv = np.linalg.svd(J, compute_uv=False)
    kappa = sv[:, 0]/sv[:, -1]
    return dict(kappa_max=float(kappa.max()), kappa_mean=float(kappa.mean()),
                sigma_min=float(sv[:, -1].min()),      # m/rad: worst-direction speed per joint rad/s
                sigma_max=float(sv[:, 0].max()), cone_deg=float(np.rad2deg(worst_cone)),
                th_min=float(np.rad2deg(th.min())), th_max=float(np.rad2deg(th.max())))


def synthesis():
    base = task_points(n_r=5, n_a=12, n_z=4)
    rows = []
    for R, L1, L2 in itertools.product(np.arange(0.06, 0.121, 0.01), np.arange(0.08, 0.181, 0.01),
                                       np.arange(0.20, 0.421, 0.02)):
        d = Delta(R, P.R_PLATFORM, L1, L2)
        best = None
        for zt in np.arange(-0.10, -0.55, -0.01):
            pts = base + np.array([0, 0, zt])
            m = kin_metrics(d, pts)
            if m and (best is None or m['kappa_max'] < best['kappa_max']):
                best = dict(m, z_top=float(zt))
        if best:
            rows.append(dict(R=round(R, 3), L1=round(L1, 3), L2=round(L2, 3), **best))
    return rows


# ------------------------------------------------------------------ stage 2: dynamics + drive
def pulley_inertia(N):
    if N <= 1: return 0.0, 0.0, 0.0
    zb = N*P.Z_SMALL
    rb = zb*P.HTD_PITCH/(2*np.pi)
    rs = P.Z_SMALL*P.HTD_PITCH/(2*np.pi)
    Ib = 0.5*P.RHO_PULLEY_EFF*np.pi*P.PULLEY_T*rb**4
    Is = 0.5*2700*np.pi*P.PULLEY_T*rs**4               # aluminium motor pulley
    return Ib, Is, rb


def moves(d, z_top, a_max):
    T = duration_for_accel(P.CYCLE_D, P.CYCLE_H, a_max)
    out = []
    for zb in (z_top - P.TASK_STROKE, z_top - P.CYCLE_H):
        for rho in (0.0, 0.04):
            for ca in (np.arange(0, 360, 60) if rho > 0 else [0]):
                c = np.array([rho*np.cos(np.deg2rad(ca)), rho*np.sin(np.deg2rad(ca)), zb])
                for hd in np.deg2rad(np.arange(0, 180, 30)):
                    u = np.array([np.cos(hd), np.sin(hd), 0])
                    out.append(placed(T, P.CYCLE_D, P.CYCLE_H, c - u*P.CYCLE_D/2, hd, n=601))
    return T, out


def joint_traj(d, mv, m):
    t, x, xd, xdd = mv
    th, thd, thdd, ok = d.ik_rates(x, xd, xdd)
    tau, F, E, U = exact(d, m, x, xd, xdd, th, thd, thdd, return_rod_forces=True)
    return dict(t=t, x=x, xd=xd, xdd=xdd, th=th, thd=thd, thdd=thdd, tau=tau, F=F, ok=ok.all(), E=E, U=U)


def motor_side(jt, N, Vbus, Jrot=P.J_ROTOR):
    Ib, Is, rb = pulley_inertia(N)
    eta = 1.0 if N <= 1 else P.ETA_BELT
    tj = jt['tau'] + Ib*jt['thdd'] + P.TAU_FRICTION_JOINT*np.sign(jt['thd'])
    tm = tj/(N*eta) + (Jrot + Is)*N*jt['thdd']
    n_rpm = N*jt['thd']*60/(2*np.pi)
    n_free = P.KV*Vbus*P.M_MOD
    t_avail = np.minimum(P.I_DESIGN_PEAK*P.KT, np.clip((n_free - np.abs(n_rpm))/P.GRAD, 0, None))
    return tm, n_rpm, t_avail, n_free, tj, rb


def evaluate(d, z_top, N, Vbus, a_max, masses=None, Jrot=P.J_ROTOR, keep=False):
    m = masses or Masses(d.L1, d.L2)
    T, mvs = moves(d, z_top, a_max)
    peak_util = 0; i_peak = 0; n_peak = 0; sq = []; tj_peak = 0; F_comp = 0; F_tens = 0; worst = None
    for mv in mvs:
        jt = joint_traj(d, mv, m)
        if not jt['ok']: return None
        tm, n, ta, nf, tj, rb = motor_side(jt, N, Vbus, Jrot)
        u = np.max(np.abs(tm)/np.maximum(ta, 1e-9))
        if u > peak_util: peak_util, worst = u, (jt, tm, n, ta)
        i_peak = max(i_peak, np.abs(tm).max()/P.KT); n_peak = max(n_peak, np.abs(n).max())
        sq.append(np.trapezoid((tm/P.KT)**2, jt['t'], axis=0))
        tj_peak = max(tj_peak, np.abs(tj).max())
        F_comp = max(F_comp, jt['F'].max()); F_tens = min(F_tens, jt['F'].min())
    # duty cycle: every move followed by a dwell holding the end pose (gravity torque)
    hold = np.abs(worst[0]['tau'][-1])/(N*(1.0 if N <= 1 else P.ETA_BELT))/P.KT
    i_rms = np.sqrt((np.mean(sq, 0) + hold**2*P.DWELL)/(T + P.DWELL)).max()
    res = dict(N=N, Vbus=Vbus, a_max=a_max, T_move=T, peak_util=float(peak_util), i_peak=float(i_peak),
               i_rms=float(i_rms), n_peak_rpm=float(n_peak), n_free_rpm=float(P.KV*Vbus*P.M_MOD),
               tau_joint_peak=float(tj_peak), rod_F_comp=float(F_comp), rod_F_tens=float(F_tens),
               cycle_s=float(2*(T + P.DWELL)), picks_per_min=float(60/(2*(T + P.DWELL))))
    if N > 1:
        Ib, Is, rb = pulley_inertia(N)
        res.update(belt_F_peak=float(tj_peak/rb), belt_T_work=float(P.BELT_TWORK), r_big_mm=float(rb*1e3))
    if keep: res['_worst'] = worst
    return res


def joint_inertia(d, z_top, N):
    """Load-side effective joint inertia at the workspace centre (diag of M(q)), excl. rotor."""
    m = Masses(d.L1, d.L2, I_joint_extra=pulley_inertia(N)[0])
    x = np.array([0, 0, z_top - P.TASK_STROKE/2]); th, _ = d.ik(x)
    z = np.zeros(3)
    def tau_of(thdd):
        x_, xd, xdd = d.fk_rates(th, z, thdd)
        return exact(d, m, x_, xd, xdd, th, z, thdd)
    t0 = tau_of(z)
    return np.array([(tau_of(e) - t0)[k] for k, e in enumerate(np.eye(3))])


def best_ratio(d, z_top, Vbus, a_max, Ns=range(1, 13)):
    rows = [r for N in Ns if (r := evaluate(d, z_top, N, Vbus, a_max))]
    feas = [r for r in rows if r['peak_util'] < 1 and r['i_rms'] < P.I_DESIGN_RMS]
    key = lambda r: max(r['peak_util'], r['i_rms']/P.I_DESIGN_RMS)
    return rows, (min(feas, key=key) if feas else min(rows, key=key))


def lumped_error(d, z_top, a_max):
    m = Masses(d.L1, d.L2)
    T, mvs = moves(d, z_top, a_max)
    out = {}
    for f in (0.5, 2/3, 1/3):
        e = 0; pk = 0
        for mv in mvs:
            t, x, xd, xdd = mv
            th, thd, thdd, _ = d.ik_rates(x, xd, xdd)
            te = exact(d, m, x, xd, xdd, th, thd, thdd); tl = lumped(d, m, x, xd, xdd, th, thd, thdd, f)
            e = max(e, np.abs(te - tl).max()); pk = max(pk, np.abs(te).max())
        out[f'{f:.3f}'] = dict(max_abs_err_Nm=float(e), pct_of_peak=float(100*e/pk))
    return out


def structure(d, res):
    """Rod buckling, ball-joint spring preload, upper-arm deflection, belt natural frequency."""
    I_rod = np.pi*(0.006**4 - 0.004**4)/64
    Pcr = np.pi**2*P.E_CF*I_rod/d.L2**2
    F_per_tube_c = res['rod_F_comp']/2; F_per_tube_t = -res['rod_F_tens']/2
    I_up = np.pi*(0.012**4 - 0.010**4)/64
    defl = res['rod_F_comp']*d.L1**3/(3*P.E_CF*I_up)       # tip deflection, full rod force normal (bound)
    return dict(buckling_load_N=float(Pcr), rod_tube_comp_N=float(F_per_tube_c),
                buckling_SF=float(Pcr/max(F_per_tube_c, 1e-9)), rod_tube_tension_N=float(F_per_tube_t),
                spring_preload_min_N=float(2*F_per_tube_t), upper_arm_tip_defl_mm_bound=float(defl*1e3))


def belt_dynamics(d, z_top, N, Jrot=P.J_ROTOR):
    if N <= 1: return {}
    Ib, Is, rb = pulley_inertia(N)
    Jl = joint_inertia(d, z_top, N)
    k_th = 2*P.BELT_EA/P.BELT_SPAN*rb**2
    Jm = (Jrot + Is)*N**2
    f = np.sqrt(k_th*(1/Jl + 1/Jm))/(2*np.pi)
    return dict(J_load=Jl.tolist(), J_rotor_reflected=float(Jm), inertia_ratio=float(Jl.mean()/Jm),
                N_inertia_match=float(np.sqrt(Jl.mean()/(Jrot + Is))), k_theta=float(k_th),
                f_belt_Hz=float(f.min()))


if __name__ == '__main__':
    syn = synthesis()
    syn.sort(key=lambda r: r['kappa_max'])
    print('feasible geometries:', len(syn), 'best kappa', syn[0]['kappa_max'])
    kbest = syn[0]['kappa_max']
    cands = [r for r in syn if r['kappa_max'] <= 1.10*kbest and r['R'] >= 0.07]
    cands.sort(key=lambda r: r['L1'] + r['L2'])
    cands = cands[:12]
    stage2 = []
    for c in cands:
        d = Delta(c['R'], P.R_PLATFORM, c['L1'], c['L2'])
        rows, b = best_ratio(d, c['z_top'], 24.0, P.A_TARGET, Ns=range(1, 11))
        stage2.append(dict(geom=c, best=b))
        print(c['R'], c['L1'], c['L2'], 'kappa', round(c['kappa_max'], 3), 'N', b['N'],
              'util', round(b['peak_util'], 3), 'Irms', round(b['i_rms'], 1))
    pick = min(stage2, key=lambda s: max(s['best']['peak_util'], s['best']['i_rms']/P.I_DESIGN_RMS))
    g = pick['geom']; d = Delta(g['R'], P.R_PLATFORM, g['L1'], g['L2'])
    out = dict(synthesis_count=len(syn), synthesis_top=syn[:30], stage2=stage2, chosen=g)
    sweeps = {}
    for V in (24.0, 48.0):
        for a in (P.A_TARGET, P.A_STRETCH):
            rows, b = best_ratio(d, g['z_top'], V, a, Ns=range(1, 13))
            sweeps[f'{int(V)}V_{int(a)}'] = dict(rows=rows, best=b)
    out['sweeps'] = sweeps
    out['lumped_error'] = lumped_error(d, g['z_top'], P.A_TARGET)
    json.dump(out, open(os.path.join(OUT, 'design.json'), 'w'), indent=1, default=float)
    print(json.dumps({k: v['best'] for k, v in sweeps.items()}, indent=1, default=float))
    print(json.dumps(out['lumped_error'], indent=1))
