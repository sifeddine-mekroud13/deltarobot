"""Second-stage checks on the chosen design. Run after design.py -> results/checks.json"""
import json, os
import numpy as np
import params as P
from kinematics import Delta
from dynamics import Masses
from design import evaluate, structure, belt_dynamics, motor_side, OUT, pulley_inertia
from trajectory import gate

o = json.load(open(os.path.join(OUT, 'design.json')))
g = o['chosen']; d = Delta(g['R'], P.R_PLATFORM, g['L1'], g['L2']); zt = g['z_top']
N = o['sweeps']['24V_50']['best']['N']; V = 24.0
chk = dict(geometry=g, N=N, Vbus=V)

# ---- nominal + stretch at chosen N
for a in (P.A_TARGET, P.A_STRETCH):
    r = evaluate(d, zt, N, V, a, keep=True)
    jt, tm, n, ta = r.pop('_worst')
    # peak Cartesian speed of the benchmark move
    _, _, v, _ = gate(r['T_move'], P.CYCLE_D, P.CYCLE_H)
    r['v_peak_ms'] = float(np.linalg.norm(v, axis=-1).max())
    # electrical power per motor along the worst move
    w = N*jt['thd']; I = tm/P.KT
    Pe = tm*w + 1.5*P.R_PHASE*I**2
    r['P_elec_peak_total_W'] = float(Pe.sum(-1).max()); r['P_regen_peak_total_W'] = float(Pe.sum(-1).min())
    r['P_copper_rms_per_motor_W'] = float(1.5*P.R_PHASE*r['i_rms']**2)
    r['E_regen_per_move_J'] = float(-np.trapezoid(np.clip(Pe.sum(-1), None, 0), jt['t']))
    r['structure'] = structure(d, r)
    chk[f'a{int(a)}'] = r
chk['belt'] = belt_dynamics(d, zt, N)

# ---- sensitivity: unknown rotor inertia, heavier build, stretch payload
sens = []
for label, kw in [('nominal', {}), ('rotor inertia -40%', dict(Jrot=0.6*P.J_ROTOR)),
                  ('rotor inertia +40%', dict(Jrot=1.4*P.J_ROTOR)),
                  ('all masses +30%', dict(scale=1.3)), ('payload 50 g', dict(payload=0.050)),
                  ('worst: +40% rotor, +30% mass, 50 g', dict(Jrot=1.4*P.J_ROTOR, scale=1.3, payload=0.050))]:
    m = Masses(d.L1, d.L2, payload=kw.get('payload', P.M_PAYLOAD))
    s = kw.get('scale', 1.0)
    m.m_rod *= s; m.m_tube *= s; m.m_elbow *= s; m.m_plat = (m.m_plat - kw.get('payload', P.M_PAYLOAD))*s + kw.get('payload', P.M_PAYLOAD)
    for a in (P.A_TARGET, P.A_STRETCH):
        r = evaluate(d, zt, N, V, a, masses=m, Jrot=kw.get('Jrot', P.J_ROTOR))
        sens.append(dict(case=label, a=a, peak_util=r['peak_util'], i_peak=r['i_peak'], i_rms=r['i_rms']))
chk['sensitivity'] = sens

# ---- accuracy budget (1 sigma style RSS, mm)
sig_max = g['sigma_max']                      # m/rad worst-direction gain
enc_err_motor_deg = 0.5                       # ASSUMPTION uncalibrated magnetic encoder error
acc = {
    'motor encoder (0.5 deg motor side / N, worst Jacobian gain)': np.deg2rad(enc_err_motor_deg)/N*sig_max*1e3,
    'upper-arm bending at target accel (bound)': chk['a50']['structure']['upper_arm_tip_defl_mm_bound'],
    'kinematic parameter error after calibration': 0.3,
    'dynamic tracking error at contact (to be measured)': 0.5,
    'camera calibration (planar homography)': 0.5,
    'pixel quantisation (0.16 mm/px, 1 px)': 0.16,
    'timestamp uncertainty 0.5 ms x belt 0.133 m/s': 0.5e-3*0.133*1e3,
    'belt encoder resolution (2400 counts, 30 mm roller)': np.pi*30/2400,
}
acc_rss = float(np.sqrt(sum(v**2 for v in acc.values())))
chk['accuracy'] = dict(items={k: float(v) for k, v in acc.items()}, rss_mm=acc_rss,
                       capture_tolerance_mm=3.0, margin=3.0/acc_rss)

# ---- CAN bus load (classic CAN, 11-bit IDs, 8-byte payloads)
def frame_bits(dlc, worst=True):
    base = 44 + 8*dlc
    stuff = (34 + 8*dlc - 1)//4 if worst else 0.1*(34 + 8*dlc)
    return base + stuff + 3
f = 500.0
frames = 3*3 + 2                              # per axis: Set_Input_Pos, Encoder_Estimates, Iq; I/O node: 2
can = {}
for lab, w in (('nominal', False), ('worst_case_stuffing', True)):
    can[lab] = float(frames*f*frame_bits(8, w)/1e6)
can['frames_per_s'] = frames*f
pk = chk['a100']['n_peak_rpm']/60
can['vel_ff_note'] = f'Vel_FF is int16 at 0.001 rev/s by default (max 32.8 rev/s); motor peaks at {pk:.1f} rev/s: ' + \
    ('default scale is enough' if pk < 32.7 else 'set input_vel_scale to 100 (0.01 rev/s, max 327 rev/s)')
chk['can_load_fraction'] = can

# ---- vision geometry
fov_h_deg = 70.0; px_w, px_h = 1280, 800
view_along = 0.200
h = view_along/2/np.tan(np.deg2rad(fov_h_deg/2))
mmpx = view_along*1e3/px_w
belt_v = 100/60*0.080                         # 100 picks/min at 80 mm pitch
chk['vision'] = dict(camera_height_mm=h*1e3, mm_per_px=mmpx, view_across_mm=mmpx*px_h,
                     belt_speed_ms=belt_v, blur_px_at_1ms=belt_v*1e-3*1e3/mmpx,
                     mm_per_frame_120fps=belt_v/120*1e3, frames_in_view=view_along/(belt_v/120),
                     object_travel_during_move_mm=belt_v*chk['a50']['T_move']*1e3)
json.dump(chk, open(os.path.join(OUT, 'checks.json'), 'w'), indent=1, default=float)
print(json.dumps(chk, indent=1, default=float))
