"""Milestone 2 report: the robot in MuJoCo with stepper motors, GT2 belts and the virtual MCU.

Nominal set-up (robot.yaml): stepper model realistic, 1/16 + MicroPlyer, belt as a series spring, shaper OFF,
each move's acceleration sized so the rigid-body motor torque stays within drive.pullout_margin x pull-out
(core/include/delta_core/dynamics.hpp, size_move). Runs (deterministic, seed 0):
  nominal    50 consecutive cycles at a_max 40 m/s² (cap 0 = worst case: lane 0, x = +80, bin 0)
  shaper_on  the same, ZV shaper on
  unsized    the same, every move at 40 m/s² (as before the sizing)
  ideal      the same, ideal motor
  c0         the same, motor viscous damping 0 (planner and motor)
  worst / worst_c0   10 worst-case cycles, motor damping as robot.yaml / 0
  sweep      a_max 20 to 60 m/s², sized and unsized
plus the layout's 36 periodic cycles (as Milestone 1) planned with and without sizing (no simulation).

  python sim/tools/report_m2.py            # everything (about 5 min) -> results/m2/
  python sim/tools/report_m2.py --quick    # 10 cycles, sweep 20/40/60
  python sim/tools/report_m2.py --render   # rewrite REPORT.md from summary.json
"""
import argparse
import itertools
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from delta_sim_py.cycles import Feeder, planned, plan_sequence, random_caps  # noqa: E402
from delta_sim_py.dynamics import Sizer  # noqa: E402
from delta_sim_py.robot import ROOT, Robot  # noqa: E402
from delta_sim_py.sim import DeltaSim  # noqa: E402

WORST = (0, 0.080, 0)       # lane 0, pick at x = +80 mm, bin 0: the longest move of the layout (M1)
BANDS_MM = (0.1, 0.2)       # settling bands: 0.2 mm is the Section 10 criterion, 0.1 mm the stricter one

DIFFERENCES = [
    "Vibration (10): the lowest mode in the sim is the steppers' magnetic stiffness in series with the GT2 belts "
    "against the arm inertia, 55 to 76 Hz over the workspace and directions (stepper + belt model, no frame compliance). "
    "The sheet lists the belt-arm mode at 360 Hz (belt alone) and the frame at 20 to 60 Hz; the stepper stiffness "
    "(p x T_max = 22 Nm/rad at the motor, 755 Nm/rad at the arm, about a third of the belt's 2335) is not in its table.",
    "Torque (7.2, 7.5): at 40 m/s² without sizing, the long moves of the layout need more than 50 % of pull-out in the "
    "planner's own rigid model once the motor's viscous loss estimate is included; the sheet's 37 % is for 150 mm moves at "
    "748 rpm with no viscous term. Moves are now sized per move (see 'Per-move acceleration sizing').",
    "Shaper choice (4.5): the identified f varies by about 30 % over the workspace, above the sheet's 10 % threshold for "
    "ZVD. The shaper is off by default (team decision); the identification tool is kept for the ADXL345 data.",
    "Peak motor speed about 800 rpm (sheet 748) and step rate 42.7 kHz (sheet 40): same cause as in Milestone 1.",
    "Masses: the sim and the sizing use the CAD/MJCF masses (robot.yaml masses unchanged, as agreed).",
]

TOLERANCES = [
    ("core test_core: plan() without tracking vs duration_for_accel", "equal to 1e-9 s",
     "within 2e-4 relative, and never shorter",
     "plan() checks the peak on 2001 samples, duration_for_accel on 801 (it underestimates the peak by ~0.01 %), so "
     "plan() is legitimately up to 0.02 % longer. The test checks it is never shorter."),
    ("core test_core: float vs double cycle, sample instants", "t = T_double k / 100 for both",
     "each move at its own duration fraction; k = 100 at exactly duration()",
     "test logic, not a tolerance: T*100/100 can round past the end of a move, where it reports itself finished."),
    ("core test_mcu: 'beyond the -25 deg stop' move", "target (0, 0, -120 mm)",
     "target (150, 0, -60 mm)", "the old target is inside the stops (12 deg); the test pose was wrong, not the check."),
    ("sim test_m1: peak acceleration of a cycle", "<= a_max x 1.01", "<= a_max x (1 + 1e-6)",
     "tightened: GateMove.plan now sizes the blended move to a_max."),
    ("sim test_m2: step timer pulse spacing at 0.27 steps/ms", "3.6 to 3.8 ms (strict)", "3.7 +- 0.2 ms",
     "pulse times are sampled at the 0.2 ms physics step, so 3.6 / 3.8 ms are the exact sampled values of 3.7 ms."),
    ("sim test_m2: following error while holding", "< 0.1 deg",
     "< 1.5 LSB (0.13 deg) without encoder noise; < 0.3 deg with it",
     "0.1 deg is about one AS5600 count (0.088 deg); the 0.5 LSB RMS noise estimate adds counts. The stop is at 0.6 deg."),
    ("report: residual / settling definition", "cup error vs planned path, band 0.1 mm",
     "ringing around the final position, bands 0.1 and 0.2 mm",
     "the static offset (gravity sag, microstep rounding) changes with pose and was counted as 'not settled'; "
     "0.2 mm is the Section 10 criterion, 0.1 mm is kept as the stricter figure."),
]


def run(robot, caps, a_max, shaper=False, stepper_model="realistic", seed=0, motor_damping=None, microplyer=None,
        sized=True):
    sim = DeltaSim(robot, shaper=shaper, stepper_model=stepper_model, seed=seed, motor_damping=motor_damping,
                   microplyer=microplyer)
    sim.run_until(0.1)                                      # settle on the motors under gravity
    sizer = Sizer(robot, sim.params, motor_damping=motor_damping) if sized else None
    segs = plan_sequence(robot, sim.home, caps, sim.t_us + 5000, a_max=a_max, sizer=sizer)
    wall = time.perf_counter()
    sim.run_until(segs[-1].t1 + 0.06, feed=Feeder(segs))
    return sim, segs, time.perf_counter() - wall


def contour_error(points, t, segs, home, tcp_off, back=0.02, ahead=0.002, dt=1e-4):
    """Distance from each point to the planned path's shape: min |p(t) - plan(tau)| for tau in
    [t - back, t + ahead]. Separates where the cup goes from when (the ZV shaper delays by up to t2)."""
    tt = np.arange(t.min() - back, t.max() + ahead + dt, dt)
    plan = planned(segs, tt, home) + tcp_off
    nb, na = int(round(back / dt)), int(round(ahead / dt))
    out = np.empty(len(t))
    for k, tk in enumerate(t):
        j = int(round((tk - tt[0]) / dt))
        w = plan[max(0, j - nb):j + na + 1]
        out[k] = np.sqrt(((w - points[k]) ** 2).sum(1).min())
    return out


def settle_time(osc, te, t0, period, band):
    above = np.flatnonzero(osc > band)
    if len(above) == 0:
        return 0.0, True
    return float((te[above[-1]] + period - t0) * 1e3), bool(above[-1] < len(osc) - 5)


def analyze(sim, segs, robot):
    L = sim.log.finish()
    period = sim.period_us * 1e-6
    te = L["t"] + period                                    # instant each logged state belongs to
    tcp_off = np.array([0, 0, -robot.cfg["geometry"]["tcp_offset"]])
    plan = planned(segs, te, sim.home) + tcp_off
    e = L["tcp"] - plan                                     # cup vs its planned (unshaped) path, same instant
    servo = np.linalg.norm(L["platform"] - L["p_cmd"], axis=1) * 1e3   # vs the shaped command the MCU sent
    acc = np.linalg.norm(L["accel"], axis=1)
    util = np.abs(L["tau"]) / L["tau_avail"]
    rpm = np.abs(L["w_motor"]) * 60 / (2 * np.pi)
    fault_t = te[np.argmax(L["fault"] > 0)] if (L["fault"] > 0).any() else None

    moves, dwells = [], []
    for i, s in enumerate(segs):
        k = (te >= s.t0) & (te < s.t1)
        if fault_t is not None and s.t1 > fault_t:
            break
        if not k.any():
            continue
        if s.kind in ("approach", "transfer"):
            a = int(np.argmax(rpm[k].max(1)))
            arm = int(np.argmax(rpm[k][a]))
            u = util[k]
            ku, au = np.unravel_index(int(np.argmax(u)), u.shape)
            D = float(np.hypot(*(np.array(s.move.eval(s.move.duration())[0]) - s.move.eval(0)[0])[:2]))
            ce = contour_error(L["tcp"][k], te[k], segs, sim.home, tcp_off) * 1e3
            moves.append(dict(i=i, cycle=s.cycle, kind=s.kind, D_mm=D * 1e3, T_s=s.move.duration(), a_used=s.a_used,
                              path_err_max_mm=float(ce.max()), servo_max_mm=float(servo[k].max()),
                              peak_rpm=float(rpm[k][a, arm]), tau_at_peak_speed=float(abs(L["tau"][k][a, arm])),
                              avail_at_peak_speed=float(L["tau_avail"][k][a, arm]),
                              util_max=float(u.max()), util_arm=int(au) + 1, util_rpm=float(rpm[k][ku, au]),
                              tau_at_util=float(abs(L["tau"][k][ku, au])), avail_at_util=float(L["tau_avail"][k][ku, au])))
        else:
            ek = e[k] * 1e3
            final = ek[-5:].mean(0)                             # where the cup ends up (static offset), mm
            osc = np.linalg.norm(ek - final, axis=1)            # ringing around it
            row = dict(i=i, cycle=s.cycle, kind=s.kind, static_mm=float(np.linalg.norm(final)), osc_max_mm=float(osc.max()),
                       xy_contact_mm=float(np.linalg.norm(ek[0, :2])), xy_max_mm=float(np.linalg.norm(ek[:, :2], axis=1).max()),
                       acc_peak=float(acc[k].max()))
            for b in BANDS_MM:
                row[f"settle_ms_{b}"], row[f"settled_{b}"] = settle_time(osc, te[k], s.t0, period, b)
            dwells.append(row)
    picks = [d for d in dwells if d["kind"] == "pick"]

    def mx(rows, key):
        v = [r[key] for r in rows if r[key] is not None]
        return float(max(v)) if v else None

    n_caps = len(segs) // 4
    out = dict(
        cycles_planned=n_caps, cycles_done=sum(1 for d in dwells if d["kind"] == "place"),
        fault=None if fault_t is None else dict(t_s=float(fault_t), code=int(L["fault"].max())),
        missed_full_steps=sim.missed_steps().tolist(),
        # pick start to the next pick start: pick dwell + transfer + place dwell + approach
        mean_cycle_s=float(np.mean([segs[4 * k + 5].t0 - segs[4 * k + 1].t0 for k in range(n_caps - 1)]))
        if n_caps >= 2 else None,
        a_used_min=min((m["a_used"] for m in moves), default=None),
        move_path_err_max_mm=mx(moves, "path_err_max_mm"), move_servo_max_mm=mx(moves, "servo_max_mm"),
        pick_xy_contact_max_mm=mx(picks, "xy_contact_mm"), pick_xy_max_mm=mx(picks, "xy_max_mm"),
        static_max_mm=mx(dwells, "static_mm"), residual_osc_max_mm=mx(dwells, "osc_max_mm"),
        residual_acc_peak=mx(dwells, "acc_peak"),
        util_max=mx(moves, "util_max"), peak_rpm=mx(moves, "peak_rpm"),
        tilt_max_deg=float(L["tilt_deg"].max()), following_error_max_deg=float(np.degrees(np.abs(L["following_error"]).max())),
        moves=moves, dwells=dwells)
    for b in BANDS_MM:
        out[f"settle_max_ms_{b}"] = mx([d for d in dwells if d[f"settled_{b}"]], f"settle_ms_{b}")
        out[f"not_settled_{b}"] = sum(not d[f"settled_{b}"] for d in dwells)
    return out, L, te, e * 1e3


def layout_cycles(robot, sizer):
    """The 36 periodic layout cycles of Milestone 1 (pick on a lane, bin, back to the same lane)."""
    c = robot.cfg["cell"]
    rows = []
    for lane, b, x in itertools.product(range(len(c["lanes_y"])), range(len(c["bins_x"])),
                                        (c["pick_window_x"][0], 0.0, c["pick_window_x"][1])):
        segs = plan_sequence(robot, robot.pick_point(x, lane), [(lane, x, b), (lane, x, b)], 0, sizer=sizer)
        mv = [s for s in segs[1:5] if s.kind in ("transfer", "approach")]
        rows.append(dict(lane=lane, bin=b, pick_x_mm=x * 1e3, cycle_s=segs[5].t0 - segs[1].t0,
                         a_min=min(s.a_used for s in mv)))
    cyc = np.array([r["cycle_s"] for r in rows])
    return dict(mean_cycle_s=float(cyc.mean()), worst_cycle_s=float(cyc.max()),
                picks_per_min_mean=float(60 / cyc.mean()), picks_per_min_worst=float(60 / cyc.max()),
                moves_reduced=sum(r["a_min"] < robot.cfg["motion"]["a_max"] - 1e-6 for r in rows),
                a_min=float(min(r["a_min"] for r in rows)), cycles=rows)


def plots(out_dir, worst, res_on, res_off, sweep, robot):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ink, muted, grid = "#222222", "#6b6b6b", "#e4e4e0"
    c1, c2 = "#2a78d6", "#eb6834"     # categorical slots 1, 2

    def style(ax, title):
        ax.set_title(title, loc="left", fontsize=10, color=ink)
        ax.grid(color=grid, lw=0.6)
        ax.tick_params(colors=muted, labelsize=8)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(grid)

    # 1. worst-case move: torque needed vs available, most loaded arm
    (summ, L, te, _), segs = worst
    mv = max((m for m in summ["moves"] if m["cycle"] > 0), key=lambda m: m["util_max"])
    s = segs[mv["i"]]
    k = (te >= s.t0 - 0.01) & (te < s.t1 + 0.02)
    a = mv["util_arm"] - 1
    t = (te[k] - s.t0) * 1e3
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True, constrained_layout=True)
    axes[0].plot(t, np.abs(L["w_motor"][k, a]) * 60 / (2 * np.pi), color=ink, lw=1.6)
    style(axes[0], f"Motor {a+1} speed (rpm), {s.kind} of {mv['D_mm']:.0f} mm in {mv['T_s']*1e3:.0f} ms "
                   f"(sized: {mv['a_used']:.1f} m/s²)")
    axes[1].plot(t, np.abs(L["tau"][k, a]), color=c1, lw=1.6, label="|torque| the motor delivers")
    axes[1].plot(t, L["tau_avail"][k, a], color=muted, lw=1.2, label="pull-out torque at that speed")
    axes[1].plot(t, 0.5 * L["tau_avail"][k, a], color=muted, lw=1.2, ls="--", label="50 % rule (Section 7.2)")
    style(axes[1], f"Motor {a+1} torque (Nm): peak use {mv['util_max']*100:.0f} % of pull-out at {mv['util_rpm']:.0f} rpm")
    axes[1].legend(loc="upper right", fontsize=8, frameon=False)
    axes[1].set_xlabel("time since the move started (ms)", fontsize=9, color=muted)
    fig.savefig(os.path.join(out_dir, "worst_torque.png"), dpi=110)
    plt.close(fig)

    # 2. ringing after the worst transfer, shaper on vs off
    fig, ax = plt.subplots(figsize=(10, 4), constrained_layout=True)
    dwell = robot.cfg["motion"]["dwell"]
    for (res, segs_), col, lab in ((res_off, c1, "shaper off (nominal)"), (res_on, c2, "shaper on")):
        (summ_, L_, te_, e_) = res
        s_ = segs_[[m for m in summ_["moves"] if m["kind"] == "transfer" and m["cycle"] == 0][0]["i"]]
        k_ = (te_ >= s_.t1 - 0.03) & (te_ < s_.t1 + dwell)
        dw = (te_ >= s_.t1) & (te_ < s_.t1 + dwell)
        ax.plot((te_[k_] - s_.t1) * 1e3, np.linalg.norm(e_[k_] - e_[dw][-5:].mean(0), axis=1), color=col, lw=1.6, label=lab)
    ax.axvspan(0, dwell * 1e3, color="#f2f1ec", zorder=0)
    for b in BANDS_MM:
        ax.axhline(b, color=muted, lw=0.8, ls="--")
        ax.text(1, b, f" {b} mm", fontsize=7, color=muted, va="bottom")
    style(ax, "Cup ringing around its final position (mm), end of the 233 mm transfer; shaded = place dwell")
    ax.set_xlabel("time since the planned end of the move (ms)", fontsize=9, color=muted)
    ax.legend(loc="upper right", fontsize=8, frameon=False)
    fig.savefig(os.path.join(out_dir, "residual_on_off.png"), dpi=110)
    plt.close(fig)

    # 3. sweep, sized vs unsized
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.8), constrained_layout=True)
    for sized, col in ((True, c1), (False, c2)):
        rows = [r for r in sweep if r["sized"] == sized and not r["fault"]]
        lab = "sized per move" if sized else "every move at a_max"
        a_ = [r["a_max"] for r in rows]
        axes[0].plot(a_, [100 * r["util_max"] for r in rows], "o-", color=col, lw=1.6, ms=6, label=lab)
        axes[1].plot(a_, [60 / r["mean_cycle_s"] for r in rows], "o-", color=col, lw=1.6, ms=6, label=lab)
        axes[2].plot(a_, [r["residual_osc_max_mm"] for r in rows], "o-", color=col, lw=1.6, ms=6, label=lab)
        for r in sweep:
            if r["sized"] == sized and r["fault"]:
                for ax in axes:
                    ax.axvline(r["a_max"], color=col, lw=0.8, ls=":")
                axes[0].text(r["a_max"], 50, f" {lab}:\n steps lost,\n MCU stopped", fontsize=7, color=ink, va="bottom")
    axes[0].axhline(50, color=muted, lw=0.8, ls="--")
    style(axes[0], "Peak use of pull-out torque in the sim (%)")
    style(axes[1], "Picks per minute (mean cycle)")
    style(axes[2], "Max ringing after moves (mm)")
    for ax in axes:
        ax.set_xlabel("a_max (m/s²)", fontsize=9, color=muted)
        ax.legend(fontsize=8, frameon=False)
    fig.savefig(os.path.join(out_dir, "sweep.png"), dpi=110)
    plt.close(fig)


def fmt(x, f="{:.2f}", none="-"):
    return none if x is None else f.format(x)


def report_md(out, path):
    r = out["runs"]
    cols = [("nominal", "Nominal (sized, shaper off)"), ("shaper_on", "Shaper on"), ("unsized", "Unsized (all at 40)"),
            ("ideal", "Ideal motor"), ("c0", "Motor damping 0")]
    st = out["setup"]

    def row(label, key, f="{:.2f}", unit=" mm"):
        return f"| {label} | " + " | ".join(fmt(r[c][key], f) + (unit if r[c][key] is not None else "") for c, _ in cols) + " |"

    lay = out["layout"]
    lines = [
        "# Milestone 2 report: MuJoCo with stepper motors, GT2 belts and the virtual MCU", "",
        "Generated by `python sim/tools/report_m2.py` (plots next to this file). Deterministic: seed 0, MCU clock only.", "",
        "## Set-up", "",
        f"- Physics {1/st['timestep']:.0f} Hz, MCU {st['rate_hz']} Hz. Stepper model realistic: TMC2209 {st['drive_current']} A RMS, "
        f"1/{st['microsteps']} with MicroPlyer, 24 V pull-out curve, motor viscous damping {st['motor_damping']:g} Nm s/rad (estimate). "
        f"AS5600 12 bit, {st['encoder_noise_lsb']} LSB RMS noise. Following-error stop {st['fe_stop_deg']} deg.",
        f"- **Stepper + belt model, no frame compliance**: each arm's GT2 belt is a series spring of {st['k_belt']:.0f} Nm/rad at "
        "the arm (k = 2 EA r^2 / span, robot.yaml drive.belt), between a rotor hinge (motor) and the arm hinge (encoder). "
        "The base is fixed to the world.",
        f"- Shaper **off** by default. Identified mode for when it is used: {st['shaper_f_hz']} Hz, zeta {st['shaper_zeta']} "
        "(stepper + belt model, `mode.json`).",
        f"- **Per-move sizing**: each move's acceleration (at most a_max) is lowered until the rigid-body motor torque "
        f"(`delta_core::motor_torque`) is <= {st['margin']:g} x pull-out at every instant; transfers carry the design payload "
        f"({st['payload_g']:.0f} g, robot.yaml masses.payload_design). The dynamics match MuJoCo within "
        f"{out['dynamics_check_rms_pct']:.1f} % RMS of peak, peaks within {out['dynamics_check_peak_pct']:.1f} % (`dynamics_check.json`).",
        "- 50 cycles: cap 0 is the worst case (lane 0, x = +80 mm, bin 0), the others random (seed 0). Each cycle: approach "
        "(rest -> belt speed), 40 ms pick dwell tracking the cap, transfer (belt speed -> rest), 40 ms place dwell. No cap is "
        "carried in the sim yet (Milestone 3); the sizing assumes the design payload on transfers.",
        "- Errors at the cup tip. *Path* = distance from the planned path's shape. *Servo* = platform vs the command the MCU "
        "sent. *Contact* = cup vs cap in xy at the first instant of the pick dwell. *Ringing* = oscillation around the cup's "
        "final position in a dwell. *Static* = the remaining offset.", "",
        "## Per-move acceleration sizing", "",
        "The layout's 36 periodic cycles (Milestone 1), planned only:", "",
        "| Planning | Mean cycle | Picks/min (mean) | Worst cycle | Picks/min (worst) | Cycles with a reduced move | Lowest acceleration used |",
        "|---|---|---|---|---|---|---|"]
    for key, label in (("unsized", "every move at 40 m/s²"), ("sized", "sized, motor damping as robot.yaml"),
                       ("sized_c0", "sized, motor damping 0")):
        x = lay[key]
        lines.append(f"| {label} | {x['mean_cycle_s']*1e3:.0f} ms | {x['picks_per_min_mean']:.0f} | {x['worst_cycle_s']*1e3:.0f} ms | "
                     f"{x['picks_per_min_worst']:.0f} | {x['moves_reduced']} of 36 | {x['a_min']:.1f} m/s² |")
    lines += ["", "In the 50-cycle simulation (below): mean cycle "
              f"{r['nominal']['mean_cycle_s']*1e3:.0f} ms sized vs {r['unsized']['mean_cycle_s']*1e3:.0f} ms unsized; "
              f"lowest acceleration used {fmt(r['nominal']['a_used_min'], '{:.1f}')} m/s². "
              "Throughput needed: 60 picks/min (1.0 s per cycle).", "",
              "## 50 cycles at a_max 40 m/s²", "",
              "| Quantity | " + " | ".join(lbl for _, lbl in cols) + " |", "|---" * (len(cols) + 1) + "|",
              "| cycles completed | " + " | ".join(f"{r[c]['cycles_done']}/{r[c]['cycles_planned']}" for c, _ in cols) + " |",
              "| missed full steps (arms 1, 2, 3) | " + " | ".join(str(r[c]["missed_full_steps"]) for c, _ in cols) + " |",
              "| mean cycle time | " + " | ".join(fmt(r[c]["mean_cycle_s"] * 1e3, "{:.0f}") + " ms" for c, _ in cols) + " |",
              "| peak use of pull-out torque (sim) | " + " | ".join(
                  "-" if c == "ideal" else fmt(r[c]["util_max"] * 100, "{:.0f}") + " %" for c, _ in cols) + " |",
              row("peak motor speed", "peak_rpm", "{:.0f}", " rpm"),
              row("cup distance from the path during moves, max", "move_path_err_max_mm"),
              row("servo error during moves, max", "move_servo_max_mm"),
              row("cup vs cap at pick contact (xy), max", "pick_xy_contact_max_mm"),
              row("ringing after moves, max", "residual_osc_max_mm"),
              row("ringing after moves (accelerometer), peak", "residual_acc_peak", "{:.1f}", " m/s²"),
              row("settling to 0.2 mm (Section 10 band), max", "settle_max_ms_0.2", "{:.0f}", " ms"),
              "| dwells not settled to 0.2 mm within 40 ms | " + " | ".join(
                  f"{r[c]['not_settled_0.2']} of {2 * r[c]['cycles_planned']}" for c, _ in cols) + " |",
              row("settling to 0.1 mm, max", "settle_max_ms_0.1", "{:.0f}", " ms"),
              "| dwells not settled to 0.1 mm within 40 ms | " + " | ".join(
                  f"{r[c]['not_settled_0.1']} of {2 * r[c]['cycles_planned']}" for c, _ in cols) + " |",
              row("static offset, max", "static_max_mm"),
              row("following error (encoders), max", "following_error_max_deg", "{:.3f}", " deg"),
              row("platform tilt, max", "tilt_max_deg", "{:.3f}", " deg"), ""]
    wm, w0 = out["worst_move"], out["worst_move_c0"]
    lines += [
        "## Worst case: 233 mm transfer (lane 0, x = +80 to bin 0), 10 cycles, sized", "",
        "Peak use in the simulation is above the planner's rigid-model figure: the stepper + belt mode rings on top of the "
        "rigid torque. That is what the 2x margin is for.", "",
        "| Motor damping | Acceleration used | Instant | Motor speed | Torque | Pull-out available | Margin (available / needed) |",
        "|---|---|---|---|---|---|---|"]
    for lbl, m, model in (("robot.yaml", wm, out["worst_model_use"]), ("0", w0, out["worst_model_use_c0"])):
        lines += [
            f"| {lbl} | {m['a_used']:.1f} m/s² | peak speed | {m['peak_rpm']:.0f} rpm | {m['tau_at_peak_speed']:.3f} Nm | "
            f"{m['avail_at_peak_speed']:.3f} Nm | {m['avail_at_peak_speed']/max(m['tau_at_peak_speed'], 1e-9):.2f}x |",
            f"| {lbl} | | highest use, sim | {m['util_rpm']:.0f} rpm | {m['tau_at_util']:.3f} Nm | {m['avail_at_util']:.3f} Nm | "
            f"{1/m['util_max']:.2f}x ({m['util_max']*100:.0f} % used) |",
            f"| {lbl} | | highest use, planner model | | | | {1/model:.2f}x ({model*100:.0f} % used) |"]
    lines += ["", "## Motor viscous damping (question 2)", ""] + [f"- {n}" for n in out["damping_notes"]]
    lines += ["", "## Sweep 20 to 60 m/s² (50 cycles each, shaper off, `sweep.png`)", "",
              "| a_max | planning | cycles done | missed full steps | peak use (sim) | mean cycle | picks/min | ringing | settle 0.2 mm | settle 0.1 mm |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    for x in out["sweep"]:
        lines.append(f"| {x['a_max']:g} | {'sized' if x['sized'] else 'all at a_max'} | {x['cycles_done']}/{x['cycles_planned']}"
                     f"{' (MCU stop: following error at ' + format(x['fault']['t_s'], '.2f') + ' s)' if x['fault'] else ''} | "
                     f"{sum(x['missed_full_steps'])} | {fmt(x['util_max']*100 if x['util_max'] is not None else None, '{:.0f}')} % | "
                     f"{fmt(x['mean_cycle_s']*1e3 if x['mean_cycle_s'] else None, '{:.0f}')} ms | "
                     f"{fmt(60/x['mean_cycle_s'] if x['mean_cycle_s'] else None, '{:.0f}')} | {fmt(x['residual_osc_max_mm'])} mm | "
                     f"{fmt(x['settle_max_ms_0.2'], '{:.0f}')} ms | {fmt(x['settle_max_ms_0.1'], '{:.0f}')} ms |")
    lines += ["", "## Notes", ""] + [f"- {n}" for n in out["notes"]]
    lines += ["", "## Differences with robot.yaml and the Technical Sheet (not changed)", ""] + [f"- {n}" for n in DIFFERENCES]
    lines += ["", "## Test tolerances changed in Milestone 2", "",
              "| Test | Old | New | Why |", "|---|---|---|---|"]
    lines += [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in TOLERANCES]
    lines += [""]
    open(path, "w").write("\n".join(lines))


def notes(mode_path):
    mode = json.load(open(mode_path)) if os.path.exists(mode_path) else None
    span = (f"{min(r['f_hz'] for r in mode['poses']):.0f} to {max(r['f_hz'] for r in mode['poses']):.0f} Hz"
            if mode else "see mode.json")
    return [
        f"Lowest mode (stepper + belt model, no frame compliance): {span} over the workspace and directions. The frame is "
        "rigid in the MJCF; a frame mode near 20 to 60 Hz (Section 10) would come on top and needs the real cell.",
        "What rings that mode after a move is the 1/16 step quantisation, not the move profile (the 7th-order move has "
        "almost no energy near 60 Hz): with true 1/256 steps the ringing was about 0.03 mm. The MCU sets each step timer "
        "from the fractional target (mcu.hpp) so pulses stay evenly spaced; from the rounded target the pulses came in "
        "3 / 4 ms bursts and the ringing was 0.2 mm.",
        "The ZV shaper (off by default) changes little here and makes the cup trail the cap by A2 t2 v_belt during the "
        "tracked pick dwell. The code and identify_mode.py are kept for the ADXL345 data of the real cell.",
        "Following-error stop: the MCU freezes the step targets at once and drops the queue (no deceleration ramp).",
    ]


def damping_notes(c_motor, worst_use, worst_use_c0, sim_worst, sim_worst_c0, ring, ring_c0):
    return [
        "The pull-out formula of analysis/stepper_budget.py (V^2 = (I R + Ke w)^2 + (I p w L)^2, T = Kt I) does NOT contain "
        "speed-dependent losses. Back-EMF and inductance only limit the current the driver can push; there is no loss torque "
        "and no iron (hysteresis, eddy) loss term. So the viscous term does not double count anything in it.",
        f"The viscous term stands for those iron losses (and bearing drag). Its value, {c_motor:g} Nm s/rad at the motor, has "
        f"no source: it means {c_motor*800*2*np.pi/60:.3f} Nm and {c_motor*(800*2*np.pi/60)**2:.1f} W of loss per motor at "
        "800 rpm, which is probably high. It is kept (conservative for the sizing) and marked ESTIMATE in robot.yaml; the "
        "friction test of Section 16 (encoder lag at constant speed, several speeds) gives it directly.",
        f"Worst move: with damping {c_motor:g} the planner's rigid model uses {worst_use*100:.0f} % of pull-out after sizing "
        f"(sim {sim_worst*100:.0f} %); with damping 0 it uses {worst_use_c0*100:.0f} % (sim {sim_worst_c0*100:.0f} %) and no "
        "move needs to be slowed. The damping also damps the ringing: "
        f"{ring:.3f} mm with it, {ring_c0:.3f} mm without.",
    ]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--render", action="store_true", help="only rewrite REPORT.md from summary.json")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "m2"))
    args = ap.parse_args(argv)
    robot = Robot.from_yaml()
    os.makedirs(args.out, exist_ok=True)
    if args.render:
        out = json.load(open(os.path.join(args.out, "summary.json")))
        out["notes"] = notes(os.path.join(args.out, "mode.json"))
        report_md(out, os.path.join(args.out, "REPORT.md"))
        return out
    n = 10 if args.quick else 50
    caps = random_caps(robot, n, np.random.default_rng(0), first=WORST)
    worst_caps = [WORST] * (6 if args.quick else 10)
    a_nom = robot.cfg["motion"]["a_max"]
    c_motor = robot.cfg["drive"]["motor"]["viscous_damping"]

    def go(name, caps_, a_max, **kw):
        sim, segs, wall = run(robot, caps_, a_max, **kw)
        res = analyze(sim, segs, robot)
        s = res[0]
        print(f"{name:12s} a={a_max:g} {kw}: {s['cycles_done']}/{s['cycles_planned']} cycles, missed {s['missed_full_steps']}, "
              f"use {fmt(s['util_max'])}, cycle {fmt(s['mean_cycle_s'] and s['mean_cycle_s']*1e3, '{:.0f}')} ms, "
              f"ringing {fmt(s['residual_osc_max_mm'])} mm, settle 0.2: {fmt(s['settle_max_ms_0.2'], '{:.0f}')} ms, "
              f"{segs[-1].t1/wall:.1f}x real time", flush=True)
        return res, segs, sim

    def strip(res):
        return {k: v for k, v in res[0].items() if k not in ("moves", "dwells")}

    runs = {}
    nominal = go("nominal", caps, a_nom)
    runs["nominal"] = strip(nominal[0])
    shaper_on = go("shaper_on", caps, a_nom, shaper=True)
    runs["shaper_on"] = strip(shaper_on[0])
    unsized = go("unsized", caps, a_nom, sized=False)
    runs["unsized"] = strip(unsized[0])
    runs["ideal"] = strip(go("ideal", caps, a_nom, stepper_model="ideal")[0])
    runs["c0"] = strip(go("c0", caps, a_nom, motor_damping=0.0)[0])
    worst = go("worst", worst_caps, a_nom)
    worst_c0 = go("worst_c0", worst_caps, a_nom, motor_damping=0.0)
    sweep = []
    for a in ((20, 40, 60) if args.quick else (20, 30, 40, 50, 60)):
        for sized in (True, False):
            r = nominal[0] if (a == a_nom and sized) else unsized[0] if a == a_nom else \
                go("sweep", caps, a, sized=sized)[0]
            sweep.append(dict(a_max=a, sized=sized, **strip(r)))

    def worst_move(res):
        return max((m for m in res[0][0]["moves"] if m["cycle"] > 0), key=lambda m: m["util_max"])

    sim0 = nominal[2]
    sz, sz0 = Sizer(robot, sim0.params), Sizer(robot, sim0.params, motor_damping=0.0)
    wmv, wmv0 = worst_move(worst), worst_move(worst_c0)
    wuse = sz.use(worst[1][wmv["i"]].move, worst[1][wmv["i"]].kind == "transfer")
    wuse0 = sz0.use(worst_c0[1][wmv0["i"]].move, worst_c0[1][wmv0["i"]].kind == "transfer")
    from validate_dynamics import main as check_dynamics
    dyn = check_dynamics()
    sh = DeltaSim(robot, shaper=True).mcu.config.shaper
    out = dict(
        setup=dict(timestep=robot.cfg["sim"]["timestep"], rate_hz=robot.cfg["motion"]["rate_hz"],
                   drive_current=sim0.params.drive_current, microsteps=sim0.params.microsteps,
                   motor_damping=c_motor, encoder_noise_lsb=robot.cfg["encoder"]["noise_lsb_rms"],
                   fe_stop_deg=robot.cfg["motion"]["following_error_stop_deg"], k_belt=sim0.mdl.k_belt,
                   shaper_f_hz=robot.cfg["motion"]["shaper_f_hz"], shaper_zeta=robot.cfg["motion"]["shaper_zeta"],
                   shaper_t2_ms=sh.t2 * 1e3, margin=robot.cfg["drive"]["pullout_margin"],
                   payload_g=robot.cfg["masses"]["payload_design"] * 1e3, n_cycles=n),
        layout=dict(unsized=layout_cycles(robot, None), sized=layout_cycles(robot, sz), sized_c0=layout_cycles(robot, sz0)),
        runs=runs, worst=strip(worst[0]), worst_c0=strip(worst_c0[0]), worst_move=wmv, worst_move_c0=wmv0,
        worst_model_use=wuse, worst_model_use_c0=wuse0, sweep=sweep,
        dynamics_check_rms_pct=max(max(d["rms_err_pct_of_peak"]) for d in dyn),
        dynamics_check_peak_pct=max(abs(max(d["peak_sim_Nm"]) - max(d["peak_model_Nm"])) / max(d["peak_model_Nm"]) * 100
                                    for d in dyn),
        damping_notes=damping_notes(c_motor, wuse, wuse0, wmv["util_max"], wmv0["util_max"],
                                    worst[0][0]["residual_osc_max_mm"], worst_c0[0][0]["residual_osc_max_mm"]),
        notes=notes(os.path.join(args.out, "mode.json")))
    json.dump(out, open(os.path.join(args.out, "summary.json"), "w"), indent=1, default=float)
    plots(args.out, (worst[0], worst[1]), (shaper_on[0], shaper_on[1]), (nominal[0], nominal[1]), sweep, robot)
    report_md(out, os.path.join(args.out, "REPORT.md"))
    print(f"-> {os.path.relpath(args.out, ROOT)}/summary.json, REPORT.md, worst_torque.png, residual_on_off.png, sweep.png")
    return out


if __name__ == "__main__":
    main()
