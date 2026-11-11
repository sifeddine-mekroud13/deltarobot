"""Milestone 1: kinematic path of one pick-and-place cycle, sampled at the MCU rate through delta_core.

The cycle is periodic, as the robot runs it on the belt (Technical Sheet 4.2, 4.3):
  1. pick dwell   the cup tracks the cap at belt speed for `dwell`
  2. transfer     gate move with `lift` from the tracked point to the bin, belt speed -> rest
  3. place dwell  hold over the bin for `dwell`
  4. return       gate move with `lift` back to the intercept of the next cap on the same lane, rest -> belt speed
It ends where it started (on the pick point, moving at belt speed), so cycles chain without a step.
Every position comes from delta_core.GateMove, every joint value from delta_core.Kinematics.

  python sim/tools/plan_cycle.py                      # all lanes x bins x pick x in {window min, 0, window max}
  python sim/tools/plan_cycle.py --lane 0 --bin 3 --pick_x 80 --a_max 50
Writes results/m1/summary.json and results/m1/cycle.png (the cycle shown = the longest one, or the one selected).
"""
import argparse
import itertools
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import delta_core  # noqa: E402
from delta_sim_py.robot import ROOT, Robot  # noqa: E402

SEGMENTS = ("pick dwell", "transfer", "place dwell", "return")


def build_cycle(robot, lane, bin_, pick_x, a_max, lift, dwell, belt_speed):
    """The four segments as (name, delta_core.GateMove). pick_x = cap centre x at the start of the pick."""
    vb = [belt_speed, 0.0, 0.0]
    zero = [0.0, 0.0, 0.0]
    p_pick = robot.pick_point(pick_x, lane)
    p_bin = robot.bin_point(bin_)

    def gate(p0, target, v0, v1):
        # core: aims short by the tracking offset and keeps the whole move's peak within a_max
        return delta_core.GateMove.plan(list(p0), list(target), lift, a_max, v_start=v0, v_end=v1)

    pick = delta_core.GateMove(list(p_pick), list(p_pick), 0.0, dwell, vb)       # p + vb t
    p_lift = np.array(pick.end_point())
    transfer = gate(p_lift, p_bin, vb, zero)
    place = delta_core.GateMove(list(p_bin), list(p_bin), 0.0, dwell)             # hold
    ret = gate(p_bin, p_pick, zero, vb)                                           # next cap arrives at p_pick
    return list(zip(SEGMENTS, (pick, transfer, place, ret)))


def sample(robot, segments, rate_hz):
    """Evaluate the cycle on the MCU clock (t = k / rate_hz) and derive joint and motor quantities."""
    kin = robot.kin
    starts = np.cumsum([0.0] + [m.duration() for _, m in segments])
    total = starts[-1]
    t = np.arange(int(np.floor(total * rate_hz + 1e-9)) + 1) / rate_hz
    n = len(t)
    P, V, A = (np.zeros((n, 3)) for _ in range(3))
    TH, THD, THDD = (np.zeros((n, 3)) for _ in range(3))
    seg = np.zeros(n, dtype=int)
    fk_err = np.zeros(n)
    kappa = np.zeros(n)
    for k, tk in enumerate(t):
        i = min(int(np.searchsorted(starts, tk, side="right")) - 1, len(segments) - 1)
        p, v, a = segments[i][1].eval(tk - starts[i])
        r = kin.ik_rates(p, v, a)
        if r is None:
            raise ValueError(f"unreachable at t={tk:.4f} s, p={p}")
        th, thd, thdd = r
        fk_err[k] = np.linalg.norm(np.array(kin.fk(th)) - p)
        kappa[k] = np.linalg.cond(np.array(kin.jacobian(p, th)))
        P[k], V[k], A[k], TH[k], THD[k], THDD[k], seg[k] = p, v, a, th, thd, thdd, i
    lo, hi = robot.theta_limits
    return dict(t=t, starts=starts, seg=seg, p=P, v=V, a=A, th=TH, thd=THD, thdd=THDD, fk_err=fk_err,
                kappa=kappa, stop_margin=np.minimum(TH - lo, hi - TH),
                motor_rpm=np.abs(THD) * robot.cfg["drive"]["ratio"] * 60 / (2 * np.pi),
                step_rate=np.abs(THD) * robot.microsteps_per_joint_rad)


def summarize(s, segments, lane, bin_, pick_x):
    durations = {name: m.duration() for name, m in segments}
    moves = {name: dict(T_s=m.duration(),
                        D_mm=float(np.hypot(*(np.array(m.eval(m.duration())[0]) - m.eval(0)[0])[:2]) * 1e3))
             for name, m in segments if name in ("transfer", "return")}
    cycle = float(s["starts"][-1])
    return dict(
        lane=lane, bin=bin_, pick_x_mm=pick_x * 1e3,
        cycle_time_s=cycle, picks_per_min_ceiling=60.0 / cycle,
        segments_s=durations, moves=moves,
        peak_accel_m_s2=float(np.linalg.norm(s["a"], axis=1).max()),
        peak_speed_m_s=float(np.linalg.norm(s["v"], axis=1).max()),
        peak_joint_speed_rad_s=float(np.abs(s["thd"]).max()),
        peak_joint_accel_rad_s2=float(np.abs(s["thdd"]).max()),
        peak_motor_rpm=float(s["motor_rpm"].max()),
        peak_step_rate_hz=float(s["step_rate"].max()),
        theta_range_deg=[float(np.degrees(s["th"].min())), float(np.degrees(s["th"].max()))],
        min_distance_to_hard_stop_deg=float(np.degrees(s["stop_margin"].min())),
        max_condition_number=float(s["kappa"].max()),
        max_ik_fk_roundtrip_m=float(s["fk_err"].max()),
    )


def plot(s, summ, a_max, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    arm_colors = ("#2a78d6", "#eb6834", "#1baf7a")     # categorical slots 1-3, fixed order: arm 1, 2, 3
    ink, muted, grid = "#222222", "#6b6b6b", "#e4e4e0"
    t = s["t"]
    fig = plt.figure(figsize=(13, 10), constrained_layout=True)
    gs = fig.add_gridspec(5, 2, width_ratios=[2.2, 1])
    panels = [
        ("Platform position (mm)", [(s["p"][:, i] * 1e3, f"{c}", col) for i, (c, col) in
                                    enumerate(zip("xyz", ("#eda100", "#e87ba4", "#008300")))]),   # slots 4-6: not arms
        ("Arm angle (deg)", [(np.degrees(s["th"][:, i]), f"arm {i+1}", arm_colors[i]) for i in range(3)]),
        ("Arm speed (rad/s)", [(s["thd"][:, i], f"arm {i+1}", arm_colors[i]) for i in range(3)]),
        ("Arm acceleration (rad/s²)", [(s["thdd"][:, i], f"arm {i+1}", arm_colors[i]) for i in range(3)]),
        ("Motor step rate (kHz, 1/16 µstep)", [(s["step_rate"][:, i] / 1e3, f"arm {i+1}", arm_colors[i])
                                               for i in range(3)]),
    ]
    axes = []
    for r, (title, series) in enumerate(panels):
        ax = fig.add_subplot(gs[r, 0], sharex=axes[0] if axes else None)
        axes.append(ax)
        for k, (y, lab, col) in enumerate(series):
            ax.plot(t, y, color=col, lw=1.6, label=lab)
        ax.set_title(title, loc="left", fontsize=10, color=ink, pad=16 if r == 0 else 6)
        ax.grid(color=grid, lw=0.6)
        ax.tick_params(colors=muted, labelsize=8)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        for sp in ("left", "bottom"):
            ax.spines[sp].set_color(grid)
        ax.legend(loc="upper right", fontsize=8, frameon=False, ncol=3)
        for i, name in enumerate(SEGMENTS):          # shade the dwells
            if "dwell" in name:
                ax.axvspan(s["starts"][i], s["starts"][i + 1], color="#f2f1ec", zorder=0)
    lo, hi = np.degrees(Robot.from_yaml().theta_limits)
    for v in (lo, hi):
        axes[1].axhline(v, color=muted, lw=0.8, ls="--")
    axes[1].text(t[-1], hi, " hard stop", va="center", fontsize=7, color=muted)
    axes[1].text(t[-1], lo, " hard stop", va="center", fontsize=7, color=muted)
    axes[-1].set_xlabel("time (s)   shaded = pick dwell / place dwell", fontsize=9, color=muted)
    for i, name in enumerate(SEGMENTS):
        axes[0].text((s["starts"][i] + s["starts"][i + 1]) / 2, 1.02, name, transform=axes[0].get_xaxis_transform(),
                     ha="center", fontsize=8, color=muted)

    cfg = Robot.from_yaml().cfg["cell"]
    ax = fig.add_subplot(gs[0:3, 1])
    ax.set_title("Top view, robot frame (mm)", loc="left", fontsize=10, color=ink)
    bx = np.array(cfg["belt_x_range"]) * 1e3
    yc, w = cfg["belt_centre_y"] * 1e3, cfg["belt_width"] * 1e3
    ax.add_patch(plt.Rectangle((bx[0], yc - w / 2), bx[1] - bx[0], w, color="#eeeeea", zorder=0))
    pw = np.array(cfg["pick_window_x"]) * 1e3
    ax.add_patch(plt.Rectangle((pw[0], yc - w / 2), pw[1] - pw[0], w, fill=False, ec=muted, ls="--", lw=0.8))
    ax.text(pw[0], yc - w / 2 - 8, "pick window", fontsize=7, color=muted)
    for y in cfg["lanes_y"]:
        ax.axhline(y * 1e3, color=grid, lw=0.8)
    h = cfg["bin_size"] * 1e3 / 2
    for i, x in enumerate(cfg["bins_x"]):
        ax.add_patch(plt.Rectangle((x * 1e3 - h, cfg["bins_y"] * 1e3 - h), 2 * h, 2 * h, fill=False, ec=muted, lw=0.8))
        ax.text(x * 1e3, cfg["bins_y"] * 1e3 + h + 3, f"bin {i}", ha="center", fontsize=7, color=muted)
    ax.plot(s["p"][:, 0] * 1e3, s["p"][:, 1] * 1e3, color=ink, lw=1.6)
    ax.plot(*s["p"][0, :2] * 1e3, "o", ms=8, color=ink, mfc="white", mew=2)
    ax.text(*(s["p"][0, :2] * 1e3 + [4, -10]), "pick", fontsize=8, color=ink)
    ax.set_xlim(-130, 130)
    ax.set_ylim(-150, 130)
    ax.set_aspect("equal")
    ax.tick_params(colors=muted, labelsize=8)

    ax = fig.add_subplot(gs[3:5, 1])
    ax.axis("off")
    rows = [("cycle time", f"{summ['cycle_time_s']*1e3:.0f} ms ({summ['picks_per_min_ceiling']:.0f} picks/min max)"),
            ("transfer / return", f"{summ['moves']['transfer']['D_mm']:.0f} mm in {summ['moves']['transfer']['T_s']*1e3:.0f} ms"
                                  f" / {summ['moves']['return']['D_mm']:.0f} mm in {summ['moves']['return']['T_s']*1e3:.0f} ms"),
            ("peak acceleration", f"{summ['peak_accel_m_s2']:.1f} m/s² (limit {a_max:g})"),
            ("peak motor speed", f"{summ['peak_motor_rpm']:.0f} rpm"),
            ("peak step rate", f"{summ['peak_step_rate_hz']/1e3:.1f} kHz"),
            ("closest to a hard stop", f"{summ['min_distance_to_hard_stop_deg']:.1f} deg"),
            ("max condition number", f"{summ['max_condition_number']:.2f}"),
            ("IK/FK round trip", f"{summ['max_ik_fk_roundtrip_m']:.1e} m")]
    ax.set_title(f"Lane {summ['lane']}, pick x = {summ['pick_x_mm']:.0f} mm, bin {summ['bin']}",
                 loc="left", fontsize=10, color=ink)
    for i, (k, v) in enumerate(rows):
        ax.text(0, 0.9 - i * 0.12, k, fontsize=9, color=muted, transform=ax.transAxes)
        ax.text(0.45, 0.9 - i * 0.12, v, fontsize=9, color=ink, transform=ax.transAxes)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None):
    robot = Robot.from_yaml()
    c, mo = robot.cfg["cell"], robot.cfg["motion"]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--lane", type=int, nargs="*", default=None, help="lane index (default: all)")
    ap.add_argument("--bin", type=int, nargs="*", default=None, help="bin index 0-3 (default: all)")
    ap.add_argument("--pick_x", type=float, nargs="*", default=None,
                    help="cap x at the pick, mm (default: pick window min, 0, max)")
    ap.add_argument("--a_max", type=float, default=mo["a_max"], help="m/s^2")
    ap.add_argument("--lift", type=float, default=mo["lift"] * 1e3, help="mm")
    ap.add_argument("--dwell", type=float, default=mo["dwell"] * 1e3, help="ms")
    ap.add_argument("--belt_speed", type=float, default=c["belt_speed"] * 1e3, help="mm/s")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "m1"))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)

    lanes = args.lane if args.lane is not None else range(len(c["lanes_y"]))
    bins = args.bin if args.bin is not None else range(len(c["bins_x"]))
    xs = [x / 1e3 for x in args.pick_x] if args.pick_x is not None else [c["pick_window_x"][0], 0.0, c["pick_window_x"][1]]
    rate = robot.cfg["motion"]["rate_hz"]
    lift, dwell, vb = args.lift / 1e3, args.dwell / 1e3, args.belt_speed / 1e3

    results, longest = [], None
    for lane, b, x in itertools.product(lanes, bins, xs):
        segs = build_cycle(robot, lane, b, x, args.a_max, lift, dwell, vb)
        s = sample(robot, segs, rate)
        summ = summarize(s, segs, lane, b, x)
        results.append(summ)
        if longest is None or summ["cycle_time_s"] > longest[1]["cycle_time_s"]:
            longest = (s, summ)

    def worst(key, fn=max):
        r = fn(results, key=lambda q: q[key])
        return dict(value=r[key], lane=r["lane"], bin=r["bin"], pick_x_mm=r["pick_x_mm"])

    moves = [m for r in results for m in r["moves"].values()]
    out = dict(
        inputs=dict(a_max_m_s2=args.a_max, lift_mm=args.lift, dwell_ms=args.dwell, belt_speed_mm_s=args.belt_speed,
                    rate_hz=rate, lanes=list(lanes), bins=list(bins), pick_x_mm=[x * 1e3 for x in xs]),
        n_cycles=len(results),
        mean_cycle_time_s=float(np.mean([r["cycle_time_s"] for r in results])),
        mean_move=dict(D_mm=float(np.mean([m["D_mm"] for m in moves])), T_s=float(np.mean([m["T_s"] for m in moves]))),
        worst=dict(cycle_time_s=worst("cycle_time_s"), peak_accel_m_s2=worst("peak_accel_m_s2"),
                   peak_motor_rpm=worst("peak_motor_rpm"), peak_step_rate_hz=worst("peak_step_rate_hz"),
                   min_distance_to_hard_stop_deg=worst("min_distance_to_hard_stop_deg", min),
                   max_condition_number=worst("max_condition_number"),
                   max_ik_fk_roundtrip_m=worst("max_ik_fk_roundtrip_m")),
        theta_range_deg=[min(r["theta_range_deg"][0] for r in results), max(r["theta_range_deg"][1] for r in results)],
        cycles=results,
    )
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "summary.json"), "w") as f:
        json.dump(out, f, indent=1)
    if not args.no_plot:
        plot(*longest, args.a_max, os.path.join(args.out, "cycle.png"))
    w = out["worst"]
    print(f"{len(results)} cycles at a_max = {args.a_max:g} m/s^2, lift {args.lift:g} mm, dwell {args.dwell:g} ms, "
          f"belt {args.belt_speed:g} mm/s")
    print(f"  cycle time       mean {out['mean_cycle_time_s']*1e3:.0f} ms, longest {w['cycle_time_s']['value']*1e3:.0f} ms")
    print(f"  mean move        {out['mean_move']['D_mm']:.0f} mm in {out['mean_move']['T_s']*1e3:.0f} ms")
    print(f"  peak accel       {w['peak_accel_m_s2']['value']:.2f} m/s^2")
    print(f"  peak motor speed {w['peak_motor_rpm']['value']:.0f} rpm, step rate {w['peak_step_rate_hz']['value']/1e3:.1f} kHz")
    print(f"  joint range      {out['theta_range_deg'][0]:.1f} to {out['theta_range_deg'][1]:.1f} deg, "
          f"closest to a stop {w['min_distance_to_hard_stop_deg']['value']:.1f} deg")
    print(f"  max condition    {w['max_condition_number']['value']:.2f}")
    print(f"  IK/FK round trip {w['max_ik_fk_roundtrip_m']['value']:.1e} m (max over every sample)")
    print(f"  -> {os.path.relpath(args.out, ROOT)}/summary.json" + ("" if args.no_plot else ", cycle.png"))
    return out


if __name__ == "__main__":
    main()
