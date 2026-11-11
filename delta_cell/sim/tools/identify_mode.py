"""Identify the dominant platform mode for the ZV shaper (Technical Sheet 10, step 2; 4.5).

The robot holds still (steppers realistic, MCU holding) at five workspace poses: the centre of the
pick window and its four corners on the outer lanes. At each pose a 1 ms force pulse hits the
platform along x, y and z in turn, and the platform accelerometer (the ADXL345 site) is recorded at
the physics rate. Each response is fitted with a damped sinusoid a(t) = A exp(-zeta w t) cos(w_d t + phi)
(starting from the FFT peak) for f and zeta.

The shaper takes the mode with the largest response to the moves: the mean f and zeta over the poses
of the direction whose mode has the lowest frequency (moves excite low frequencies most, Section 10).
If f varies by more than 10 % across the workspace, the report says so (ZVD would then be preferred).

  python sim/tools/identify_mode.py            # report -> results/m2/mode.json
  python sim/tools/identify_mode.py --write    # also write motion.shaper_f_hz / shaper_zeta into robot.yaml
"""
import argparse
import json
import os
import re
import sys

import numpy as np
from scipy.optimize import curve_fit

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import delta_core  # noqa: E402
from delta_sim_py.robot import ROBOT_YAML, ROOT, Robot  # noqa: E402
from delta_sim_py.sim import DeltaSim  # noqa: E402

PULSE_N = 10.0      # N for 1 ms: about 0.06 mm of ringing, the size of the residual after a move
RECORD_S = 0.25


def poses(robot):
    c = robot.cfg["cell"]
    (x0, x1), lanes = c["pick_window_x"], c["lanes_y"]
    return [("centre", robot.pick_point(0.0, 1))] + [
        (f"x={x*1e3:+.0f} lane {lane}", robot.pick_point(x, lane)) for lane in (0, len(lanes) - 1) for x in (x0, x1)]


def damped(t, A, zeta, f, phi, c):
    w = 2 * np.pi * f
    return A * np.exp(-zeta * w * t) * np.cos(w * np.sqrt(max(1 - zeta ** 2, 1e-9)) * t + phi) + c


def fit(t, a):
    n = len(a)
    spec = np.abs(np.fft.rfft((a - a.mean()) * np.hanning(n), 8 * n))
    freqs = np.fft.rfftfreq(8 * n, t[1] - t[0])
    band = freqs > 10
    f0 = float(freqs[band][spec[band].argmax()])
    A0 = float(np.abs(a).max())
    best = None
    for phi0 in np.linspace(-np.pi, np.pi, 8, endpoint=False):
        try:
            p, _ = curve_fit(damped, t, a, p0=[A0, 0.05, f0, phi0, 0.0],
                             bounds=([0, 1e-4, 0.5 * f0, -2 * np.pi, -np.inf], [np.inf, 0.9, 1.5 * f0, 2 * np.pi, np.inf]),
                             maxfev=20000)
        except RuntimeError:
            continue
        r = float(np.sqrt(np.mean((damped(t, *p) - a) ** 2)))
        if best is None or r < best[1]:
            best = (p, r)
    p, rms = best
    return dict(f_hz=float(p[2]), zeta=float(p[1]), fft_peak_hz=f0, amplitude=float(p[0]),
                fit_residual=rms / max(A0, 1e-12))


def respond(robot, pose, axis):
    sim = DeltaSim(robot, shaper=False, stepper_model="realistic", encoder_noise=False, seed=0)
    sim.run_until(0.15, log=False)
    if np.linalg.norm(pose - sim.home) > 1e-9:
        g = delta_core.GateMove.plan(list(sim.home), list(pose), 0.0, 10.0)
        assert sim.push(delta_core.MoveCommand(1, sim.t_us + 2000, g)) == delta_core.Reject.Ok
        sim.run_until(sim.t + g.duration() + 0.01, log=False)
    sim.run_until(sim.t + 0.3, log=False)                # let it settle
    m, d, mdl = sim.mdl.m, sim.mdl.d, sim.mdl
    rec_t, rec_a = [], []

    def log(s, j):
        a = d.sensordata[mdl.acc_adr:mdl.acc_adr + 3]
        R = d.site_xmat[mdl.imu].reshape(3, 3)
        rec_t.append(d.time)
        rec_a.append((R @ a + m.opt.gravity)[axis])
    f = np.zeros(6)
    f[axis] = PULSE_N
    d.xfrc_applied[mdl.platform] = f
    sim.run_until(sim.t + 0.001, log=False)
    d.xfrc_applied[mdl.platform] = 0
    sim.on_substep = log
    sim.run_until(sim.t + RECORD_S, log=False)
    t = np.array(rec_t) - rec_t[0]
    return t, np.array(rec_a)


def write_yaml(f_hz, zeta, path=ROBOT_YAML):
    s = open(path).read()
    s2 = re.sub(r"(\n  shaper_f_hz:)[^\n#]*", rf"\g<1> {f_hz:.1f}", s)
    s2 = re.sub(r"(\n  shaper_zeta:)[^\n#]*", rf"\g<1> {zeta:.3f}", s2)
    if s2 == s and f"shaper_f_hz: {f_hz:.1f}" not in s:
        raise RuntimeError("motion.shaper_f_hz / shaper_zeta not found in robot.yaml")
    open(path, "w").write(s2)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--write", action="store_true", help="write f and zeta into config/robot.yaml")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "m2"))
    args = ap.parse_args(argv)
    robot = Robot.from_yaml()
    rows = []
    for name, pose in poses(robot):
        for axis, an in enumerate("xyz"):
            t, a = respond(robot, pose, axis)
            r = fit(t, a)
            rows.append(dict(pose=name, pose_mm=(pose * 1e3).round(1).tolist(), axis=an, **r))
            print(f"{name:18s} {an}: f = {r['f_hz']:6.1f} Hz (FFT {r['fft_peak_hz']:6.1f}), zeta = {r['zeta']:.3f}, "
                  f"peak {np.abs(a).max():6.2f} m/s^2, fit residual {r['fit_residual']:.2f}")
    by_axis = {an: [r for r in rows if r["axis"] == an] for an in "xyz"}
    stats = {an: dict(f_mean=float(np.mean([r["f_hz"] for r in v])), f_min=float(min(r["f_hz"] for r in v)),
                      f_max=float(max(r["f_hz"] for r in v)), zeta_mean=float(np.mean([r["zeta"] for r in v])))
             for an, v in by_axis.items()}
    dom = min(stats, key=lambda an: stats[an]["f_mean"])
    st = stats[dom]
    spread = (st["f_max"] - st["f_min"]) / st["f_mean"]
    out = dict(pulse_N=PULSE_N, pulse_s=0.001, poses=rows, by_axis=stats, dominant_axis=dom,
               shaper_f_hz=round(st["f_mean"], 1), shaper_zeta=round(st["zeta_mean"], 3),
               f_spread=spread, zvd_recommended=bool(spread > 0.10))
    os.makedirs(args.out, exist_ok=True)
    json.dump(out, open(os.path.join(args.out, "mode.json"), "w"), indent=1)
    print(f"dominant: {dom}, f = {st['f_mean']:.1f} Hz ({st['f_min']:.1f} to {st['f_max']:.1f}, spread {spread*100:.0f} %), "
          f"zeta = {st['zeta_mean']:.3f}" + ("  -> f varies > 10 %: ZVD recommended" if spread > 0.10 else ""))
    if args.write:
        write_yaml(out["shaper_f_hz"], out["shaper_zeta"])
        print("written to config/robot.yaml: motion.shaper_f_hz, motion.shaper_zeta")
    return out


if __name__ == "__main__":
    main()
