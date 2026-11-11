"""Milestone 4 acceptance: the same 100-cap run through ROS 2 (ros2 launch delta_bringup sim.launch.py, every node
its own process on the sim's /clock) and without ROS (delta_sim_py.task), and the CPU use of each node.

  python sim/tools/report_m4.py [--caps 100] [--perception truth] [--check] [--out results/m4]
--check exits non-zero if the ROS result differs from the no-ROS one by more than 1 % (used by run_tests.sh).

Compared: caps sorted, missed and wrong bin (as a share of the caps), picks per minute and the decision count.
CPU: every process of the launch sampled from /proc every 0.5 s (user + system time of the process and its
threads), reported as the mean share of one core over the run and the peak over any 5 s window.
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time

import psutil

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from delta_sim_py import config as C  # noqa: E402
from delta_sim_py.robot import ROOT  # noqa: E402

TOL = 0.01                       # 1 %
NODE_NAMES = {"sim": "sim", "perception_sim": "perception", "perception": "perception", "motion": "motion",
              "camera_window": "camera_window"}


def options(args):
    return ["headless", "speed=max", f"perception={args.perception}", f"caps={args.caps}", f"seed={args.seed}"]


def run_no_ros(args):
    from delta_sim_py.task import Task
    o = C.resolve(options(args))
    t = Task(o, log=lambda *a: None)
    w = time.perf_counter()
    while not t.finished():
        t.step()
    s = t.summary()
    s["wall_s"] = time.perf_counter() - w
    return s


def label(p):
    """Node name of a launch child process."""
    try:
        cmd = p.cmdline()
    except psutil.Error:
        return None
    if any("ros2" in c for c in cmd[:2]) and "bag" in cmd:
        return "recorder"
    for c in cmd[:3]:
        base = os.path.basename(c)
        if base in NODE_NAMES:
            return NODE_NAMES[base]
    return None


def run_ros(args, log_dir):
    words = options(args) + [f"log_dir={log_dir}", f"record={'on' if args.record else 'off'}"]
    cmd = ["ros2", "launch", "delta_bringup", "sim.launch.py", "options:=" + " ".join(words)]
    log = open(os.path.join(log_dir, "launch.log"), "w")
    w = time.perf_counter()
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT, start_new_session=True)
    launch = psutil.Process(proc.pid)
    samples = {}                                  # name -> [(wall, cpu seconds)]
    run_dir = None
    try:
        while proc.poll() is None:
            for p in launch.children(recursive=True):
                n = label(p)
                if n is None:
                    continue
                try:
                    ct = p.cpu_times()
                    samples.setdefault(n, []).append((time.perf_counter(), ct.user + ct.system))
                except psutil.Error:
                    pass
            time.sleep(0.5)
            if time.perf_counter() - w > args.timeout:
                os.killpg(proc.pid, signal.SIGINT)
                raise RuntimeError(f"ROS run longer than {args.timeout} s")
    finally:
        log.close()
    wall = time.perf_counter() - w
    for line in open(os.path.join(log_dir, "launch.log")):
        if "run folder:" in line:
            run_dir = line.split("run folder:")[1].strip()
    if proc.returncode != 0 or run_dir is None or not os.path.isfile(os.path.join(run_dir, "summary.json")):
        raise RuntimeError(f"ROS run failed (exit {proc.returncode}); see {log_dir}/launch.log")
    s = json.load(open(os.path.join(run_dir, "summary.json")))
    s["wall_s_launch"], s["run_dir"] = wall, run_dir
    cpu = {}
    for n, sm in samples.items():
        if len(sm) < 2:
            continue
        (t0, c0), (t1, c1) = sm[0], sm[-1]
        peak = 0.0
        j = 0
        for i in range(len(sm)):
            while sm[i][0] - sm[j][0] > 5.0:
                j += 1
            if sm[i][0] - sm[j][0] >= 4.0:
                peak = max(peak, (sm[i][1] - sm[j][1]) / (sm[i][0] - sm[j][0]))
        cpu[n] = dict(mean=(c1 - c0) / max(t1 - t0, 1e-9), peak_5s=peak, cpu_s=c1 - c0)
    s["cpu"] = cpu
    return s


def compare(a, b):
    """ROS (a) against no-ROS (b): rows (name, ros, no_ros, relative difference, within)."""
    n = max(b["caps_finished"], 1)
    rows = []
    for k, scale in (("sorted_correctly", n), ("missed", n), ("wrong_bin", n), ("uncertain", n)):
        d = abs(a[k] - b[k]) / scale
        rows.append((k, a[k], b[k], d, d <= TOL))
    d = abs(a["picks_per_min"] - b["picks_per_min"]) / max(b["picks_per_min"], 1e-9)
    rows.append(("picks_per_min", round(a["picks_per_min"], 2), round(b["picks_per_min"], 2), d, d <= TOL))
    da, db = a["perception"]["decisions"], b["perception"]["decisions"]
    d = abs(da - db) / max(db, 1)
    rows.append(("decisions", da, db, d, d <= TOL))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--caps", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--perception", default="truth", choices=["truth", "classic"])
    ap.add_argument("--record", action="store_true", help="record the bag too (CPU of the recorder)")
    ap.add_argument("--timeout", type=float, default=3600)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "m4"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    tag = f"{args.perception}"
    ros = run_ros(args, args.out)
    print(f"ROS     : sorted {ros['sorted_correctly']}, missed {ros['missed']}, {ros['picks_per_min']:.1f} picks/min, "
          f"{ros['sim_time_s']:.1f} s simulated in {ros['wall_s_launch']:.0f} s", flush=True)
    ref = run_no_ros(args)
    print(f"no ROS  : sorted {ref['sorted_correctly']}, missed {ref['missed']}, {ref['picks_per_min']:.1f} picks/min, "
          f"{ref['sim_time_s']:.1f} s simulated in {ref['wall_s']:.0f} s", flush=True)
    rows = compare(ros, ref)
    ok = all(r[4] for r in rows)
    for r in rows:
        print(f"  {r[0]:18s} ROS {r[1]!s:>8s}  no-ROS {r[2]!s:>8s}  diff {r[3] * 100:5.2f} %  {'ok' if r[4] else 'OVER 1 %'}")
    for n, c in sorted(ros["cpu"].items()):
        print(f"  cpu {n:14s} mean {c['mean'] * 100:5.1f} %  peak(5 s) {c['peak_5s'] * 100:5.1f} %  ({c['cpu_s']:.0f} s)")
    out = dict(caps=args.caps, seed=args.seed, perception=args.perception, ros=ros, no_ros=ref,
               comparison=[dict(name=r[0], ros=r[1], no_ros=r[2], diff=r[3], ok=r[4]) for r in rows], accepted=ok)
    json.dump(out, open(os.path.join(args.out, f"summary_{tag}.json"), "w"), indent=1, default=float)
    report(args.out)
    return 0 if (ok or not args.check) else 1


def report(out_dir):
    """REPORT.md from every summary_<mode>.json in out_dir."""
    runs = [json.load(open(os.path.join(out_dir, f"summary_{m}.json"))) for m in ("truth", "classic")
            if os.path.isfile(os.path.join(out_dir, f"summary_{m}.json"))]
    L = ["# Milestone 4 report: the cell on ROS 2", "",
         "Generated by `python sim/tools/report_m4.py [--perception truth|classic] [--record]`: the same run "
         "through `ros2 launch delta_bringup sim.launch.py` (every node its own process, all on the sim's /clock) "
         "and through the no-ROS task, headless, speed=max, default scenario.", ""]
    for r in runs:
        ros, ref = r["ros"], r["no_ros"]
        L += [f"## {r['caps']} caps, perception={r['perception']}, seed {r['seed']}: "
              f"{'within 1 %' if r['accepted'] else 'NOT within 1 %'}", "",
              "| | ROS 2 | no ROS | difference |", "|---|---|---|---|"]
        for c in r["comparison"]:
            L.append(f"| {c['name']} | {c['ros']} | {c['no_ros']} | {c['diff'] * 100:.2f} % |")
        L += [f"| simulated time | {ros['sim_time_s']:.1f} s | {ref['sim_time_s']:.1f} s | |",
              f"| wall time | {ros['wall_s_launch']:.0f} s (launch to exit) | {ref['wall_s']:.0f} s | |",
              f"| missed full steps, MCU rejects | {ros['robot']['missed_full_steps']}, {ros['robot']['mcu_rejects']} | "
              f"{ref['robot']['missed_full_steps']}, {ref['robot']['mcu_rejects']} | |",
              f"| decision latency p99 (sim clock) | {ros['perception']['latency_p99_ms']:.0f} ms | "
              f"{ref['perception']['latency_p99_ms']:.0f} ms | |", "",
              "CPU per node (share of one core; 100 % = one core busy; sampled every 0.5 s from /proc):", "",
              "| node | mean | peak over 5 s | CPU time |", "|---|---|---|---|"]
        for n, c in sorted(ros["cpu"].items()):
            L.append(f"| {n} | {c['mean'] * 100:.0f} % | {c['peak_5s'] * 100:.0f} % | {c['cpu_s']:.0f} s |")
        L.append("")
    L += ["## How the ROS run works", ""] + [f"- {n}" for n in NOTES] + [""]
    open(os.path.join(out_dir, "REPORT.md"), "w").write("\n".join(L))


NOTES = [
    "Nodes (structure doc 2): sim (delta_sim, Python: MuJoCo cell + MCU emulator on the mcu_bridge topics), "
    "perception (delta_perception_sim for truth/classic; delta_perception for model, a placeholder until the AI "
    "team's model comes), motion (delta_motion, C++, core/planner.hpp), recorder (ros2 bag, MCAP), and in windowed "
    "runs camera_window (sim only). Topics and QoS as structure doc 3.",
    "Clock: the sim publishes /clock; every other node runs with use_sim_time. MCU time = PC time = sim time in "
    "the sim (McuState.mcu_to_pc_offset_us = 0), so every timing in the run is sim time.",
    "Lockstep: the sim waits for the motion node to answer each McuState (its moves in the MCU queue before the "
    "next tick) and for perception to finish each frame, and delivers the decisions at their release time "
    "(trigger tick + latency_ms in truth mode, + measured CPU time in classic). The result does not depend on how "
    "fast each process runs: speed=max is as fast as the slowest node. The sync topics (/sim/sync/*) are sim only; "
    "the real MCU does not wait.",
    "Differences with the no-ROS run: the planner runs on each McuState (500 Hz, structure doc 3) instead of every "
    "1 ms tick; decisions and move durations go through float32 message fields. Hence small differences in "
    "picks/min.",
    "Parameters: the motion node's PlannerConfig comes from delta_sim_py/ros_params.py (robot.yaml, the MJCF masses, "
    "the stepper pull-out curve, the run options), written to <run>/motion_params.yaml by the launch file; the "
    "perception node reads the camera calibration (<run>/camera.yaml) and, for classic, the labelled frames the sim "
    "renders at start-up (<run>/calibration_frames.pkl).",
    "Wall times are from this laptop (powersave or performance CPU governor, other jobs running) and vary; the "
    "classic pair, run alone, took 193 s with and without ROS.",
    "Not on the bag: the raw camera frames (structure doc 6.5); /perception/preview (JPEG of each frame, < 2 Hz) is.",
]


if __name__ == "__main__":
    sys.exit(main())
