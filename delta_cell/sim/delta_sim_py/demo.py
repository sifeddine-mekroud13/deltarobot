"""The cell without ROS: python -m delta_sim_py.demo [option=value ...]   (options: RUNNING_guide.md, --help)

Opens the MuJoCo viewer (the cell running the task) and the camera window (live overhead view with the
published detections, the robot's next target and the counters), paced to `speed` x real time. Writes a run
folder: config_resolved.yaml, log.txt, picks.csv, summary.json. ./run_demo.sh --no-ros runs this;
./run_demo.sh runs the same cell through ROS 2 (delta_bringup sim.launch.py).
"""
import json
import os
import sys
import time

import numpy as np

from . import config as C


class Tee:
    def __init__(self, path):
        self.f = open(path, "w")

    def __call__(self, *a):
        s = " ".join(str(x) for x in a)
        print(s, flush=True)
        self.f.write(s + "\n")
        self.f.flush()


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if any(a in ("--help", "-h", "help") for a in argv):
        print(C.help_text())
        return 0
    try:
        opts = C.resolve(argv)
    except (C.OptionError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    run = C.run_dir(opts)
    C.dump(opts, os.path.join(run, "config_resolved.yaml"))
    log = Tee(os.path.join(run, "log.txt"))
    log(f"run folder: {run}")
    log("options: " + " ".join(f"{k}={C.fmt_value(v)}" for k, v in opts.items() if k != "_meta"))
    if opts["record"]:
        log("record=on: rosbags are recorded by the ROS 2 launch (./run_demo.sh without --no-ros); this run writes picks.csv and summary.json")

    from .task import Task
    task = Task(opts, log=log)
    windows = not opts["headless"]
    viewer = cam = None
    if windows and opts["viewer"]:
        from .viewer import LiveViewer
        viewer = LiveViewer(task.cell.sim, speed=0, follow=opts["follow_cam"])     # demo paces, not the viewer
    if windows and opts["camera_window"]:
        import cv2
        from delta_perception_sim.overlay import Overlay
        cam = Overlay(task.cal, task.fc, task.robot.cfg, opts["colours"])
        cv2.namedWindow("delta cell camera", cv2.WINDOW_AUTOSIZE)
    speed = None if opts["speed"] == "max" else float(opts["speed"])
    wall0, t0 = time.perf_counter(), task.t
    next_view, next_cam = 0.0, 0.0
    log(f"running: {'duration ' + C.fmt_value(opts['duration']) + ' s' if opts['caps'] is None else str(opts['caps']) + ' caps'}, "
        f"perception={opts['perception']}, speed={C.fmt_value(opts['speed'])}")
    try:
        while not task.finished():
            task.step()
            t = task.t
            if viewer is not None and t >= next_view:
                next_view = t + 1 / 20
                viewer(task.cell.sim)
            if cam is not None and t >= next_cam:
                next_cam = t + 0.2
                if not show_camera(task, cam, opts):
                    break
            if speed:
                ahead = (t - t0) / speed - (time.perf_counter() - wall0)
                if ahead > 0.002:
                    time.sleep(ahead)
            if task.cell.sim.t_us % 10_000_000 == 0:
                s = task.score.summary(task)
                log(f"t={t:6.1f} s  caps {s['caps_spawned']}  sorted {s['sorted_correctly']}  missed {s['missed']}  "
                    f"picks/min {s['picks_per_min']:.1f}")
    except KeyboardInterrupt:
        log("interrupted")
    finally:
        if viewer is not None:
            viewer.close()
        if cam is not None:
            import cv2
            cv2.destroyAllWindows()
    s = task.score.write(task, run)
    log(json.dumps(s, indent=1, default=float))
    log(f"wall time {time.perf_counter() - wall0:.1f} s for {task.t:.1f} s simulated; results in {run}")
    return 0


def show_camera(task, ov, opts):
    import cv2
    import delta_core
    cell = task.cell
    img = cell.camera.render_live()
    count = cell.io.conveyor_count()
    target = task.planner.target()
    left = ov.camera(img, task.observations, task.last_obs_count, count, target) if opts["overlay"] else \
        cv2.resize(cv2.cvtColor(img, cv2.COLOR_RGB2BGR), None, fx=ov.scale, fy=ov.scale)
    cup = None
    if task.out is not None:
        p = task.robot.kin.fk(list(task.out.theta_enc))          # from the encoder angles of the MCU state
        cup = p[:2] if p is not None else None
    s = task.score.summary(task)
    counters = {"t": f"{task.t:.1f} s", "caps seen": len(task.decisions), "picked": s["caps_in_bins"],
                "sorted correctly": s["sorted_correctly"], "missed": s["missed"],
                "picks/min": f"{s['picks_per_min']:.1f}", "perception": opts["perception"]}
    pending = [d for d in task.decisions.values()]
    right = ov.panel(left.shape[0], pending, count, cup, target, opts["pick_window"], counters) if opts["overlay"] else \
        ov.panel(left.shape[0], [], count, None, 0, opts["pick_window"], {})
    cv2.imshow("delta cell camera", ov.compose(left, right))
    k = cv2.waitKey(1) & 0xFF
    return k != ord("q") and cv2.getWindowProperty("delta cell camera", cv2.WND_PROP_VISIBLE) >= 1


if __name__ == "__main__":
    sys.exit(main())
