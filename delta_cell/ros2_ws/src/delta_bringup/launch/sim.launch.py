"""sim.launch.py (ROS 2 structure doc 5): perception, motion, sim, recorder, and in windowed runs the camera window.

    ros2 launch delta_bringup sim.launch.py                       # windows, classic perception, real time
    ros2 launch delta_bringup sim.launch.py perception:=truth speed:=max headless:=on caps:=100
    ros2 launch delta_bringup sim.launch.py options:="scenario=stress seed=3 headless"
    ./run_demo.sh scenario=stress seed=3 headless                 # the same, from the repo (sources everything)

Every run option of config/options.yaml (RUNNING_guide.md) is a launch argument; `options:=` takes them as
key=value words like ./run_demo.sh. Layers: robot.yaml < scenario < options; an unknown option stops the
launch. The run folder gets config_resolved.yaml (replay with from=...), motion_params.yaml, log.txt,
picks.csv, summary.json and bag/ (MCAP, record=on).

Every node runs as its own process on the sim's /clock (use_sim_time). The run ends when the sim node exits
(caps or duration reached, or its window closed); the launch then stops the others.
"""
import os
import shlex
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

# not on the bag: the raw camera frames (structure doc 6.5: images only as the 2 Hz preview)
BAG_TOPICS = ["/clock", "/mcu/state", "/mcu/trigger", "/mcu/command", "/mcu/io", "/perception/observations",
              "/perception/decisions", "/perception/preview", "/cell/events", "/cell/faults", "/motion/target",
              "/sim/ground_truth"]


def repo_root():
    if os.environ.get("DELTA_ROOT"):
        return os.environ["DELTA_ROOT"]
    p = os.path.dirname(os.path.realpath(__file__))
    while p != os.path.dirname(p):
        if os.path.isfile(os.path.join(p, "config", "robot.yaml")):
            return p
        p = os.path.dirname(p)
    raise RuntimeError("delta_cell repo not found: source scripts/env.sh (or set DELTA_ROOT)")


ROOT = repo_root()
for _p in (os.path.join(ROOT, "build", "core"), os.path.join(ROOT, "sim"),
           os.path.join(ROOT, "ros2_ws", "src", "delta_perception_sim")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
from delta_sim_py import config as C  # noqa: E402

OPTION_NAMES = list(C.specs()[0])


def setup(context):
    lc = context.launch_configurations
    words = [w for w in shlex.split(lc.get("options", "")) if w.strip()]
    words += [f"{k}={lc[k]}" for k in OPTION_NAMES if lc.get(k, "") != ""]
    known = set(OPTION_NAMES) | {"options"}
    unknown = [k for k in lc if k not in known]
    if unknown:
        raise RuntimeError(f"unknown launch argument(s): {', '.join(unknown)} (see ./run_demo.sh --help)")
    try:
        o = C.resolve(words)
    except (C.OptionError, OSError) as e:
        raise RuntimeError(f"options: {e}") from None
    run = C.run_dir(o)
    C.dump(o, os.path.join(run, "config_resolved.yaml"))
    from delta_sim_py.ros_params import write_motion_params
    motion_yaml = write_motion_params(o, os.path.join(run, "motion_params.yaml"))
    with open(os.path.join(run, "log.txt"), "w") as f:
        f.write(f"run folder: {run}\noptions: "
                + " ".join(f"{k}={C.fmt_value(v)}" for k, v in o.items() if k != "_meta") + "\n")

    windows = not o["headless"]
    common = dict(output="screen", emulate_tty=True)
    sim = Node(package="delta_sim", executable="sim", name="sim",
               parameters=[{"run_dir": run, "sim_sync": True}], **common)
    actions = [LogInfo(msg=f"run folder: {run}"), sim]
    if o["perception"] == "model":
        perception = Node(package="delta_perception", executable="perception", name="perception",
                          parameters=[{"run_dir": run, "sim_sync": True, "use_sim_time": True}], **common)
    else:
        perception = Node(package="delta_perception_sim", executable="perception_sim", name="perception",
                          parameters=[{"run_dir": run, "sim_sync": True, "use_sim_time": True}], **common)
    motion = Node(package="delta_motion", executable="motion", name="motion",
                  parameters=[motion_yaml, {"sim_sync": True, "use_sim_time": True}], **common)
    actions += [perception, motion]
    if windows and o["camera_window"]:
        actions.append(Node(package="delta_sim", executable="camera_window", name="camera_window",
                            parameters=[{"run_dir": run, "use_sim_time": True}], **common))
    if o["record"]:
        # ros2 bag exits with code 2 (= SIGINT) when stopped, which the launch reports as "process has died";
        # the wrapper stops it with SIGTERM (a background job ignores SIGINT), waits for the bag to be closed, and exits 0
        rec = " ".join(shlex.quote(w) for w in ["ros2", "bag", "record", "-s", "mcap", "-o", os.path.join(run, "bag"),
                                                 "--use-sim-time", "--include-hidden-topics", *BAG_TOPICS])
        actions.append(ExecuteProcess(
            cmd=["bash", "-c", f"{rec} & pid=$!; trap 'kill -TERM $pid 2>/dev/null; wait $pid; exit 0' INT TERM; "
                               "wait $pid; exit 0"], output="log", name="recorder"))
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=sim, on_exit=[LogInfo(msg=f"sim finished; results in {run}"),
                                    EmitEvent(event=Shutdown(reason="sim finished"))])))
    return actions


def generate_launch_description():
    args = [DeclareLaunchArgument("options", default_value="",
                                  description="run options as key=value words, e.g. \"scenario=stress seed=3 headless\"")]
    sp = C.specs()[0]
    for k in OPTION_NAMES:
        args.append(DeclareLaunchArgument(k, default_value="", description=str(sp[k].get("help", ""))[:200]))
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
