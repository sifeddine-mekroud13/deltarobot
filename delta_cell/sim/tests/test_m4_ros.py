"""Milestone 4: the ROS 2 nodes. The 100-cap comparison with the no-ROS run is the m4_100_caps suite
(sim/tools/report_m4.py --check)."""
import json
import os
import subprocess

import pytest
import yaml

from delta_sim_py import config as C
from delta_sim_py.robot import ROOT

pytestmark = pytest.mark.skipif(not os.path.isdir(os.path.join(ROOT, "ros2_ws", "install", "delta_bringup")),
                                reason="ros2_ws not built (./setup.sh)")


def test_interface_constants():
    from delta_interfaces.msg import Fault, McuState, PickEvent
    from delta_interfaces.srv import SetMode
    import delta_core
    assert (Fault.SEVERITY_INFO, Fault.SEVERITY_WARN, Fault.SEVERITY_STOP) == (0, 1, 2)
    assert {SetMode.Request.MODE_HOME, SetMode.Request.MODE_RESET_FAULT} == {3, 4}
    # PickEvent.REASON_* are the planner's PickReason values (the motion node casts one to the other)
    for name, v in (("PLACED", "Placed"), ("TOO_LATE", "TooLate"), ("GRIP_FAILED", "GripFailed"),
                    ("DROPPED", "Dropped"), ("UNREACHABLE", "Unreachable")):
        assert getattr(PickEvent, f"REASON_{name}") == int(getattr(delta_core.PickReason, v))
    # McuState.VACUUM_* are the MCU's flags
    assert (McuState.VACUUM_VALVE_ON, McuState.VACUUM_GRIP_CONFIRMED, McuState.VACUUM_GRIP_FAILED,
            McuState.VACUUM_RELEASED, McuState.VACUUM_DROPPED) == (1, 2, 4, 8, 16)


def test_motion_params_are_the_no_ros_planner_config():
    from delta_sim_py.ros_params import motion_params
    from delta_sim_py.task import planner_config
    from delta_sim_py.cell import CellSim
    from delta_sim_py.robot import Robot
    o = C.resolve(["headless", "a_max=50", "pick_window=-70:60", "tracking=off"])
    p = motion_params(o)
    robot = Robot.from_yaml()
    cell = CellSim(robot, o, yaml.safe_load(open(C.COLOURS)), camera=False)
    pc = planner_config(robot, o, cell.sim)
    assert p["a_max"] == 50 and p["window_x0"] == pytest.approx(-0.07) and p["tracking"] is False
    for k in ("pick_z", "place_z", "lift", "dwell", "X0", "Y0", "mm_per_step", "belt_speed", "payload"):
        assert p[k] == pytest.approx(getattr(pc, k), rel=1e-12), k
    assert p["drive_i_peak"] == pytest.approx(pc.drive.i_peak) and p["mass_I_arm"] == pytest.approx(pc.mass.I_arm)
    assert p["start"] == pytest.approx(list(cell.sim.home))


def test_launch_rejects_unknown_arguments():
    r = subprocess.run(["ros2", "launch", "delta_bringup", "sim.launch.py", "bogus:=1"], capture_output=True,
                       text=True, timeout=120)
    assert r.returncode != 0 and "unknown launch argument" in (r.stdout + r.stderr)
    r = subprocess.run(["ros2", "launch", "delta_bringup", "sim.launch.py", "options:=nope=1"], capture_output=True,
                       text=True, timeout=120)
    assert r.returncode != 0 and "unknown option" in (r.stdout + r.stderr)


def test_small_run_through_ros_matches_no_ros(tmp_path):
    """6 caps on one lane through every node: the same outcome as the no-ROS task, a bag, and the run folder."""
    words = ["headless", "speed=max", "perception=truth", "caps=6", "lanes=1", "max_abreast=1", "rate=30"]
    r = subprocess.run(["ros2", "launch", "delta_bringup", "sim.launch.py",
                        "options:=" + " ".join(words + [f"log_dir={tmp_path}"])],
                       capture_output=True, text=True, timeout=1200, cwd=ROOT)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    (run,) = [p for p in tmp_path.iterdir() if p.is_dir()]
    for f in ("config_resolved.yaml", "motion_params.yaml", "log.txt", "picks.csv", "summary.json", "bag"):
        assert (run / f).exists(), f
    s = json.load(open(run / "summary.json"))
    from delta_sim_py.task import Task
    t = Task(C.resolve(words), log=lambda *a: None)
    while not t.finished():
        t.step()
    ref = t.summary()
    for k in ("sorted_correctly", "missed", "wrong_bin", "uncertain", "caps_in_bins"):
        assert s[k] == ref[k], k
    assert s["robot"]["missed_full_steps"] == [0, 0, 0] and s["robot"]["mcu_rejects"] == 0
    assert s["picks_per_min"] == pytest.approx(ref["picks_per_min"], rel=0.01)
    # the replay of the ROS run's options is the same run
    assert C.resolve([f"from={run / 'config_resolved.yaml'}"])["caps"] == 6
