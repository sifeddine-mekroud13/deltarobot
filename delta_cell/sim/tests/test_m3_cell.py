"""Milestone 3: belt, caps, beam trigger, camera, suction, perception, run options, and the task end to end."""
import os

import numpy as np
import pytest
import yaml

from delta_sim_py import config as C
from delta_sim_py.cell import CellSim
from delta_sim_py.robot import Robot

ROBOT = Robot.from_yaml()
CFG = ROBOT.cfg
COLOURS = yaml.safe_load(open(C.COLOURS))


def cell(*args, camera=True, seed=0):
    return CellSim(ROBOT, C.resolve(["headless", *args]), COLOURS, seed=seed, camera=camera)


def test_caps_ride_at_conveyor_speed_and_triggers_every_40_mm():
    c = cell("lanes=1", "max_abreast=1")
    counts, cap_x = [], []
    while c.sim.t < 12.0:
        c.tick(log=False)
        counts += [ev.conveyor_count for ev, _, _ in c.frames]
        if c.caps and c.sim.t_us % 500000 == 0:
            cap_x.append((c.travel(), c.pool.pos(c.caps[0])[0] if c.caps[0].riding else c.d.qpos[c.pool.qadr[c.caps[0].slot]]))
    from delta_sim_py.robot import conveyor_mm_per_step
    mm = conveyor_mm_per_step(CFG)
    # 26.7 mm/s from the conveyor count
    assert c.travel() == pytest.approx(12.0 * 0.0267, rel=2e-3)
    # the cap moves exactly with the belt
    tr, x = np.array(cap_x).T
    assert np.allclose(np.diff(x), np.diff(tr), atol=2e-5)
    # one frame every 40 mm while armed
    d = np.diff(counts) * mm
    assert len(counts) >= 3 and np.allclose(d, CFG["cell"]["trigger_every_mm"], atol=0.03)


def test_camera_projection_matches_the_calibration_homography():
    from delta_perception_sim.frames import Calibration, FrameC
    c = cell()
    fc = FrameC(CFG)
    cal = Calibration(c.camera.intrinsics(), fc)
    assert cal.residual_mm < 1e-3
    z = CFG["cell"]["belt_z"] + fc.cap_top_mm * 1e-3
    for x, y in ((0, 0), (40, -60), (-45, 70)):
        uv = c.camera.project(np.array([[fc.X0 + x * 1e-3, fc.Y0 + y * 1e-3, z]]))[0]
        assert np.allclose(cal.to_c([uv])[0], [x, y], atol=1e-3)
    # the view covers the belt width + 20 mm each side across, at the belt plane
    w, h = CFG["cell"]["camera"]["resolution"]
    cal_belt = Calibration(c.camera.intrinsics(), fc, plane_mm=0.0)
    across = cal_belt.to_c([[0, h / 2], [w, h / 2]])
    assert abs(across[0, 1] - across[1, 1]) == pytest.approx(1e3 * CFG["cell"]["camera"]["view_across"], rel=1e-3)


def test_suction_grip_and_release_timing():
    c = cell("vacuum_delay_ms=30", camera=False)
    cap = c.spawner.row(0, 0, 0, 0.1)[0][0]
    cap.slot = c.pool.free_slot()
    tip = c.d.site_xpos[c.sim.mdl.tcp].copy()
    c.pool.place(cap, np.array([tip[0], tip[1], tip[2] - cap.height / 2 - 0.0005]), np.zeros(3))
    c.pool.set_physical(cap, True)
    cap.riding = False
    c.caps.append(cap)
    c.io.valve_at(c.sim.t_us + 2000, True)
    t_on = c.sim.t_us + 2000
    t_grip = t_conf = None
    while c.sim.t_us < t_on + 60000:
        c.tick(log=False)
        if t_grip is None and c.suction.gripped is cap:
            t_grip = c.sim.t_us
        if t_conf is None and c.io.vacuum_flags() & 2:
            t_conf = c.sim.t_us
    assert t_grip is not None and abs((t_grip - t_on) * 1e-3 - 30) < 2.5        # vacuum_delay_ms
    assert t_conf is not None and t_conf - t_on <= CFG["cell"]["vacuum"]["grip_window_ms"] * 1e3 + 2000
    t_off = c.sim.t_us + 2000
    c.io.valve_at(t_off, False)
    t_rel = None
    while c.sim.t_us < t_off + 40000:
        c.tick(log=False)
        if t_rel is None and c.io.vacuum_flags() & 8:
            t_rel = c.sim.t_us
    assert t_rel is not None and (t_rel - t_off) * 1e-3 <= CFG["cell"]["vacuum"]["release_ms"] + 2
    assert c.suction.gripped is None and cap.state == "falling"


def test_grip_fail_fault_stops_the_seal():
    c = cell("grip_fail=1", camera=False)
    cap = c.spawner.row(0, 0, 0, 0.1)[0][0]
    cap.slot = c.pool.free_slot()
    tip = c.d.site_xpos[c.sim.mdl.tcp].copy()
    c.pool.place(cap, np.array([tip[0], tip[1], tip[2] - cap.height / 2 - 0.0005]), np.zeros(3))
    c.pool.set_physical(cap, True)
    cap.riding = False
    c.caps.append(cap)
    c.io.valve_at(c.sim.t_us + 2000, True)
    for _ in range(60):
        c.tick(log=False)
    assert c.suction.gripped is None and c.io.vacuum_flags() & 4      # grip failed


def test_options_layers_errors_and_replay(tmp_path):
    o = C.resolve(["scenario=stress", "rate=95", "seed=3"])
    assert o["a_max"] == 50 and o["rate"] == 95 and o["seed"] == 3 and o["belt_speed"] == pytest.approx(26.7)
    for bad in (["nope=1"], ["rate=x"], ["perception=foo"], ["scenario=nope"], ["lanes=7"]):
        with pytest.raises(C.OptionError):
            C.resolve(bad)
    p = tmp_path / "config_resolved.yaml"
    C.dump(o, str(p))
    r = C.resolve([f"from={p}"])
    assert {k: v for k, v in r.items() if k != "_meta"} == {k: v for k, v in o.items() if k != "_meta"}
    assert "a_max" in C.help_text() and "m/s²" in C.help_text()


def test_truth_perception_one_decision_per_cap():
    from delta_sim_py.task import Task
    t = Task(C.resolve(["headless", "perception=truth", "duration=25"]), log=lambda *a: None)
    while not t.finished():
        t.step()
    s = t.summary()
    assert s["perception"]["unmatched"] == 0
    assert len(t.decisions) == s["perception"]["matched"]           # no duplicate decisions
    assert s["perception"]["pos_err_rms_mm"] == pytest.approx(0.5 * np.sqrt(2), rel=0.4)   # pos_noise_mm per axis
    assert s["perception"]["latency_p99_ms"] <= 50 + 2


def test_task_end_to_end_and_deterministic():
    from delta_sim_py.task import Task

    def run():
        t = Task(C.resolve(["headless", "perception=truth", "caps=6", "lanes=1", "max_abreast=1", "rate=30"]),
                 log=lambda *a: None)
        while not t.finished():
            t.step()
        return t
    a, b = run(), run()
    sa = a.summary()
    assert sa["sorted_correctly"] == 6 and sa["missed"] == 0 and sa["robot"]["missed_full_steps"] == [0, 0, 0]
    assert sa["robot"]["mcu_rejects"] == 0
    assert a.score.rows() == b.score.rows()


@pytest.mark.parametrize("mode", ["truth", "classic"])
def test_every_decision_on_time(mode):
    """AI sheet 1.3: within 200 ms of the cap's last fully visible frame, and before its centre passes
    x = -110 mm (robot frame). Also one decision per cap."""
    from delta_sim_py.task import Task
    t = Task(C.resolve(["headless", f"perception={mode}", "duration=45", "seed=4"]), log=lambda *a: None)
    while not t.finished():
        t.step()
    decs = list(t.score.dec.values())
    assert len(decs) >= 30 and t.score.unmatched == 0 and len(t.decisions) == len(decs)
    late = [d for d in decs if d["latency_ms"] > 200]
    past = [d for d in decs if d["x_at_decision"] is not None and d["x_at_decision"] > CFG["cell"]["decision_deadline_x"]]
    assert not late, f"{len(late)} decisions later than 200 ms: {[round(d['latency_ms']) for d in late]}"
    assert not past, f"{len(past)} decisions after x = -110 mm"


def test_failed_grips_never_stop_the_robot():
    """After a failed grip the robot is still moving with the belt; the next cap may not be in the pick window
    yet. The planner must not intercept it upstream of the window (the arms pass their hard stops there), and
    the MCU must accept every move (a rejected move used to freeze the robot for the rest of the run)."""
    from delta_sim_py.task import Task
    t = Task(C.resolve(["headless", "perception=truth", "grip_fail=0.3", "duration=40", "seed=2"]), log=lambda *a: None)
    while not t.finished():
        t.step()
    s = t.summary()
    assert s["robot"]["mcu_rejects"] == 0, t.mcu_rejects[:3]
    assert s["missed_reasons"].get("grip failed", 0) >= 1                  # the case did happen
    w0, w1 = (v * 1e-3 for v in t.o["pick_window"])
    for e in t.events:
        if e.t_pick_us:
            assert w0 - 1e-6 <= e.x_pick <= w1 + 1e-6, e.x_pick
    assert s["sorted_correctly"] >= 0.6 * s["caps_finished"]
