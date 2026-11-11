"""Milestone 1: kinematic path of a pick-and-place cycle through delta_core, sampled at 1 kHz."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import plan_cycle  # noqa: E402
from delta_sim_py.robot import Robot  # noqa: E402

ROBOT = Robot.from_yaml()
C, M = ROBOT.cfg["cell"], ROBOT.cfg["motion"]
CASES = [(lane, b, x) for lane in range(3) for b in range(4) for x in (C["pick_window_x"][0], 0.0, C["pick_window_x"][1])]


def cycle(lane, b, x, a_max=M["a_max"]):
    segs = plan_cycle.build_cycle(ROBOT, lane, b, x, a_max, M["lift"], M["dwell"], C["belt_speed"])
    return segs, plan_cycle.sample(ROBOT, segs, M["rate_hz"])


@pytest.mark.parametrize("lane,b,x", CASES)
def test_ik_fk_roundtrip_every_sample(lane, b, x):
    _, s = cycle(lane, b, x)
    assert s["fk_err"].max() < 1e-6


@pytest.mark.parametrize("lane,b,x", CASES)
def test_cycle_is_feasible(lane, b, x):
    _, s = cycle(lane, b, x)
    lo, hi = ROBOT.theta_limits
    assert (s["th"] > lo).all() and (s["th"] < hi).all()
    # GateMove.plan sizes the whole move (gate + belt-speed blend) to a_max
    assert np.linalg.norm(s["a"], axis=1).max() <= M["a_max"] * (1 + 1e-6)


def test_cycle_is_continuous_and_periodic():
    segs, s = cycle(1, 2, 0.0)
    vb = np.array([C["belt_speed"], 0, 0])
    for (_, a), (_, b) in zip(segs, segs[1:]):
        pa, va, aa = (np.array(q) for q in a.eval(a.duration()))
        pb, vb_, ab = (np.array(q) for q in b.eval(0.0))
        assert np.allclose(pa, pb, atol=1e-12) and np.allclose(va, vb_, atol=1e-12) and np.allclose(aa, ab, atol=1e-9)
    first, last = segs[0][1].eval(0.0), segs[-1][1].eval(segs[-1][1].duration())
    assert np.allclose(first[0], last[0], atol=1e-12) and np.allclose(first[1], last[1], atol=1e-12)
    # cup tracks the cap at belt speed during the pick dwell, and lands where the cap is
    pick = s["seg"] == 0
    assert np.allclose(s["v"][pick], vb, atol=1e-12)
    assert np.allclose(last[0], ROBOT.pick_point(0.0, 1), atol=1e-9)


def test_place_is_over_the_bin_and_still():
    segs, _ = cycle(0, 3, 0.08)
    p, v, _ = segs[2][1].eval(0.0)
    assert np.allclose(p, ROBOT.bin_point(3), atol=1e-9) and np.allclose(v, 0, atol=1e-12)


def test_step_rate_matches_drive():
    _, s = cycle(2, 0, -0.08)
    d = ROBOT.cfg["drive"]
    per_rev = d["steps_per_rev"] * d["microsteps"] * d["ratio"]
    assert per_rev == 19200     # Technical Sheet 4.4
    assert np.allclose(s["step_rate"], np.abs(s["thd"]) * per_rev / (2 * np.pi))
    assert np.allclose(s["motor_rpm"] * per_rev / 60 / d["ratio"], s["step_rate"])


def test_summary_against_technical_sheet(tmp_path):
    out = plan_cycle.main(["--out", str(tmp_path), "--no-plot"])
    # Section 4.3: average cycle 0.431 s at 40 m/s^2 over the layout; 4.1: average move 147 mm in 0.176 s
    assert out["mean_cycle_time_s"] == pytest.approx(0.431, abs=0.015)
    assert out["mean_move"]["T_s"] == pytest.approx(0.176, abs=0.006)
    # Section 3.4: kappa between 1.09 and 1.57 at the pick and place poses
    assert out["worst"]["max_condition_number"]["value"] < 1.6
    assert (tmp_path / "summary.json").exists()
