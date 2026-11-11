"""Milestone 0: the inputs copied into this repo load and agree with each other.

- the delta_core Python module (C++ core) gives the same IK/FK as analysis/kinematics.py
- the MJCF passes validate_mujoco.py (loop closure, hold, moves vs the kinematics)
- the geometry in the MJCF matches config/robot.yaml
"""
import os
import subprocess
import sys

import mujoco
import numpy as np
import pytest
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "analysis"))
import delta_core  # noqa: E402
from kinematics import Delta  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(ROOT, "config", "robot.yaml")))
G = CFG["geometry"]
XML = os.path.join(ROOT, "sim", "models", "delta_cell.xml")


def core_kin():
    return delta_core.Kinematics(G["R"], G["r"], G["L1"], G["L2"], list(np.deg2rad(G["phi_deg"])))


def test_core_matches_python_reference():
    k, d = core_kin(), Delta(G["R"], G["r"], G["L1"], G["L2"])
    rng = np.random.default_rng(0)
    n = 0
    for _ in range(500):
        x = np.array([rng.uniform(-.12, .12), rng.uniform(-.12, .12), rng.uniform(-.29, -.20)])
        th_c = k.ik(list(x))
        th_p, ok = d.ik(x)
        assert (th_c is not None) == bool(ok)
        if th_c is None:
            continue
        n += 1
        assert np.allclose(th_c, th_p, atol=1e-12)
        assert np.linalg.norm(np.array(k.fk(th_c)) - x) < 1e-9
    assert n > 400


def test_mjcf_matches_robot_yaml():
    m = mujoco.MjModel.from_xml_path(XML)
    assert m.opt.timestep == pytest.approx(CFG["sim"]["timestep"])
    lo, hi = np.deg2rad(G["theta_min_deg"]), np.deg2rad(G["theta_max_deg"])
    for i, phi in enumerate(np.deg2rad(G["phi_deg"]), start=1):
        b = m.body(f"arm{i}")
        assert np.allclose(b.pos, [G["R"] * np.cos(phi), G["R"] * np.sin(phi), 0], atol=1e-6)
        assert np.allclose(m.jnt_range[m.joint(f"j{i}").id], [lo, hi], atol=1e-5)
    tcp = m.site("platform_tcp")
    assert tcp.pos[2] == pytest.approx(-G["tcp_offset"])
    gear = m.actuator_gear[:3, 0]
    assert np.allclose(gear, CFG["drive"]["ratio"] * CFG["drive"]["belt_efficiency"])


def test_validate_mujoco_passes(tmp_path):
    out = subprocess.run([sys.executable, os.path.join(ROOT, "sim", "tools", "validate_mujoco.py"),
                          "--out", str(tmp_path / "validation.json")], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout + out.stderr
    assert out.stdout.strip().splitlines()[-1] == "PASS"
