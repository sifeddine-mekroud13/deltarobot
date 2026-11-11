"""config/robot.yaml, the single source of truth, and the quantities derived from it."""
import math
import os
from dataclasses import dataclass

import numpy as np
import yaml

import delta_core

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ROBOT_YAML = os.path.join(ROOT, "config", "robot.yaml")


def load(path=ROBOT_YAML):
    with open(path) as f:
        return yaml.safe_load(f)


@dataclass(frozen=True)
class Robot:
    cfg: dict

    @classmethod
    def from_yaml(cls, path=ROBOT_YAML):
        return cls(load(path))

    @property
    def kin(self):
        g = self.cfg["geometry"]
        return delta_core.Kinematics(g["R"], g["r"], g["L1"], g["L2"], list(np.deg2rad(g["phi_deg"])))

    @property
    def theta_limits(self):
        """Hard stops (rad)."""
        g = self.cfg["geometry"]
        return np.deg2rad(g["theta_min_deg"]), np.deg2rad(g["theta_max_deg"])

    @property
    def microsteps_per_joint_rad(self):
        """Motor microsteps per radian of arm rotation: steps_per_rev x microsteps x ratio / 2 pi."""
        d = self.cfg["drive"]
        return d["steps_per_rev"] * d["microsteps"] * d["ratio"] / (2 * np.pi)

    def pick_point(self, x, lane):
        """Platform ball-plane point above a cap centre at belt position x on lane index `lane`."""
        c = self.cfg["cell"]
        return np.array([x, c["lanes_y"][lane], c["pick_z"]])

    def bin_point(self, b):
        """Platform ball-plane point above bin b (0..3 = bins_x order)."""
        c = self.cfg["cell"]
        return np.array([c["bins_x"][b], c["bins_y"], c["pick_z"]])


def conveyor_mm_per_step(cfg):
    """Belt travel per conveyor microstep (mm), exact from the drive: pi d_roller / (ratio x steps x microsteps).
    Counts stay integer steps everywhere; only this ratio converts them."""
    cv = cfg["cell"]["conveyor"]
    return math.pi * cv["roller_diameter"] * 1e3 / (cv["ratio"] * cv["steps_per_rev"] * cv["microsteps"])
