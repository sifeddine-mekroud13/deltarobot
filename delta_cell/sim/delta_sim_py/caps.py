"""Caps on the belt: spawning (rows of up to max_abreast caps on the lanes, at the requested rate),
their life (belt, gripped, falling, in a bin, overflow) and the ground truth the scoring uses.

Sizes, masses and colours come from robot.yaml cell.caps and config/colours.yaml; every cap is a
cylinder from the model's pool (cell_model.N_CAPS), resized and recoloured when it is spawned.
"""
import colorsys
import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .cell_model import CAP_H0, CAP_R0, N_CAPS, PARK

OFF_CLASS = 255           # colour class of an off-colour cap (AI sheet 1.1: 255 = unknown)


@dataclass
class Cap:
    id: int                       # ground-truth id (spawn order)
    slot: int                     # pool index
    colour: str
    cls: int                      # 0, 1, 2 or OFF_CLASS
    expected_bin: int             # cls, or 3 for an off-colour cap
    rgb: tuple
    diameter: float
    height: float
    mass: float
    lane: int
    t_spawn: float
    state: str = "belt"           # belt | gripped | falling | bin | overflow | lost
    bin: int = -1                 # bin it ended in (0..3), -1 = none
    t_done: float = None
    slipped_mm: float = 0.0       # fault injection: shift applied after it was photographed
    riding: bool = True           # carried kinematically by the belt (collisions off) until something can happen
    off_belt: bool = False        # past the drive roller: no longer touches the belt tiles
    b: float = 0.0                # belt coordinate while riding: x = b + belt travel
    y: float = 0.0                # lane y while riding
    z: float = 0.0                # centre height while riding (resting on the belt)
    notes: list = field(default_factory=list)


class CapPool:
    """The pool bodies of the model and what is on them."""

    def __init__(self, m, d):
        self.m, self.d = m, d
        self.body = [m.body(f"cap{k}").id for k in range(N_CAPS)]
        self.geom = [m.geom(f"cap{k}").id for k in range(N_CAPS)]          # collision box
        self.vis = [m.geom(f"capv{k}").id for k in range(N_CAPS)]          # visible cylinder
        # collision meshes (16-sided prisms): their vertices as compiled, rescaled per cap at spawn. A pure
        # scaling keeps the convex hull's topology, so MuJoCo's precomputed hull graph stays valid.
        self.mesh = [m.geom_dataid[g] for g in self.geom]
        self.mesh_v0 = [m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]].copy() for i in self.mesh]
        self.qadr = [m.jnt_qposadr[m.body_jntadr[b]] for b in self.body]
        self.vadr = [m.jnt_dofadr[m.body_jntadr[b]] for b in self.body]
        self.caps = [None] * N_CAPS          # Cap on each slot (None = parked)

    def pos(self, cap):
        return self.d.xpos[self.body[cap.slot]].copy()

    def vel(self, cap):
        v = self.vadr[cap.slot]
        return self.d.qvel[v:v + 3].copy()

    def set_physical(self, cap, on, belt=True):
        """Collisions of a cap: off (riding); on the belt with caps (1), static cell shapes (2) and the belt tiles
        (4); once off the belt (chute, tote) with the static shapes only: caps piling up in the chute and the
        tote spun each other up through their mesh contacts, and those caps are already scored."""
        g = self.geom[cap.slot]
        self.m.geom_contype[g], self.m.geom_conaffinity[g] = ((1, 7) if belt else (0, 2)) if on else (0, 0)

    def place(self, cap, pos, vel):
        m, d, k = self.m, self.d, cap.slot
        r, h = cap.diameter / 2, cap.height / 2
        g, gv, b = self.geom[k], self.vis[k], self.body[k]
        self._scale_mesh(k, r, h)
        m.geom_size[gv] = [r, h, 0]
        m.geom_rbound[gv] = np.hypot(r, h)
        m.geom_aabb[gv] = [0, 0, 0, r, r, h]
        m.geom_rgba[gv] = [*cap.rgb, 1.0]
        m.body_mass[b] = cap.mass
        m.body_inertia[b] = [cap.mass * (3 * r * r + cap.height ** 2) / 12] * 2 + [cap.mass * r * r / 2]
        q, v = self.qadr[k], self.vadr[k]
        d.qpos[q:q + 7] = [*pos, 1, 0, 0, 0]       # moving qpos also wakes a sleeping body
        d.qvel[v:v + 6] = [*vel, 0, 0, 0]
        self.caps[k] = cap

    def park(self, cap):
        k = cap.slot
        q, v = self.qadr[k], self.vadr[k]
        self.d.qpos[q:q + 7] = [*(PARK + [0.05 * k, 0, 0.006]), 1, 0, 0, 0]
        self.d.qvel[v:v + 6] = 0
        g = self.geom[k]
        self._scale_mesh(k, CAP_R0, CAP_H0 / 2)
        self.m.geom_contype[g], self.m.geom_conaffinity[g] = 1, 3      # parked caps rest on their shelf (static, 2)
        self.caps[k] = None

    def _scale_mesh(self, k, r, h):
        """Collision prism of slot k to radius r, half height h."""
        m, i, g = self.m, self.mesh[k], self.geom[k]
        a = m.mesh_vertadr[i]
        v = self.mesh_v0[k] * np.array([r / CAP_R0, r / CAP_R0, 2 * h / CAP_H0])
        m.mesh_vert[a:a + len(v)] = v
        m.geom_rbound[g] = math.hypot(r, h)
        m.geom_aabb[g] = [0, 0, 0, r, r, h]

    def free_slot(self):
        """A parked slot, else the slot of the oldest cap that is done (in a bin or the tote)."""
        for k, c in enumerate(self.caps):
            if c is None:
                return k
        done = [c for c in self.caps if c.state in ("bin", "overflow", "lost")]
        if not done:
            return None
        oldest = min(done, key=lambda c: c.t_done)
        self.park(oldest)
        return oldest.slot


class Spawner:
    """Rows of caps at the upstream end of the belt.

    Row pitch (belt travel between rows) = n_in_row x belt_speed / rate, at least cell.caps.row_pitch;
    random jitter on the pitch (keeping the mean) and a small stagger inside a row when the pitch allows.
    """

    def __init__(self, cfg, opts, colours_cfg, rng):
        c = cfg["cell"]
        self.c, self.o, self.rng = c, opts, rng
        self.lanes = [int(k) for k in opts["lanes"]]
        self.abreast = max(1, min(int(opts["max_abreast"]), len(self.lanes)))
        self.classes = list(opts["colours"])
        self.table = colours_cfg["colours"]
        self.off = colours_cfg["off_colours"]
        self.x_spawn = c["belt_x_range"][0] + c["caps"]["diameter"][1] / 2 + 0.005
        self.next_at = 0.0               # belt travel (m) at which the next row spawns
        self.n = 0
        self.min_gap = float(opts["min_gap"]) * 1e-3

    def pitch(self, n_row, belt_speed):
        mean = n_row * belt_speed * 60.0 / float(self.o["rate"])
        lo = max(self.c["caps"]["row_pitch"], self.c["caps"]["diameter"][1] + self.min_gap)
        if mean <= lo:
            return lo
        j = min(0.25, (mean - lo) / mean)
        return mean * (1 + self.rng.uniform(-j, j))

    def due(self, travel):
        return travel >= self.next_at

    def row(self, travel, t, belt_speed, jitter):
        """Caps of the next row (not yet placed): list of (Cap, position, velocity)."""
        n = self.abreast
        lanes = sorted(self.rng.choice(self.lanes, size=n, replace=False).tolist())
        p = self.pitch(n, belt_speed)
        self.next_at = travel + p
        stagger = min(0.005, max(0.0, (p - self.c["caps"]["row_pitch"]) / 2))
        out = []
        caps = self.c["caps"]
        for lane in lanes:
            off = self.rng.random() < float(self.o["off_colour_ratio"])
            if off:
                colour, cls, exp = str(self.rng.choice(self.off)), OFF_CLASS, 3
            else:
                k = int(self.rng.integers(len(self.classes)))
                colour, cls, exp = self.classes[k], k, k
            rgb = shade(self.table[colour], jitter, self.rng)
            dia = float(self.rng.uniform(*caps["diameter"]))
            h = float(self.rng.uniform(*caps["height"]))
            lo, hi = (float(v) * 1e-3 for v in self.o["cap_mass"])
            cap = Cap(id=self.n, slot=-1, colour=colour, cls=cls, expected_bin=exp, rgb=rgb, diameter=dia,
                      height=h, mass=float(self.rng.uniform(lo, hi)), lane=lane, t_spawn=t)
            self.n += 1
            x = self.x_spawn + self.rng.uniform(-stagger, stagger)
            pos = np.array([x, self.c["lanes_y"][lane], self.c["belt_z"] + h / 2 + 0.0002])
            out.append((cap, pos, np.array([belt_speed, 0.0, 0.0])))
        return out


def shade(rgb, jitter, rng):
    """Per-cap shade: hue, saturation and value jittered by up to `jitter` (fraction)."""
    h, s, v = colorsys.rgb_to_hsv(*rgb)
    h = (h + rng.uniform(-0.03, 0.03) * jitter * 10) % 1.0
    s = float(np.clip(s * (1 + rng.uniform(-jitter, jitter)), 0, 1))
    v = float(np.clip(v * (1 + rng.uniform(-jitter, jitter)), 0, 1))
    return colorsys.hsv_to_rgb(h, s, v)
