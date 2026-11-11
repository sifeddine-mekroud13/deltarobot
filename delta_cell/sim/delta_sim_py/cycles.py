"""Fixed pick-and-place sequences for the robot-only tests (Milestone 2): no belt objects yet, the
"cap" is a point moving at belt speed on a lane. Every move is planned by delta_core.GateMove.plan
and sent to the MCU as a MoveCommand with its start time, back to back, like the motion node will.

Sequence: home (rest) -> approach the first cap -> for each cap: pick dwell (tracking the cap),
transfer to its bin, place dwell, approach the next cap (or stop at the last bin).
"""
from dataclasses import dataclass

import numpy as np

import delta_core

KINDS = ("approach", "pick", "transfer", "place")


@dataclass
class Segment:
    kind: str           # approach | pick | transfer | place
    cycle: int          # index of the cap
    cmd: object         # delta_core.MoveCommand
    move: object        # delta_core.GateMove
    a_used: float = 0.0  # acceleration the move was planned with (m/s^2)

    @property
    def t0(self):
        return self.cmd.t_start_us * 1e-6

    @property
    def t1(self):
        return self.cmd.t_end_us() * 1e-6


def plan_sequence(robot, home, caps, t_start_us, a_max=None, lift=None, dwell=None, belt_speed=None, sizer=None):
    """caps: list of (lane, pick_x, bin). pick_x = cap centre x when the cup reaches it.
    sizer (dynamics.Sizer): lower each move's acceleration to keep the motors within the pull-out margin;
    None = every move at a_max."""
    c, mo = robot.cfg["cell"], robot.cfg["motion"]
    a_max = mo["a_max"] if a_max is None else a_max
    lift = mo["lift"] if lift is None else lift
    dwell = mo["dwell"] if dwell is None else dwell
    vb = [c["belt_speed"] if belt_speed is None else belt_speed, 0.0, 0.0]
    zero = [0.0, 0.0, 0.0]
    segs, t, p, v = [], t_start_us, list(home), zero

    def gate(p0, target, v0, v1, carrying):
        if sizer is None:
            return delta_core.GateMove.plan(p0, target, lift, a_max, v_start=v0, v_end=v1), a_max
        return sizer.plan(p0, target, lift, a_max, v0, v1, carrying)

    def add(kind, k, g, a_used=0.0):
        nonlocal t, p, v
        cmd = delta_core.MoveCommand(len(segs) + 1, t, g)
        segs.append(Segment(kind, k, cmd, g, a_used))
        t = cmd.t_end_us()
        p, v = list(g.eval(g.duration())[0]), g.v_end

    for k, (lane, x, b) in enumerate(caps):
        pick = list(robot.pick_point(x, lane))
        add("approach", k, *gate(p, pick, v, vb, carrying=False))
        add("pick", k, delta_core.GateMove(pick, pick, 0.0, dwell, vb))
        add("transfer", k, *gate(p, list(robot.bin_point(b)), vb, zero, carrying=True))
        add("place", k, delta_core.GateMove(p, p, 0.0, dwell))
    return segs


def random_caps(robot, n, rng, first=None):
    """n caps on random lanes, bins and pick positions in the window; `first` forces cap 0."""
    c = robot.cfg["cell"]
    caps = [(int(rng.integers(len(c["lanes_y"]))), float(rng.uniform(*c["pick_window_x"])),
             int(rng.integers(len(c["bins_x"])))) for _ in range(n)]
    if first is not None:
        caps[0] = first
    return caps


class Feeder:
    """Streams the planned commands into the MCU queue as space frees up (the PC side)."""

    stop_on_fault = True

    def __init__(self, segments):
        self.segs = segments
        self.next = 0
        self.rejects = []

    def __call__(self, sim):
        while self.next < len(self.segs):
            r = sim.push(self.segs[self.next].cmd)
            if r == delta_core.Reject.QueueFull:
                return
            if r != delta_core.Reject.Ok:
                self.rejects.append((self.next, str(r)))
                raise RuntimeError(f"MCU rejected move {self.next} ({self.segs[self.next].kind}): {r}")
            self.next += 1


def planned(segments, t, home):
    """Unshaped planned platform point at times t (array, s): what the cup should follow."""
    out = np.tile(np.asarray(home, float), (len(t), 1))
    starts = np.array([s.t0 for s in segments])
    for k, tk in enumerate(t):
        i = int(np.searchsorted(starts, tk, side="right")) - 1
        if i < 0:
            continue
        s = segments[i]
        out[k] = s.move.eval(min(tk - s.t0, s.move.duration()))[0]
    return out
