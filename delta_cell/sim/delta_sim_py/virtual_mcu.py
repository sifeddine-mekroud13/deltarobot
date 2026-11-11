"""The MCU of the cell, as the firmware will run it: delta_core.Mcu (core/include/delta_core/mcu.hpp)
configured from robot.yaml, plus the hardware around it that the firmware drives:

  - step timers: the firmware sets each axis's step frequency once per tick so the motor reaches the
    new microstep target by the next tick (Section 4.4). The timer keeps running between updates, so
    at a steady speed the steps stay evenly spaced across tick boundaries (a step every 3.7 ms at
    270 steps/s, not "1 step in some ticks, 0 in others").
"""
import numpy as np

import delta_core


def mcu_config(cfg, theta_zero, encoder_zero, shaper=True, microsteps=None, following_error_stop_deg=None):
    g, d, mo = cfg["geometry"], cfg["drive"], cfg["motion"]
    ms = d["microsteps"] if microsteps is None else microsteps
    f, zeta = mo.get("shaper_f_hz"), mo.get("shaper_zeta")
    if shaper and (f is None or zeta is None):
        raise ValueError("shaper on, but motion.shaper_f_hz / shaper_zeta are not set in robot.yaml "
                         "(run sim/tools/identify_mode.py --write)")
    fe = mo["following_error_stop_deg"] if following_error_stop_deg is None else following_error_stop_deg
    return delta_core.McuConfig(
        R=g["R"], r=g["r"], L1=g["L1"], L2=g["L2"], phi=list(np.deg2rad(g["phi_deg"])),
        theta_min=np.deg2rad(g["theta_min_deg"]), theta_max=np.deg2rad(g["theta_max_deg"]),
        theta_zero=list(theta_zero), steps_per_rad=d["steps_per_rev"] * ms * d["ratio"] / (2 * np.pi),
        following_error_stop=np.deg2rad(fe), encoder_counts=int(cfg["encoder"]["counts_per_rev"]),
        encoder_zero=list(encoder_zero), period_us=int(round(1e6 / mo["rate_hz"])),
        shaper_on=bool(shaper), shaper_f=f or 0.0, shaper_zeta=zeta or 0.0)


class StepTimers:
    """One step timer per axis, modelled as a phase accumulator: position (in microsteps, continuous)
    runs at the frequency set for this tick; a step pulse is issued each time it crosses a half
    step, so pulses are evenly spaced for a steady frequency."""

    def __init__(self, n0):
        self.pos = np.asarray(n0, dtype=float).copy()

    def tick(self, n_next, n_sub):
        """Microsteps issued at the middle of each of the n_sub physics steps of this tick.
        n_next = the MCU's fractional target for the end of the tick (TickOut.steps_frac)."""
        n_next = np.asarray(n_next, dtype=float)
        rate = (n_next - self.pos) / n_sub                     # microsteps per physics step
        frac = (np.arange(n_sub) + 0.5)[:, None]
        issued = np.round(self.pos + rate * frac).astype(np.int64)
        self.pos = n_next                                      # target reached at the end of the tick
        return issued


def step_positions(n_prev, n_next, n_sub):
    """Older model, kept for comparison: steps spread evenly inside each tick, no phase carried over."""
    n_prev, n_next = np.asarray(n_prev), np.asarray(n_next)
    frac = np.arange(1, n_sub + 1)[:, None] / n_sub
    return n_prev + np.trunc((n_next - n_prev) * frac).astype(np.int64)
