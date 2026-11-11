# Milestone 1 report: kinematic path (no physics)

Commit: see `git log` (Milestone 1 + "M1 follow-up"). Regenerate the numbers with
`python sim/tools/plan_cycle.py` (writes `summary.json` and `cycle.png` next to this file).

## What was run

One periodic pick-and-place cycle per case, sampled at 1 kHz through `delta_core`:
pick dwell tracking the cap at belt speed (40 ms), gate move with a 25 mm lift to the bin
(belt speed -> rest), place dwell (40 ms), gate move to the next cap on the same lane
(rest -> belt speed). 36 cases: 3 lanes x 4 bins x pick x in {-80, 0, +80} mm.
Inputs from `config/robot.yaml`: a_max 40 m/s², lift 25 mm, dwell 40 ms, belt 26.7 mm/s,
ratio 6, 200 steps x 16 microsteps (19,200 microsteps per joint revolution).

## Results at 40 m/s² (nominal)

| Quantity | All 36 cycles | Worst case: lane 0, x = +80, bin 0 |
|---|---|---|
| Cycle time | mean 436 ms, longest 504 ms | 504 ms |
| Moves | mean 151 mm in 178 ms | transfer 233 mm in 213 ms, return 232 mm in 211 ms |
| Peak Cartesian acceleration | 39.99 m/s² | |
| Peak motor speed | 801 rpm | 801 rpm |
| Peak step rate (1/16) | 42.7 kHz | 42.7 kHz |
| Joint range used | 2.7 to 72.5 deg | 5.8 to 72.5 deg |
| Closest to a hard stop | 7.5 deg (to +80) | 7.5 deg |
| Max Jacobian condition number | 1.57 | 1.54 |
| IK/FK round trip, every sample | 2.7e-16 m (limit 1e-6) | |

At 50 m/s² the mean cycle is 398 ms (8.5 % shorter), peak 897 rpm, 47.9 kHz. 40 m/s² stays nominal.

## Differences with the Technical Sheet (for the sheet update)

| Item | Tech Sheet | Computed here | Section | Comment |
|---|---|---|---|---|
| Peak motor speed at 40 m/s² | 748 rpm | 801 rpm | 7.5 | The sheet sizes on 150 mm benchmark moves. The layout's longest move (233 mm: lane 0 at x = +80 to bin 0, 3 of 36 cycles exceed 748 rpm) is faster. Pull-out there is 0.236 Nm instead of 0.273 Nm (-14 %); Milestone 2 checks the torque margin on this move. |
| Peak step rate | 40 kHz | 42.7 kHz | 4.4, 7.5 | Same cause. |
| Joint angles used | 6 to 72 deg | 2.7 to 72.5 deg (3.7 deg with picks at x = 0 only) | 3.4, 18.6 | The sheet's pose table does not include picks at the pick-window ends and the transfer paths. Still 27.7 deg above the -25 deg stop. |
| Pull-out current knee | full current "0 to about 450 rpm" | full 2.12 A up to 552 rpm | 7.2 | Same formula and datasheet values; the sheet's figure is conservative. |
| Pull-out at 748 rpm | 1.33 A, 0.28 Nm | 1.31 A, 0.273 Nm | 7.2 | Rounding. |
| Pull-out at 836 rpm | 0.91 A, 0.19 Nm | 1.02 A, 0.213 Nm | 7.2 | Does not match the formula the sheet states (the other rows do). |
| Pull-out at 600 and 1,000 rpm | 1.88 A / 0.39 Nm, 0.50 A / 0.11 Nm | 1.89 A / 0.393 Nm, 0.51 A / 0.105 Nm | 7.2 | Match. |
| Average cycle | 431 ms | 436 ms | 4.3 | Includes picks at the window ends; the sheet's average is over its pose table. |
| Average move | 147 mm in 176 ms | 151 mm in 178 ms | 4.1 | Same cause. |
| Condition number at pick/place poses | 1.09 to 1.57 | max 1.57 | 3.4 | Match. |

Pull-out values: `analysis/stepper_budget.py` formula, V² = (IR + Ke ω)² + (I p ω L)², with robot.yaml
drive.motor (0.59 Nm, 2.0 A rated, 1.6 Ω, 3.0 mH, 50 pole pairs, 1.5 A RMS, 24 V).

## Core change made in this milestone

`GateMove` (core/include/delta_core/trajectory.hpp) has a second tracking form: the added belt
velocity blends from v_start to v_end along s(τ). The original constant form is unchanged
(blend(v, v) is identical to it). `GateMove::plan()` aims a move at its target including the tracking
offset and picks the shortest duration whose peak acceleration (gate + blend) is within a_max.

Checks:
- The unmodified test file from `delta_cell_code.zip`, including the Python golden values, builds and
  passes against the new headers (`ctest`: `test_core_original`); `golden.hpp` is unchanged.
- New tests (`test_core`): position, velocity and acceleration continuous at every join of a chained
  cycle (1e-12 m, 1e-12 m/s, 1e-9 m/s²) at 20, 40 and 60 m/s²; v = dp/dt and a = dv/dt inside the
  move including next to the ends; peak acceleration within a_max on a 20,001-point grid and at least
  99.5 % of it; the end point is the target; float evaluation of the whole cycle within 10 µm of double.
- `float_build`: all headers instantiated with float compile with -Wdouble-promotion -Wfloat-conversion -Werror.
- Side finding: the original `duration_for_accel` checks 801 samples and underestimates the peak by
  about 0.01 %; `plan()` without tracking is therefore up to 0.02 % longer than it. Negligible, noted.
