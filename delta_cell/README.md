# delta_cell

Simulation and ROS 2 software for the M2 delta cell: a mini delta robot picks bottle caps off a
conveyor and sorts them into bins by colour. The sim (MuJoCo) behaves like the real MCU so the
same nodes run on hardware unchanged.

```bash
./setup.sh        # one-time install and build (idempotent)
./run_tests.sh    # every test of every milestone, pass/fail summary
./run_demo.sh     # start the cell (see RUNNING_guide.md for options)
```

Machine: Ubuntu 24.04, ROS 2 Jazzy, Python 3.12. `scripts/env.sh` (sourced by the three scripts)
starts from a clean ROS environment: it drops other distros and overlays the shell may have sourced
(this machine's `.bashrc` adds Humble and `~/ros2_jazzy_ws`), then sources Jazzy, the repo venv
`.venv` (with system site-packages, so `rclpy` and `cv2` stay visible) and `ros2_ws/install`.

## Layout

| Path | Content | Source |
|---|---|---|
| `config/robot.yaml` | Single source of truth: geometry, masses, drive, motion, cell | `deltarobot_design/delta_cell_cad_v2/config` |
| `core/` | `delta_core`, header-only C++: IK, FK, Jacobian, gate move, ZV shaper; tests; pybind11 module | `delta_cell_code.zip` |
| `analysis/` | Python sizing package (kinematics, dynamics, stepper budget) | `delta_cell_code.zip` |
| `sim/models/` | `delta_cell.xml` + meshes + `bodies.json`, generated from the CAD | `deltarobot_design/.../cad/out/mujoco` |
| `sim/tools/` | Scripts: `validate_mujoco.py`, `plan_cycle.py`, the milestone reports | |
| `sim/delta_sim_py/` | Pure-Python sim library, no ROS (Milestones 2 and 3) | |
| `sim/tests/` | pytest suites for the sim | |
| `ros2_ws/src/` | ROS 2 packages (Milestone 4) | |
| `results/` | Tool outputs and test logs (not in git), except `results/mN/REPORT.md`, the milestone reports | |
| `RUNNING_guide.md` | Spec for the three scripts, their options and run outputs | `~/Documents/deltarobot/RUNNING_guide.md` (vacuum_delay_ms default 60 -> 30, Tech Sheet 11.3) |

The files copied from `deltarobot_design/` are never edited there. `sim/tools/validate_mujoco.py`
differs from the original only in its paths (`--xml`, `--out`).

## Milestone 0: setup and checks

```bash
./run_tests.sh -k m0
```

| Suite | What it checks | Result |
|---|---|---|
| `m0_core_ctest` | `core/tests/test_core.cpp`: IK and Jacobian vs the Python golden values (1e-9), FK(IK(x)) = x, `ik_rates` vs finite differences, gate move vs Python, tracking velocity, ZV cancels its mode, float build within 0.01 deg | all pass |
| `m0_analysis` | `analysis/test_kinematics.py`, `test_dynamics.py` (power balance within 0.2%, static symmetry, lumped model limit) | 7 passed |
| `m0_setup` | C++ core vs `analysis/kinematics.py` on 500 random points (IK equal to 1e-12, FK round trip < 1e-9 m); MJCF vs `robot.yaml` (arm positions, joint ranges, TCP offset, gear, timestep); `validate_mujoco.py` prints PASS | 3 passed |

`python sim/tools/validate_mujoco.py` writes `results/m0/validation.json`. What its numbers mean:

| Number | Value | Meaning |
|---|---|---|
| closure residual at reference | 0.000 mm | the six rod-to-platform ball constraints close exactly at (0, 0, -240) mm |
| hold drift | 0.11 mm | platform drift in 0.4 s under gravity with a PD hold on the three arms (limit 0.5) |
| moves, error vs FK of measured angles | 0.001 to 0.031 mm | after four moves, the MuJoCo platform sits where the kinematics put it for the measured arm angles (limit 0.05): hinge axes, ball centres and rod lengths in the MJCF agree with `robot.yaml` |
| platform tilt | under 0.07 deg | the parallelograms keep the platform level |

To look at the model: `./run_demo.sh` (until Milestone 3 it opens `delta_cell.xml` in the MuJoCo
viewer), or `python -m mujoco.viewer --mjcf sim/models/delta_cell.xml` after `source scripts/env.sh`.

## Milestone 1: kinematic path (no physics)

```bash
python sim/tools/plan_cycle.py                 # all 3 lanes x 4 bins x pick x in {-80, 0, +80} mm -> results/m1/
python sim/tools/plan_cycle.py --lane 1 --bin 2 --pick_x 0 --a_max 50
./run_tests.sh -k m1
```

One cycle, as the robot runs it on the belt, sampled at the MCU rate (1 kHz) through `delta_core`:
pick dwell tracking the cap at belt speed (40 ms), gate move with the 25 mm lift to the bin
(belt speed -> rest), place dwell (40 ms), gate move back to the next cap's intercept on the same lane
(rest -> belt speed). The cycle ends in the state it started, so cycles chain without a step.
`GateMove` gained a start/end velocity blend in `core/` for this (before, the belt speed was added
over the whole move, which gives a 26.7 mm/s velocity step when leaving or reaching a bin), and
`GateMove::plan()`, which aims a move at its target and sizes it so the whole move stays within `a_max`.

`results/m1/summary.json` has every cycle and the worst case of each quantity; `cycle.png` plots the
longest cycle (lane 0, pick at x = +80, bin 0): platform position, arm angles, speeds, accelerations,
motor step rate, top view.

| Quantity, over the 36 cycles at 40 m/s² | Value | Meaning |
|---|---|---|
| cycle time | mean 436 ms, longest 504 ms | 2 x (move + dwell); Tech Sheet 4.3 gives 431 ms on average. 436 ms = 138 picks/min ceiling vs 60 needed |
| mean move | 151 mm in 178 ms | Tech Sheet 4.1: 147 mm average in 176 ms |
| peak Cartesian acceleration | 39.99 m/s² | the whole move, belt-speed blend included, is sized to 40 |
| peak motor speed, step rate | 801 rpm, 42.7 kHz | longest move (233 mm). The step rate is what the MCU timers must produce |
| joint range used | 2.7 to 72.5 deg | hard stops at -25 and +80 deg |
| closest to a hard stop | 7.5 deg | to +80 deg, arm 2, lane 0 at x = +80 into bin 0 |
| max Jacobian condition number | 1.57 | 1 = isotropic; Tech Sheet 3.4 gives 1.09 to 1.57 |
| IK/FK round trip, every sample | 2.7e-16 m | test limit 1e-6 m |

At the 50 m/s² stretch: mean cycle 398 ms, peak 897 rpm and 47.9 kHz.

Tests (`sim/tests/test_m1_plan_cycle.py`): IK/FK round trip under 1e-6 m on every sample of all 36 cycles;
joints inside the stops and acceleration within `a_max`; position, velocity and acceleration
continuous at every segment boundary and the cycle periodic; cup at belt speed during the pick dwell
and on the cap at the end of the return; over the bin and still at the place; 19,200 microsteps per
joint revolution; mean cycle and move time and condition number against the Tech Sheet.
`ctest` in `build/core` runs three targets: `test_core` (original tests plus the blend: continuity at
every join, derivatives, peak within `a_max` on a dense grid, target reached, float within 10 µm of
double), `test_core_original` (the unmodified test file from the zip, with the Python golden values)
and `float_build` (all headers with `T = float`, `-Wdouble-promotion -Wfloat-conversion -Werror`).
Differences with the Tech Sheet: `results/m1/REPORT.md`.

## Milestone 2: MuJoCo with stepper motors, belts and the virtual MCU

```bash
python sim/tools/identify_mode.py [--write]   # platform mode for the ZV shaper -> results/m2/mode.json (--write: robot.yaml)
python sim/tools/validate_dynamics.py         # delta_core inverse dynamics vs MuJoCo -> results/m2/dynamics_check.json
python sim/tools/report_m2.py [--quick]       # 50 cycles, worst case, sweeps -> results/m2/REPORT.md (about 5 min)
python sim/tools/view_m2.py [--a_max 60 --speed 0.25 --follow --shaper]   # watch it in the viewer, real time
./run_tests.sh -k m2
```

What runs, per 1 ms MCU tick (`sim/delta_sim_py/sim.py`), deterministically on the simulated MCU clock:

1. **Encoders** (`sensors.py`): arm hinge angles quantised to the AS5600's 12 bits, with noise (`robot.yaml encoder`).
2. **MCU** (`core/include/delta_core/mcu.hpp`, the header the firmware compiles; wrapper `virtual_mcu.py`):
   following-error check (stop above 0.6 deg), queued moves with MCU start times (8 deep, rejected if
   discontinuous, overlapping, late, unreachable or beyond the stops), optional ZV-shaped path, IK, microstep
   targets for the next tick. The step timers are set from the fractional target so pulses stay evenly spaced.
3. **Five physics steps** (5 kHz): step timers -> TMC2209 MicroPlyer (1/16 -> 1/256) -> stepper torque
   `T_po(w) sin(p (theta_cmd - theta_rotor))` with the pull-out curve of `analysis/stepper_budget.py` (values from
   `robot.yaml`) -> MuJoCo. A load angle past one full step loses steps (4 at a time), logged.

The model (`model.py`, on the loaded MJCF only): each arm's GT2 belt is a series spring of 2335 Nm/rad at the arm
(`k = 2 EA r^2 / span`, `robot.yaml drive.belt`) between a rotor hinge, which carries the rotor + 20T pulley
inertia (the MJCF armature, moved, not doubled) and the motor, and the arm hinge, which carries the encoder.
The frame is rigid (base fixed). `stepper_model=ideal` is a 5x stiffer linear motor for comparison.

**Move sizing** (`core/include/delta_core/dynamics.hpp`): rigid-body inverse dynamics by virtual work with the
CAD bodies (`sim/delta_sim_py/dynamics.py` builds the mass model from the MJCF), matching MuJoCo within 3 % RMS
(`validate_dynamics.py`). `size_move()` lowers each move's acceleration until the motor torque stays within
`drive.pullout_margin` (50 %) of the pull-out torque at every instant; transfers carry the 20 g design payload.

What the report numbers mean (full tables in `results/m2/REPORT.md`):

| Number | Meaning |
|---|---|
| peak use of pull-out torque | motor torque / pull-out at that speed, max over every instant. Planner (rigid model): <= 50 % by construction. Sim: includes the ringing of the stepper + belt mode |
| cup distance from the path | where the cup goes vs the planned path's shape |
| servo error | platform vs the command the MCU sent: how well the steppers follow |
| cup vs cap at contact | xy error at the first instant of the pick dwell (capture tolerance +-4.5 mm) |
| ringing, settling | oscillation around the cup's final position in each 40 ms dwell; settling to 0.2 mm (Tech Sheet 10) and 0.1 mm |
| missed full steps | every slip counted, in either direction |

Main results (a_max 40 m/s², sized, shaper off): no missed steps; layout cycles 436 ms mean (138 picks/min),
519 ms worst (116/min, 3 of 36 cycles slowed); peak use in the sim 57 to 59 % (67 % unsized), the gap to the
planner's 50 % being the ringing of the stepper + belt mode (55 to 76 Hz); ringing after moves under 0.2 mm, so
every dwell is settled at once in the 0.2 mm band. At 60 m/s² sized moves complete with no step loss; unsized,
motor 2 loses steps on the first long move and the MCU stops on the following error.

Parameters added to `robot.yaml` in this milestone, each with its source in a comment: `drive.microplyer`,
`drive.belt.*`, `drive.motor.viscous_damping` (estimate), `encoder.*`, `motion.shaper_f_hz` / `shaper_zeta`
(identified on the stepper + belt model; the shaper itself is off by default).

Tests: `sim/tests/test_m2_stepper_mcu.py` (pull-out equals the stepper_budget formula; holding stiffness and
pull-out angle; a slip is 4 full steps and every slip counts; even pulse spacing; MicroPlyer within one step and
at 1/256; 12-bit encoder; 5 kHz / 1 kHz; armature not doubled; belt stiffness and static stretch; dynamics vs
MuJoCo within 5 % RMS; sizing keeps every layout move within the margin; shaper from robot.yaml and off by
default; hold under gravity; determinism; worst-case cycles at 40 m/s² with no missed steps; sizing prevents the
step loss at 60; following-error stop when unsized at 60; mode fit on a known signal), `core/tests/test_mcu.cpp`
and `core/tests/test_dynamics.cpp` (symmetric hold, power balance within 0.2 %, size_move within the margin).

## Milestone 3: the task (belt, caps, camera, suction, perception, planner)

```bash
./run_demo.sh                                      # the cell with both windows (no ROS until Milestone 4)
./run_demo.sh perception=truth speed=0.5 follow_cam
./run_demo.sh headless speed=max caps=200 scenario=faults
./run_demo.sh --help                               # every option, default and unit (spec: RUNNING_guide.md)
python sim/tools/report_m3.py                      # 100 caps with truth, then classic -> results/m3/REPORT.md
./run_tests.sh -k m3
```

Each run writes `runs/<date>_<time>_<scenario>_seed<N>/`: `config_resolved.yaml` (rerun it with
`from=`), `log.txt`, `picks.csv` (one line per cap) and `summary.json`. Rosbags come with Milestone 4.

What runs, per 1 ms MCU tick (`sim/delta_sim_py/task.py`, `cell.py`):

1. **MCU cell I/O** (`core/include/delta_core/cell_io.hpp`, firmware code): conveyor step counter at the belt
   speed; the beam at `cell.beam_x` arms the camera, which then fires every 40 mm of belt until the belt has been
   clear for 200 mm (frame id, conveyor count and MCU time latched); timed valve commands; vacuum flags (grip
   confirmed, grip failed, released, dropped) from the XGZP6847-type sensor.
2. **Cell** (`cell_model.py` adds to the copied MJCF at load time): belt tiles following the conveyor count,
   caps from a pool (diameter 28-38 mm, height 10-16, mass 2-6 g, colours from `config/colours.yaml`), bins,
   chute and tote placed from the CAD meshes, the overhead OV9782 camera (1280 x 800, 190 mm across the belt) lit
   by its LED bars, the CAD sample caps removed from the meshes.
3. **Perception** (`ros2_ws/src/delta_perception_sim`, ROS-free library): `truth` reads the caps' poses at each
   trigger; `classic` is the OpenCV pipeline of AI sheet 3 (undistort, Lab segmentation, top-face circle,
   homography at the cap-top plane, Gaussian colour classes fitted on labelled frames). Both merge frames and
   apply the bin rule the same way and publish exactly the AI sheet's `CapObservation` / `CapDecision`.
4. **Planner** (`core/include/delta_core/planner.hpp`, the code the C++ motion node will run): decision + conveyor
   count -> robot frame, most downstream cap first, intercept with belt tracking, sized moves, transfer only after
   the MCU confirms the grip (one retry), PickEvents.
5. **Scoring** (`scoring.py`, ground truth only): per cap the decision, its position error and latency, the pick,
   and where the cap ended.

The camera window shows the live overhead view with the published observations, a top view of the robot side
with every decided cap at its predicted position, the cup and a line to the cap it is going for, and the
counters. Numbers and the simulation choices: `results/m3/REPORT.md`.

Changes after the Milestone 3 review:

- Drive current 1.4 A RMS (TMC2209 StepStick without active cooling); the M2 torque check and the M3 runs were
  re-run at 1.4 A.
- Classic perception on a half-resolution Lab image with OpenCV calls only: 13.7 ms mean per frame (was 66 to 92).
  A cap cut by the image border no longer counts as fully visible (it closed its track 1.5 s late);
  `test_every_decision_on_time` fails if any decision is later than 200 ms or published after x = -110 mm.
  Latencies are on the sim clock (classic's measured CPU time is added to it); from Milestone 4 every timing is
  sim time.
- Caps collide as 16-sided convex prisms, and only with each other on the belt and in the cup (static shapes only
  over the chute, the tote and the bins); the launch guard stays.
- Conveyor counted in integer microsteps, mm per step derived from the exact ratio (40 mm = 4074 steps).
- Belt mid-grey (L* about 50, `cell.belt_rgb`), drawn as a fine plane so the LED lighting renders it at L* 44 to 49
  in the camera image; classic segments only inside the belt and scales its belt model to each frame's light.
- Planner: no intercept upstream of the pick window, also right after a failed grip (that pick passed an arm's
  hard stop, the MCU rejected it and the robot froze); each part of the cell draws from its own random stream.
- ROS 2 interfaces in `ros2_ws/src/delta_interfaces` (headers, units, named codes, fault severity, SetMode HOME /
  RESET_FAULT, MCU clock offset).

Tests: `core/tests/test_cell_io.cpp` (conveyor rate, trigger spacing and disarm, valve timing, vacuum flags),
`sim/tests/test_m3_cell.py` (caps ride at the conveyor speed, triggers every 40 mm, camera projection vs the
calibration homography and the 190 mm view, grip at vacuum_delay_ms and release within release_ms, grip_fail,
options layers / errors / from= replay, one truth decision per cap, an end-to-end run sorting every cap and
deterministic), and the 100-cap acceptance (`report_m3.py --check`).

## Milestone 4: ROS 2

```bash
./run_demo.sh                                      # ros2 launch delta_bringup sim.launch.py: viewer + camera window
./run_demo.sh headless speed=max caps=100 perception=truth
./run_demo.sh --no-ros perception=truth            # the same cell without ROS (python -m delta_sim_py.demo)
source scripts/env.sh && ros2 launch delta_bringup sim.launch.py perception:=classic speed:=0.5
python sim/tools/report_m4.py [--perception classic] [--record]   # ROS vs no-ROS, CPU per node -> results/m4/
./run_tests.sh -k m4
```

Every run option is also a launch argument (`key:=value`, or all at once with `options:="key=value ..."`); an
unknown option or argument stops the launch. The run folder gets, besides the no-ROS files, `motion_params.yaml`
(the motion node's parameters), `camera.yaml` (camera calibration) and `bag/` (MCAP, `record=on`).

| Package | Node | Language | Job |
|---|---|---|---|
| `delta_interfaces` | | msg/srv | the messages and services (approved, version 1) |
| `delta_sim` | `sim` | Python | MuJoCo cell + MCU emulator on the mcu_bridge topics, publishes `/clock`; scores the run |
| `delta_sim` | `camera_window` | Python | the camera window, drawn only from topics |
| `delta_perception_sim` | `perception` | Python | `perception:=truth` / `classic` (the ROS-free library of Milestone 3) |
| `delta_perception` | `perception` | Python | `perception:=model`: placeholder for the AI team (publishes nothing) |
| `delta_motion` | `motion` | C++ | `core/include/delta_core/planner.hpp` on the topics: decisions -> moves, valve, PickEvents |
| `delta_bringup` | | launch | `sim.launch.py`: sim, perception, motion, recorder, camera window |

Topics and QoS follow the structure doc (section 3). Sim-only topics: `/clock`, `/sim/camera/image` (the camera
cable: one frame per trigger, stamp = trigger time), `/sim/ground_truth` (scoring, truth mode, counters),
`/sim/camera/live` and `/sim/counters` (window), `/sim/sync/*` (lockstep), and `/motion/target` (debug: the cap
the robot is going for).

Every node except the sim runs with `use_sim_time`. The sim steps in lockstep with the nodes: it waits for the
motion node to answer each McuState and for perception to finish each frame, so a run gives the same result
however fast each process is. Numbers, CPU per node and the remaining differences with the no-ROS run:
`results/m4/REPORT.md`.

Stopping: a run ends by itself (`duration` or `caps`), or with Ctrl+C or by closing the MuJoCo window; either way
the sim writes `picks.csv` and `summary.json` and the bag is closed. Closing only the camera window hides it.

Known limits:

- `SetMode HOME` answers "not available in the sim": homing is the MCU's routine with the encoders.
- `perception=model` is a placeholder (publishes nothing) until the AI team's model is delivered.
- If the MCU rejects a move, the planner does not resynchronise yet (it is told through `/cell/faults`, code
  `MOVE_REJECTED`). The planner no longer sends the moves that were rejected (a pick upstream of the window);
  `test_failed_grips_never_stop_the_robot` checks that no move is rejected with failed grips injected.
- The sim runs at about 0.4 to 0.6 x real time on this laptop (`speed=1` is then as fast as it can); results do
  not depend on the speed. `sudo cpupower frequency-set -g performance` helps (the default governor is powersave).
