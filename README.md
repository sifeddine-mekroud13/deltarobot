# Delta cell: a delta robot that sorts bottle caps by colour

A small, fast delta robot picks bottle caps off a moving conveyor and drops each one into the bin of its
colour (red, blue, white; anything else goes to a fourth bin). A camera above the belt sees the caps, a PC
running ROS 2 decides where each cap goes and plans the robot's moves, and an STM32 BlackPill
microcontroller drives the three stepper motors and the vacuum cup in real time.

This is the M2 MMVAI team project at Université Paris-Saclay, in the IBISC laboratory.

**Status:** the whole system runs in simulation (MuJoCo physics, the real controller code, ROS 2 nodes) and
sorts 100 caps out of 100 with perfect perception, 99 out of 100 with our OpenCV stand-in. The CAD, the wiring
schematic and the sizing are done; the hardware is not built yet; the AI team's vision model is the next piece.

To run it: [GETTING_STARTED.md](GETTING_STARTED.md). To understand how and why it was designed (the
models, the control, every decision): [DESIGN.md](DESIGN.md).

[![The delta cell sorting caps in simulation](media/delta_cell_demo.gif)](media/delta_cell_demo.mp4)

Left: the MuJoCo simulation of the cell (the aluminium frame drawn see-through). Right: the camera view with
what perception detected, and a top view with every decided cap, the cup and its next target. Click for the
30-second video ([media/delta_cell_demo.mp4](media/delta_cell_demo.mp4)).

---

## How it works, the big picture

```mermaid
flowchart LR
    subgraph CELL["The cell (hardware)"]
        CAM["Camera OV9782<br/>(above the belt)"]
        BEAM["Light beam sensor<br/>(caps arriving)"]
        ESTOP["E-stop button<br/>+ relay latch K1"]
        ENC["3 x AS5600 encoders<br/>(arm angles)"]
        VAC["Vacuum sensor XGZP6847A"]
        DRV["4 x TMC2209 drivers"]
        MOT["3 arm steppers +<br/>1 conveyor stepper"]
        VALVE["Valve + vacuum pump"]
    end

    subgraph PC["PC (Ubuntu 24.04, ROS 2 Jazzy)"]
        PER["perception node<br/>images to caps and bins"]
        MOTION["motion node<br/>pick order, moves"]
        BRIDGE["mcu_bridge node<br/>(sim node in simulation)"]
        REC["recorder<br/>(ros2 bag, MCAP)"]
    end

    MCU["BlackPill STM32F411<br/>firmware loop, 1 kHz"]

    CAM -- "USB images" --> PER
    PER -- "CapDecision" --> MOTION
    MOTION -- "MoveCommand, IoCommand" --> BRIDGE
    BRIDGE -- "McuState, TriggerEvent" --> MOTION
    BRIDGE -- "TriggerEvent" --> PER
    BRIDGE <-- "USB serial" --> MCU
    MCU -- "step pulses" --> DRV --> MOT
    ENC -- "I2C angles" --> MCU
    VAC -- "analog" --> MCU
    BEAM -- "trigger input" --> MCU
    MCU -- "camera trigger" --> CAM
    MCU -- "on/off" --> VALVE
    ESTOP -- "cuts motor power" --> DRV
    ESTOP -- "status" --> MCU
    PER -. "all topics" .-> REC
    MOTION -. "all topics" .-> REC
```

**ROS 2 nodes** (each one its own process):

- **perception** (`delta_perception`, AI team; `delta_perception_sim` for our truth and OpenCV stand-ins): turns camera frames into cap positions and colours, and publishes exactly one decision (which bin) per cap.
- **motion** (`delta_motion`, C++): turns each decision into a pick: predicts where the cap is on the belt, chooses the order, plans the moves and the valve timing, sends them to the MCU.
- **mcu_bridge** (`delta_mcu_bridge`, planned, not written yet): carries the topics to and from the BlackPill over USB and converts the MCU clock to PC time.
- **sim** (`delta_sim`): replaces mcu_bridge and the whole physical cell in simulation (MuJoCo robot, conveyor, caps, camera, vacuum, the MCU firmware). It publishes the same topics as mcu_bridge.
- **camera_window** (`delta_sim`, simulation only): the window showing the camera view with the detections and counters.
- **recorder** (`ros2 bag`, started by the launch file): records every topic of a run to one MCAP file.

**Topics and services:**

| Name | Type | Published by | Read by | Rate |
|---|---|---|---|---|
| `/mcu/state` | `McuState` | sim (mcu_bridge) | motion, camera_window, recorder | 500 Hz |
| `/mcu/trigger` | `TriggerEvent` | sim (mcu_bridge) | perception, recorder | one per camera frame, under 2 Hz |
| `/mcu/command` | `MoveCommand` | motion | sim (mcu_bridge) | one per move |
| `/mcu/io` | `IoCommand` | motion | sim (mcu_bridge) | on change (valve) |
| `/perception/observations` | `CapObservationArray` | perception | camera_window, recorder | one per frame |
| `/perception/decisions` | `CapDecision` | perception | motion, sim (scoring), camera_window, recorder | one per cap |
| `/perception/preview` | `sensor_msgs/CompressedImage` | perception | recorder, Foxglove | one per frame |
| `/cell/events` | `PickEvent` | motion | sim (scoring), recorder | one per pick |
| `/cell/faults` | `Fault` | any node | recorder | on event |
| `/motion/target` | `std_msgs/UInt32` | motion | camera_window | on change (debug) |
| `/clock` | `rosgraph_msgs/Clock` | sim | every node (sim time) | 500 Hz, simulation only |
| `/sim/camera/image` | `sensor_msgs/Image` | sim | perception | one per frame, simulation only |
| `/sim/ground_truth` | `GroundTruth` | sim | perception (truth mode only), recorder | one per frame, simulation only |
| `/sim/camera/live` | `sensor_msgs/Image` | sim | camera_window | 5 Hz sim time, simulation only |
| `/sim/counters` | `std_msgs/String` | sim | camera_window | 2 Hz, simulation only |
| `/sim/sync/motion`, `/sim/sync/perception` | `std_msgs/UInt64MultiArray` | motion, perception | sim | lockstep handshake, simulation only |
| `/motion/set_mode` (service) | `SetMode` | motion | operator | run, pause, stop, home, reset fault |
| `/mcu/set_conveyor` (service) | `SetConveyor` | sim (mcu_bridge) | operator | belt speed |

Message definitions: `delta_cell/ros2_ws/src/delta_interfaces/`. The topics follow
`docs/Delta_Cell_ROS2_Structure.pdf`.

---

## Where everything runs on the real hardware

| Part of the system | Runs on | What it does | In the simulation it is replaced by |
|---|---|---|---|
| Perception | PC (ROS 2 node) | Turns camera images into cap positions and colours, one decision per cap | The same node; images come from the simulated camera |
| Motion planning | PC (ROS 2 node, C++) | Chooses the pick order and plans every move and valve switch | The same node, unchanged |
| mcu_bridge | PC (ROS 2 node) | Passes messages between ROS 2 and the BlackPill over USB | The sim node |
| Recorder | PC (`ros2 bag`) | Saves every message of a run to one file | The same recorder |
| Firmware loop (`core/mcu.hpp`) | BlackPill | Every millisecond: checks the arms follow, turns the planned path into motor positions, stops on error | The same code, compiled for the PC, inside the sim node |
| Step pulses | BlackPill timers | Sends the step pulses that turn the motors | A model of the timers and of the stepper motors |
| Encoders | 3 x AS5600 on the arm shafts, read by the BlackPill | Measure each arm's angle | Simulated 12-bit readings with noise |
| Vacuum and valve control (`core/cell_io.hpp`) | BlackPill | Opens and closes the valve on time, says if a cap is gripped, lost or released | The same code; the vacuum itself is a simple physical model |
| Beam trigger | Light beam sensor wired to the BlackPill | Arms the camera when a cap arrives, then fires one frame every 40 mm of belt | The same code; the beam is a geometric check in the sim |
| E-stop latch | Relay K1 on the 24 V motor supply (hardware only) | Cuts motor power at once when the button is pressed, independently of any software | Not simulated (it is hardware, not software) |

The idea: the motion code lives once, in `delta_cell/core/`, as plain C++ headers. The same headers are
compiled into the motion node on the PC, into the BlackPill firmware (in single precision), and into the
simulator through a Python module. The simulation replaces only the physical world: the motors, the belt, the
caps, the camera image and the vacuum. So what is tested in the simulation is the software that will run on
the real robot, not a copy of it.

---

## Project map

### Root

| Folder or file | What it does, plainly |
|---|---|
| `README.md` | This page. |
| `GETTING_STARTED.md` | From a fresh Ubuntu to the demo running, and how we work with git. |
| `DESIGN.md` | How the system was designed and why: models, control, decisions, problems solved. |
| `.gitignore` | Keeps generated files (builds, runs, logs, big tool outputs) out of git. |
| `delta_cell/` | The software: simulation, controller code, ROS 2 packages, tests. |
| `deltarobot_design/` | The mechanical design: CAD generator, drawings, renders. |
| `delta_cell_kicad/` | The wiring schematic of the electronics. |
| `docs/` | The project's specification documents (PDF). |
| `media/` | A short video and a preview animation of the simulation running. |

### delta_cell/

**Hand-written: the actual project**

| Folder or file | What it does, plainly |
|---|---|
| `config/` | The settings. `robot.yaml` is the robot's dimensions, motors and speeds, the single source of truth. `options.yaml` lists every option `run_demo.sh` accepts. |
| `config/robot.yaml` | Every physical number: geometry, masses, motors, drive, belt, camera, vacuum, conveyor. |
| `config/options.yaml` | Every run option with its default, unit, limits and help text. |
| `config/colours.yaml` | The cap colours, which bin each goes to, and the belt colour. |
| `config/scenarios/` | Ready-made option sets: default, easy, dense_caps, stress, perception_noisy, faults. |
| `core/` | The robot's control code in C++, shared by the PC, the BlackPill and the simulator. |
| `core/include/delta_core/kinematics.hpp` | Converts between motor angles and the position of the cup. |
| `core/include/delta_core/trajectory.hpp` | The shape of every move (smooth up, across and down) and the vibration filter. |
| `core/include/delta_core/dynamics.hpp` | Computes the motor torque a move needs, and slows the move down if the motors could not follow. |
| `core/include/delta_core/mcu.hpp` | The firmware loop that turns moves into motor steps and stops on errors. Runs on the BlackPill. |
| `core/include/delta_core/cell_io.hpp` | The firmware's conveyor counter, camera trigger, valve timing and vacuum checks. Runs on the BlackPill. |
| `core/include/delta_core/planner.hpp` | The pick planner: where each cap is, which one next, the moves to pick and place it. Runs in the motion node. |
| `core/include/delta_core/vec3.hpp` | Small 3D vector and matrix helpers. |
| `core/python/bindings.cpp` | Makes the C++ code callable from Python, so the simulator runs the real code. |
| `core/tests/` | C++ tests, including a check that the code compiles in single precision as on the BlackPill. |
| `core/CMakeLists.txt` | How to build the C++ tests and the Python module. |
| `sim/delta_sim_py/` | The simulator, in Python, without ROS. |
| `sim/delta_sim_py/robot.py` | Reads `robot.yaml` and derives values from it. |
| `sim/delta_sim_py/config.py` | Reads and checks the run options (defaults, scenario, command line). |
| `sim/delta_sim_py/model.py` | Loads the MuJoCo model of the robot and adds the motor belts. |
| `sim/delta_sim_py/sim.py` | Runs the robot: physics, motors and the firmware loop, 1 ms at a time. |
| `sim/delta_sim_py/stepper.py` | How a stepper motor behaves, including losing steps when overloaded. |
| `sim/delta_sim_py/virtual_mcu.py` | Sets up the firmware code and the step timers as on the BlackPill. |
| `sim/delta_sim_py/sensors.py` | The encoders and the accelerometer. |
| `sim/delta_sim_py/dynamics.py` | Reads the masses from the model for the move-sizing code. |
| `sim/delta_sim_py/cell_model.py` | Adds the conveyor, caps, bins, chute, camera and lights to the model. |
| `sim/delta_sim_py/cell.py` | Runs the whole cell: belt, caps, beam, camera, vacuum, and where each cap ends up. |
| `sim/delta_sim_py/caps.py` | Creates the caps (size, colour, weight) and places them on the belt. |
| `sim/delta_sim_py/suction.py` | The vacuum cup: seal, vacuum build-up, grip and release. |
| `sim/delta_sim_py/camera.py` | Renders the overhead camera image. |
| `sim/delta_sim_py/task.py` | The full sorting task without ROS: cell, perception and planner together. |
| `sim/delta_sim_py/scoring.py` | Checks each cap's outcome against the truth and writes the results. |
| `sim/delta_sim_py/demo.py` | The no-ROS demo with its two windows (`./run_demo.sh --no-ros`). |
| `sim/delta_sim_py/viewer.py` | The live MuJoCo window. |
| `sim/delta_sim_py/cycles.py` | Fixed pick-and-place sequences used by the robot-only tests. |
| `sim/delta_sim_py/ros_params.py` | Computes the motion node's settings from `robot.yaml` and the model. |
| `sim/models/` | The MuJoCo model of the robot and cell, generated from the CAD, with its meshes. |
| `sim/tools/` | Scripts that produce the milestone reports and checks (one per milestone). |
| `sim/tests/` | Python tests, one file per milestone. |
| `ros2_ws/src/` | The ROS 2 packages (table below). |
| `analysis/` | The team's original sizing study in Python: geometry choice, dynamics, motor budget. |
| `setup.sh` | Installs and builds everything. Run once, and again after pulling changes. |
| `run_demo.sh` | Starts the simulation with its windows; takes `option=value` settings. |
| `run_tests.sh` | Runs every test of every milestone and prints a pass/fail summary. |
| `scripts/env.sh` | Sets up a clean environment (ROS 2 Jazzy, the venv, the paths); used by the three scripts. |
| `requirements.txt` | The Python packages `setup.sh` installs. |
| `README.md` | The software's detailed notes, milestone by milestone. |
| `RUNNING_guide.md` | Every option of the scripts and what a run writes. |
| `FORMULAS.md` | Every formula and model, with where it is in the code. |
| `results/m*/REPORT.md` | The report of each milestone, with its numbers. |

**Generated, ignore it**

| Folder or file | What it does, plainly |
|---|---|
| `.venv/` | The Python environment; created by `setup.sh`. |
| `build/` | The compiled C++ tests and Python module; created by `setup.sh`. |
| `ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/` | The compiled ROS 2 packages; created by `setup.sh` (colcon). |
| `__pycache__/`, `.pytest_cache/` | Python caches; created when code runs. |
| `runs/` | One folder per run with its results and recording; created by `run_demo.sh`. |
| `results/` (except the reports) | Tool outputs and test logs; created by `sim/tools/` and `run_tests.sh`. |
| `MUJOCO_LOG.TXT`, `*.log` | Log files; created by MuJoCo and the tools. |

**ROS 2 packages** (`delta_cell/ros2_ws/src/`)

| Package | Role |
|---|---|
| `delta_interfaces` | All our messages and services. |
| `delta_sim` | The sim node (the cell and the MCU in simulation) and the camera window. |
| `delta_motion` | The motion node, in C++, running `core/planner.hpp`. |
| `delta_perception` | **The AI team's slot.** For now a placeholder that publishes nothing (`perception=model`). |
| `delta_perception_sim` | Our perception stand-ins: `truth` (perfect, from the sim) and `classic` (OpenCV). |
| `delta_bringup` | The launch file `sim.launch.py` that starts every node. |

### deltarobot_design/

| Folder or file | What it does, plainly |
|---|---|
| `delta_cell_cad_v2/config/robot.yaml` | The dimensions the CAD is generated from. |
| `delta_cell_cad_v2/cad/build.py` | Generates the whole CAD (parts, assemblies, MuJoCo model, renders) from the dimensions. |
| `delta_cell_cad_v2/cad/delta_cad/` | The CAD generator code: each part, the robot, the cell, the purchased parts, the pulleys, the clearance checks, the MuJoCo export. |
| `delta_cell_cad_v2/cad/drawings.py` | Draws the drawing sheets of every part. |
| `delta_cell_cad_v2/cad/render_views.py` | Renders the standard pictures. |
| `delta_cell_cad_v2/cad/validate_mujoco.py` | Checks the generated MuJoCo model moves like the robot should. |
| `delta_cell_cad_v2/cad/README.md` | How to open the CAD in SolidWorks and how to regenerate it. |
| `delta_cell_cad_v2/cad/out/` | The generated CAD: STEP assemblies, every part as STEP and STL, the FreeCAD file, the MuJoCo model, drawings, renders, mass and clearance reports. |
| `delta_cell_cad_v2/analysis/kinematics.py` | The kinematics the CAD uses to place the arms. |
| `Delta_Cell_CAD_v2_Drawings.pdf` | The drawing sheets of every designed part. |
| `*.png` | Renders of the robot, its joints, the drive, the conveyor, the camera head, the electronics and the cell. |

### delta_cell_kicad/

| Folder or file | What it does, plainly |
|---|---|
| `delta_cell_wiring.kicad_pro` | The KiCad project; open this one. |
| `delta_cell_wiring.kicad_sch` | The top sheet: overview and links to the four sheets. |
| `power.kicad_sch` | Mains, 24 V supply, e-stop latch, motor power, 12 V supply, valve and pump switching. |
| `mcu.kicad_sch` | The BlackPill and the use of every pin. |
| `drivers.kicad_sch` | The four motor drivers and the motors. |
| `sensors.kicad_sch` | Encoders, accelerometer, vacuum sensor, beam sensor, e-stop status. |
| `delta_cell.kicad_sym`, `sym-lib-table` | The project's own symbols. |
| `delta_cell_wiring.pdf` | All sheets as a PDF, for reading without KiCad. |
| `README.md` | How to open, check and edit the schematic. |

### docs/

| Folder or file | What it does, plainly |
|---|---|
| `Delta Cell Robotics Technical Sheet.pdf` | The robot's specification: geometry, motion, drive, electronics, cell, numbers. |
| `Delta Cell AI and Vision Tasks.pdf` | The AI team's task: the perception contract, camera, data, acceptance. |
| `Delta_Cell_ROS2_Structure.pdf` | The ROS 2 packages, nodes, topics and rules. |
| `Delta Robot Design Primer.pdf` | Background on delta robot design. |

---

## What the simulation covers, and what it does not

**Covered:** the real controller code (kinematics, moves, firmware loop, conveyor and vacuum logic, pick
planner) running unchanged; the robot's masses and joints from the CAD; stepper motors that lose steps when
overloaded; the stretch of the motor belts; encoder resolution and noise; the camera image under the LED
lights; the vacuum build-up and release; faults on demand (lost frames, lost triggers, slipping caps,
failed grips); the ROS 2 nodes exchanging the real messages.

**Simplified or not covered** (from the M2 to M4 reports):

- Caps riding on the belt are carried exactly with it, without friction, until the cup comes close.
- Caps collide as a 16-sided prism, not a true cylinder. Over the chute, the tote and the bins they only touch the walls and floors, not each other (piles of caps made the physics unstable).
- A safety check removes any cap that the contact solver accelerates unrealistically; it is counted, not hidden.
- The robot's base and the frame are perfectly rigid; only the motor belts flex.
- The motor damping (0.001 N m s/rad) is an estimate, and so are the bellows stroke, the vacuum timings, the cap friction and the contact stiffness. They need measuring on the hardware.
- The arm vibration frequency (65.6 Hz) comes from the model, not from the real arm; the vibration filter stays off until it is measured with the accelerometer.
- The camera image is a rendering: no lens distortion, simple LED lighting, no motion blur, no reflections.
- The conveyor runs at exactly its set speed; the belt itself does not slip.
- No cable drag, no motor heating, no electrical noise.
- The e-stop and the USB link (mcu_bridge) are not simulated; homing (`HOME` mode) is not available in the sim.
- The simulation runs at about half of real time on a laptop; the results do not depend on the speed.

---

## Milestones

| Milestone | What it delivered | Status | Report |
|---|---|---|---|
| M0 | Repository, build, the CAD's MuJoCo model checked | Done | [delta_cell/README.md](delta_cell/README.md) (Milestone 0) |
| M1 | The pick-and-place moves, checked against the Technical Sheet, no physics yet | Done | [results/m1/REPORT.md](delta_cell/results/m1/REPORT.md) |
| M2 | The robot in MuJoCo with stepper motors, belts and the firmware loop | Done | [results/m2/REPORT.md](delta_cell/results/m2/REPORT.md) |
| M3 | The full sorting task without ROS: belt, caps, camera, vacuum, perception, planner | Done | [results/m3/REPORT.md](delta_cell/results/m3/REPORT.md) |
| M4 | The same task on ROS 2, every node its own process, matching the no-ROS result | Done | [results/m4/REPORT.md](delta_cell/results/m4/REPORT.md) |

---

## Where each team plugs in

**AI team (perception).** Your node goes in `delta_cell/ros2_ws/src/delta_perception/` (today a placeholder).
It reads `/mcu/trigger` and the camera images and publishes `/perception/observations` (`CapObservationArray`)
and `/perception/decisions` (`CapDecision`, exactly one per cap). The fields are fixed by the contract in
`docs/Delta Cell AI and Vision Tasks.pdf`, section 1, and defined in
`delta_cell/ros2_ws/src/delta_interfaces/msg/`. To test a model in the simulation, run
`./run_demo.sh perception=model`: the sim feeds your node the camera frames and scores every cap against the
truth. `delta_perception_sim/` shows a complete working node (truth and OpenCV) to copy from.

**Robotics and firmware.** The control code is `delta_cell/core/`: change it there, and the motion node, the
simulator and the firmware all get the change. `./run_tests.sh` checks it, including a single-precision build
as on the BlackPill. The firmware project (STM32) and `delta_mcu_bridge` are the next packages to write.

**Hardware.** The mechanics are generated from `deltarobot_design/delta_cell_cad_v2/` (see its
`cad/README.md`); every dimension comes from `robot.yaml`. The wiring is `delta_cell_kicad/`. When a measured
value differs from the model (masses, motor damping, vibration frequency, vacuum timing), update
`delta_cell/config/robot.yaml` and rerun the tests.

---

## Links

- [DESIGN.md](DESIGN.md): how the system was designed and why, for newcomers.
- [GETTING_STARTED.md](GETTING_STARTED.md): install, build, run, test.
- [delta_cell/RUNNING_guide.md](delta_cell/RUNNING_guide.md): every option of `run_demo.sh` and what a run writes.
- [delta_cell/README.md](delta_cell/README.md): the software's detailed notes.
- [delta_cell/FORMULAS.md](delta_cell/FORMULAS.md): every formula and where it is in the code.
- The specification: [Technical Sheet](docs/Delta%20Cell%20Robotics%20Technical%20Sheet.pdf),
  [AI and Vision Tasks](docs/Delta%20Cell%20AI%20and%20Vision%20Tasks.pdf),
  [ROS 2 Structure](docs/Delta_Cell_ROS2_Structure.pdf),
  [Design Primer](docs/Delta%20Robot%20Design%20Primer.pdf).
- Third-party papers we used (not in the repository, for copyright):
  - M. Wu, J. Mei, Y. Zhao, W. Niu, "Vibration reduction of delta robot based on trajectory planning",
    Mechanism and Machine Theory 153 (2020) 104004.
    [doi:10.1016/j.mechmachtheory.2020.104004](https://doi.org/10.1016/j.mechmachtheory.2020.104004)
  - Z. Guo, J. Zhang, P. Zhang, "Research on the Residual Vibration Suppression of Delta Robots Based on the
    Dual-Modal Input Shaping Method", Actuators 12 (2023) 84 (open access).
    [doi:10.3390/act12020084](https://doi.org/10.3390/act12020084)

## License

To be decided.
