# How the delta cell was designed

This document tells the story of the design: what we had to achieve, how each part of the system was worked
out, and why we made each choice. It is written for teammates who know Python but not robotics simulation or
ROS 2. Each section says where to look in the code and where the numbers are measured.

For the formulas themselves see [delta_cell/FORMULAS.md](delta_cell/FORMULAS.md); for the measured results
see the milestone reports in `delta_cell/results/m*/REPORT.md`.

**Suggested reading order:** sections 1 and 2 (the problem and the robot), then 9 (how the software is
organised), then whichever part you work on. The glossary is at the end.

---

## 1. The problem

Bottle caps arrive on a conveyor belt and must be sorted by colour into bins. The numbers we designed for
(Technical Sheet, `docs/`):

| Requirement | Value |
|---|---|
| Throughput | 60 caps per minute (one per second), with margin |
| Caps | 28 to 38 mm across, 10 to 16 mm tall, 2 to 6 g |
| Colours | red, blue, white to bins 0, 1, 2; anything else, or any doubt, to bin 3 |
| Belt | 150 mm wide, 26.7 mm/s, caps in up to three lanes |
| Accuracy | the cup must land within 4.5 mm of the cap's centre to seal |
| Sorting | at least 95 % sorted correctly with perfect perception, almost no wrong bins |

The caps never stop: the robot must find each one with the camera, predict where it will be, catch it while it
moves, and drop it in the right bin, about once a second, for hours.

## 2. Why a delta robot, and its geometry

A delta robot has three motors fixed on a base, each swinging an arm; each arm is linked by a pair of parallel
rods to a small platform carrying the suction cup. Because the motors do not move, the moving parts are very
light, which makes the robot fast. The parallel rods keep the platform level, so it only moves in x, y and z:
exactly what pick-and-place needs. That is why deltas are the standard machine for this job.

**Choosing the dimensions** (`delta_cell/analysis/design.py`). The robot is defined by four lengths: the base
radius R (where the motors sit), the platform radius r, the upper arm L1 and the rod L2. We searched a grid of
combinations (R 60 to 120 mm, L1 80 to 180 mm, L2 200 to 420 mm) and kept only those that:

- reach every point the task needs (the belt area under the robot, and the four bins);
- keep the arm angles between the hard stops (-25 to +80 degrees);
- keep the rod ball joints within their swing limit.

664 combinations passed. They were then ranked on how evenly the robot moves in every direction (the
condition number of the Jacobian, 1 is perfect) and on the motor effort the moves need. We chose
**R = 110 mm, r = 30 mm, L1 = 170 mm, L2 = 260 mm**: compact, well conditioned (condition number 1.09 to 1.57
over the real pick cycles, M1 report), with the arms well inside their stops.

Every dimension lives in one file, `delta_cell/config/robot.yaml`. The CAD (`deltarobot_design/`) is generated
from it, the simulation reads it, and so does every piece of code: nothing is typed twice.

## 3. The kinematic model: from motor angles to the cup position

**The idea.** Each rod has a fixed length. So if we know where the platform must be, each arm's elbow must sit at
exactly L2 from its rod end on the platform. For each arm that gives one equation with one unknown, the arm
angle, which can be solved directly (no iteration). That is the **inverse kinematics**: cup position in, three
motor angles out. The robot uses it a thousand times per second.

The **forward kinematics** goes the other way: from the three angles (measured by the encoders), each elbow is
known, and the platform is the point at distance L2 from all three: the intersection of three spheres.

Two more tools come from the same equation:

- the **joint speeds and accelerations** for a given cup motion (needed to compute motor torques);
- the **Jacobian**, the matrix linking motor speeds to cup speed, used to judge how "healthy" a position is
  (the condition number above) and to turn forces on the platform into motor torques.

Code: `delta_cell/core/include/delta_core/kinematics.hpp`. Checked against the team's Python reference to 1e-16 m.

## 4. The motion profile: how every move is shaped

**The shape.** Every move from A to B follows a 7th-order polynomial in time:
s(τ) = 35τ⁴ - 84τ⁵ + 70τ⁶ - 20τ⁷. It starts and ends with zero speed, zero acceleration and zero jerk. A
simpler profile (constant acceleration) would jerk the robot at each corner and shake it; this one is smooth
everywhere, which matters on a light, fast robot driven by belts and steppers.

**The gate.** To go over the bin walls, the cup rises 25 mm and comes down again during the move, using the
same polynomial over each half. The path looks like an arch.

**Catching a moving cap.** The cap moves at 26.7 mm/s. The move to a cap ends exactly at belt speed, so the cup
lands on the cap moving with it, follows it for 40 ms while the vacuum builds, then leaves for the bin. The
change from "at rest" to "at belt speed" is blended along the same smooth polynomial, so there is no sudden
speed step (added in M1).

**How fast.** The duration of each move is chosen so its peak acceleration is 40 m/s² (about 4 g). From this,
an average pick cycle takes 436 ms (the Technical Sheet estimated 431 ms): the robot could do 138 picks per
minute, more than twice what is needed. That margin is what lets it catch up after a failed grip.

Code: `delta_cell/core/include/delta_core/trajectory.hpp`. Report: `results/m1/REPORT.md`.

## 5. The dynamic model and the motors

**Why stepper motors.** Steppers (NEMA 17, 17HS19-2004S1) with TMC2209 drivers are cheap, simple and need no
tuning: the motor moves exactly one small step per electrical pulse. A GT2 belt with a 6:1 ratio between the
motor and the arm multiplies the torque. The catch: if a stepper is asked for more torque than it can give, it
**loses steps**, and the arm is then permanently off position. So the motors must never be overloaded.

**How much torque is available.** A stepper's torque falls with speed (its coils cannot be filled with current
fast enough). We compute this "pull-out" curve from the motor's datasheet values and the 24 V supply. At
1.4 A (the current a StepStick TMC2209 can carry without a fan) it is about 0.41 N m at rest and much less at
800 rpm.

**How much torque a move needs.** We model the robot as a few rigid bodies with the masses from the CAD (the
arms, the rods as bars with masses at their ends, the platform with a 20 g design payload) and compute the
torque each motor needs at every instant of a move, by the principle of virtual work. This model is compared
with the full physics simulation: within 2.4 to 3.2 %.

**The rule.** Every move is checked before it is sent: the torque needed must stay below **50 % of the pull-out
torque** at every instant. If it does not, the move is slowed down (its acceleration lowered) just enough. The
50 % margin covers what the model does not see (belt stretch, vibration). Result (M2, at 1.4 A): 50 pick cycles
out of 50 without a single lost step; the worst move used 57 % of the pull-out torque in the full simulation;
the same cycles at 60 m/s² without this check lose 8 steps.

Code: `delta_cell/core/include/delta_core/dynamics.hpp`, `delta_cell/sim/delta_sim_py/stepper.py`.
Report: `results/m2/REPORT.md`.

## 6. The control laws: what the microcontroller does

The real-time control runs on an STM32 BlackPill, once every millisecond (1 kHz):

1. **Supervise.** Read the three encoders (AS5600, 4096 counts per turn on each arm shaft) and compare with
   where the arm should be. If any arm lags more than 0.6 degree, stop at once: hold the motors, drop every
   queued move, report a fault. This is the safety net for lost steps or a collision.
2. **Follow the path.** Evaluate the queued moves at the next millisecond, convert the cup position to three arm
   angles (inverse kinematics), and those to motor step targets (3056 microsteps per radian of arm: 200 steps
   per motor turn, 16 microsteps per step, 6:1 belt).
3. **Generate the pulses.** Hardware timers emit the step pulses so they are evenly spaced, using the
   fractional target, not a rounded one. With rounded targets the pulses came in bursts, and that rhythm made
   the arms vibrate (M2).

So the **control law is open loop with supervision**: the steppers go exactly where they are told, and the
encoders only check that they did. There is no feedback loop correcting the position. This works because the
moves are sized so the motors are never overloaded (section 5): the "control" happens before the move, in the
planning.

Two more things were designed but kept simple:

- **Vibration filter (input shaper).** The arm, with its belts, has a natural vibration at about 65.6 Hz (found
  in the simulation). A "ZV shaper" can cancel it by splitting each command into two slightly delayed parts. It
  is built and tested, but **off by default**: the real frequency must first be measured with the accelerometer
  (ADXL345) on the real robot, and a wrong frequency would make things worse. Without it, the cup already
  settles within 0.2 mm (the requirement) at the end of the nominal moves (M2).
- **Microstep interpolation.** The TMC2209's MicroPlyer smooths each 1/16 step into 1/256 steps; it is modelled.

The same microcontroller also counts the conveyor's motor steps (so every position on the belt is known exactly,
in steps), triggers the camera, times the valve to the microsecond, and checks the vacuum: grip confirmed within
30 ms, grip failed, cap dropped, cap released.

**The e-stop is pure hardware**: a latching relay (K1) cuts the motor power. No software can override it, and
the software's "stop" mode is explicitly not a safety function.

Code: `delta_cell/core/include/delta_core/mcu.hpp` and `cell_io.hpp`. These same files are compiled for the
BlackPill (in single precision; a test checks it compiles that way) and for the simulation.

## 7. The pick planner: deciding what to do next

Runs on the PC, in the motion node (`delta_cell/core/include/delta_core/planner.hpp`):

1. **Where is the cap now?** Perception reports each cap's position at the moment of a photo, together with the
   conveyor's step count at that moment. The planner adds the belt travel since then (counted in steps, exact)
   to know where the cap is now, and predicts where it will be using the measured belt speed.
2. **Which cap first?** The one furthest along the belt, since it will leave first.
3. **Can we catch it?** Plan the move to where the cap will be when the robot arrives, recompute the arrival
   time, repeat a few times. If the meeting point is past the pick window (80 mm after the robot's centre), it is
   too late: report it and go to the next. If the cap has not reached the window yet, wait for it (from the
   park point if the robot was moving).
4. **Pick.** Land on the cap at belt speed, open the valve, follow the cap for 40 ms. Only when the
   microcontroller confirms the vacuum is the transfer to the bin sent. No grip: one retry if the cap is still in
   reach, else report "grip failed".
5. **Place.** Move to the bin, hold 40 ms, close the valve, report the pick (`PickEvent`).

## 8. Perception: from images to decisions

The camera (OV9782, 1280 x 800, about 190 mm across the belt) looks down at the belt upstream of the robot. A
light beam sees each cap arrive; the microcontroller then fires the camera every 40 mm of belt travel, so every
cap is photographed three or four times.

**The contract with the AI team** (`docs/Delta Cell AI and Vision Tasks.pdf`, section 1). Perception must
publish:

- for every photo, every cap it sees (`CapObservation`: position in mm in "frame C", size, colour, confidence);
- for every cap, **exactly one** decision (`CapDecision`: which bin, and the position tied to a conveyor count),
  within 200 ms of the cap's last full view and before it passes x = -110 mm.

Positions are tied to conveyor counts, never to clock times: the belt is measured in steps, so this is exact.

**Our two stand-ins** (until the AI team's model is ready, in `delta_perception_sim`):

- `truth`: reads the caps' true positions from the simulation, with adjustable noise, delay and colour errors.
  It tests the robot side as if perception were perfect.
- `classic`: a plain OpenCV pipeline working only on the image: find blobs that differ from the grey belt,
  fit a circle to each cap's top, convert pixels to millimetres with a calibration, compare the colour with
  three colour models learnt from 12 labelled images. It sorts 99 caps out of 100 in simulation.

Both share the same final step: follow each cap across the photos, combine the colour evidence of all its full
views, and decide once. Bin 3 if the confidence is below 0.8, the colour is unknown, the size is wrong, the cap
touches another, or it was seen fully fewer than twice.

## 9. The software architecture, in plain words

**ROS 2** is a framework that lets separate programs ("nodes") exchange messages over named channels
("topics"). Each node is a normal program; a node publishes on a topic, any other node can subscribe to it.
This lets each team work on its own node, and lets us swap the simulation for the real hardware without
touching the rest.

Our nodes (details in the README):

- **perception** (AI team): images in, decisions out;
- **motion** (C++): decisions and robot state in, moves out;
- **mcu_bridge** (to be written): moves to the BlackPill over USB, robot state back;
- **sim**: replaces mcu_bridge and the whole physical cell; same topics, so the other nodes cannot tell;
- **recorder**: saves everything to a file you can replay in Foxglove.

**Sim time.** In the simulation, the sim node publishes the simulated clock (`/clock`) and every node runs on
it. A run gives the same result whether the computer is fast or slow.

**Lockstep.** The sim waits, at each step, for the motion node to answer and for perception to finish each
photo, as if every computer were infinitely fast. Without this, the result would depend on how busy the PC is.
With it, a 100-cap run through ROS 2 gives the same result as the same run without ROS (M4: identical counts,
picks per minute within 0.05 %).

**One copy of the motion code.** Kinematics, moves, sizing, the microcontroller loop and the planner are written
once in C++ (`delta_cell/core/`) and compiled into the motion node, the BlackPill firmware and the simulation.

## 10. The simulation

**MuJoCo** is a physics engine: it computes how bodies move under forces, joints and contacts. Our model of
the robot is generated from the CAD (every body's mass and inertia, the joints, the closed loops of the rods).
On top of it we added:

- the motor belts as springs (their stretch is what makes the arm vibrate);
- a stepper model that produces torque from the step pulses and loses steps when overloaded;
- the conveyor, the caps, the bins, the chute, the camera, the LED lights and the vacuum cup;
- the microcontroller code itself, running every simulated millisecond.

Physics runs at 5000 steps per second, the controller at 1000, as on the real microcontroller.

**Deliberate simplifications** (each was a choice; see the README for the full list):

- caps riding on the belt are carried with it exactly, until the cup comes close (simulating friction on a
  moving belt for 40 caps was slow and unstable);
- caps collide as 16-sided prisms instead of cylinders (cylinder contacts made caps explode numerically);
- caps in the chute, the tote and the bins touch only the walls, not each other (piles of caps made the
  physics diverge);
- the robot's base and frame are rigid; only the belts flex;
- the motor damping, vacuum timings, bellows and friction are estimates, to be measured on the hardware.

## 11. Decision log

| Decision | Why | Alternative we compared | Evidence |
|---|---|---|---|
| Delta robot, R 110 / r 30 / L1 170 / L2 260 mm | Fast (light moving parts), level platform, compact | Other sizes from the grid search | `analysis/design.py`, 664 feasible designs ranked |
| Steppers + TMC2209 + 6:1 GT2 belt | Cheap, no tuning, enough torque with the belt ratio | - | `analysis/stepper_budget.py`, M2 |
| Drive current 1.4 A | Limit of a StepStick TMC2209 without a fan | 1.5 A, 2.0 A | M2 rerun at 1.4 A: no lost steps |
| 1/16 microstepping with MicroPlyer | Smooth enough, keeps the step rate within the timers (42.7 kHz peak) | - | M2 |
| 7th-order polynomial gate moves | Zero speed, acceleration and jerk at both ends: no shaking | - | Technical Sheet 4, M1 |
| Belt-speed blend at the pick | No speed step when catching a moving cap | Constant tracking speed over the whole move | M1 |
| 40 m/s² nominal, every move sized to 50 % of pull-out | Never lose steps, keep the speed where it is safe | One fixed lower acceleration | M2: 0 lost steps; unsized 60 m/s² loses 8 |
| Open loop + encoder supervision (stop at 0.6 degree) | Steppers hold position by themselves; sizing prevents overload | - | M2 |
| Fractional step targets for the timers | Evenly spaced pulses; bursts made the arm vibrate | Rounded targets | M2 |
| Vibration filter built but off | The real frequency must be measured first | ZVD shaper (more robust, twice the delay) | M2: 0.2 mm settling without it |
| Pick height at the shortest cap, bellows absorb taller ones | One pick height for all caps | - | M3 |
| Transfer only after the vacuum is confirmed, one retry | Never carry nothing to a bin; recover from a bad seal | - | M3 |
| Camera fired by the microcontroller every 40 mm of belt | Photos at known belt positions, exact | - | AI sheet 2.2 |
| Positions tied to conveyor counts, not clock times | The belt is measured exactly in steps | - | AI sheet 1, structure doc 6.4 |
| Mid-grey belt (lightness about 50) | Every cap colour, black and white included, stands out | The CAD's dark green | M3 follow-up |
| ROS 2, one process per node, sim time, lockstep | Teams work separately; sim and real robot interchangeable; repeatable runs | Free-running nodes (results depend on PC load) | M4: ROS result = no-ROS result |
| Separate random streams per part of the cell | The same seed gives the same caps whatever the robot does | One shared stream | M4 follow-up |
| Never intercept a cap before the pick window | Upstream picks can push an arm past its hard stop | Accept any reachable point | M4 follow-up, regression test |

## 12. Problems we hit and how they were solved

| Problem | Cause | Fix |
|---|---|---|
| Steps lost at high acceleration | Long fast moves need more torque than the motor has at speed | Size every move to 50 % of pull-out (section 5) |
| Arm vibration at constant speed | Step pulses issued in bursts from rounded targets | Timers driven by the fractional target |
| Caps exploding numerically on the chute edge | Cylinder contacts in the physics engine | 16-sided prism collision shape, plus a safety check that removes runaway caps |
| Physics blew up after about 50 s | Caps piled in a bin pushed through each other | Caps over the bins, chute and tote only touch walls and floors |
| A decision came 1.5 s late | A cap cut by the image border looked whole | "Fully visible" judged on the cap's top face, with a gap at the border; a test now fails any decision later than 200 ms |
| Classic perception too slow (66 to 92 ms per frame) | Full-resolution image, Python loops | Half-resolution image and OpenCV only: about 10 to 14 ms |
| The belt looked almost black in the camera | The renderer lights large triangles only at their corners | Draw the belt top as a finely divided plane: lightness 44 to 49 |
| Caps near the belt edge merged with the side plates | The plates differ from the grey belt as much as a cap | Look for caps only on the belt surface |
| Whole frames turned into one blob | The LED brightness changes per photo, more than the detection threshold | Measure each photo's brightness on the belt and adjust |
| The robot froze for the rest of a run | After a failed grip, a pick was planned before the window; it needed an arm past its stop, the controller refused it and every move after | Never intercept before the window; a test injects failed grips and requires zero refused moves |
| The ROS run differed from the no-ROS run by one cap | One shared random stream: one extra grip retry changed every later cap | One random stream per part of the cell |

## 13. Where to go next

| You want to | Read |
|---|---|
| Run it | [GETTING_STARTED.md](GETTING_STARTED.md), then [delta_cell/RUNNING_guide.md](delta_cell/RUNNING_guide.md) |
| See the numbers | `delta_cell/results/m1` to `m4/REPORT.md` |
| See every formula and its code | [delta_cell/FORMULAS.md](delta_cell/FORMULAS.md) |
| Understand a file | The project map in [README.md](README.md) |
| Write the perception model | Section 8, then `delta_cell/ros2_ws/src/delta_perception_sim/` as an example |
| Change the robot | `delta_cell/config/robot.yaml`, then `./run_tests.sh` |

## Glossary

| Word | Meaning |
|---|---|
| Delta robot | A robot with three fixed motors and parallel arms holding a small platform that only translates |
| Inverse kinematics | From a cup position to the motor angles that put it there |
| Forward kinematics | From motor angles to the cup position |
| Jacobian, condition number | The link between motor speeds and cup speed; 1 means equally easy in every direction |
| Pull-out torque | The most torque a stepper can give at a given speed before it loses steps |
| Microstep | A fraction of a motor step (here 1/16) for smoother motion |
| Following error | The difference between where an arm should be and where its encoder says it is |
| Input shaper | A filter on the commands that cancels a known vibration |
| Gate move | Our move shape: up, across and down in one smooth motion |
| Frame C | The perception coordinate frame, in mm, centred under the camera |
| Conveyor count | The number of conveyor motor steps since start: the belt's exact position |
| ROS 2 node, topic | A program; a named channel programs exchange messages on |
| Sim time, `/clock` | The simulated clock every node follows in simulation |
| Lockstep | The simulation waits for every node at each step, so runs repeat exactly |
| MuJoCo | The physics engine of the simulation |
| MCAP, bag | The recording format of a ROS 2 run |
