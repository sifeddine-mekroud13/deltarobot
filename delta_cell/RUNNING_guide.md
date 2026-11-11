# Running the simulation

Run everything from `~/Documents/deltarobot/delta_cell/`.

## Quick start

```bash
./setup.sh            # once: installs and builds everything
./run_demo.sh         # runs the cell: MuJoCo window + camera window
./run_tests.sh        # runs all tests
./run_demo.sh --help  # lists every option
```

No need to `source` anything: the scripts do it.

## Common commands

| I want to | Command |
|---|---|
| Watch the task | `./run_demo.sh` |
| Test the robot with perfect perception | `./run_demo.sh perception=truth` |
| Watch in slow motion | `./run_demo.sh speed=0.3 follow_cam` |
| Push the limits | `./run_demo.sh scenario=stress` |
| Run fast without windows | `./run_demo.sh headless speed=max caps=500` |
| Only the camera view | `./run_demo.sh viewer=off` |
| Rerun an exact past run | `./run_demo.sh from=runs/<folder>/config_resolved.yaml` |

## Changing settings

Add `option=value` after the command. Combine as many as you want:

```bash
./run_demo.sh scenario=stress perception=classic rate=90 a_max=50 seed=3
```

- `on` / `off` for switches; a bare word means `on` (`headless`).
- Lists with commas (`lanes=0,2`), ranges with a colon (`cap_mass=2:6`).
- A wrong option name stops the script with an error.
- The robot's geometry, masses and motors live in `config/robot.yaml` and can't be changed from the terminal.

## Presets (`scenario=`)

| Preset | What it is |
|---|---|
| `default` | The normal task: 60 caps/min, 3 lanes, classic perception |
| `easy` | 20 caps/min, 1 lane, perfect perception. First check |
| `dense_caps` | Up to 3 caps side by side, small gaps |
| `stress` | 90 caps/min, 50 m/s², realistic motors |
| `perception_noisy` | Perfect perception made worse: delay, noise, wrong colours |
| `faults` | Lost frames, lost triggers, slipping caps, failed grips |

## All options

| Option | Default | Meaning |
|---|---|---|
| **Run** | | |
| `scenario` | `default` | Preset to start from |
| `duration` | `120` | Simulated seconds to run |
| `caps` | none | Stop after this many caps (instead of `duration`) |
| `seed` | `0` | Random seed; same seed + same options = same run |
| `speed` | `1.0` | 1 = real time, 0.5 = slow motion, `max` = as fast as possible |
| `headless` | `off` | No windows |
| `record` | `on` | Save a rosbag of the run |
| `log_dir` | `runs/` | Where results are saved |
| **Windows** | | |
| `viewer` | `on` | MuJoCo window |
| `camera_window` | `on` | Camera window |
| `overlay` | `on` | Detections and counters on the camera view |
| `follow_cam` | `off` | MuJoCo camera follows the platform |
| **Belt and caps** | | |
| `belt_speed` | `26.7` | mm/s |
| `rate` | `60` | Caps per minute |
| `lanes` | `0,1,2` | Lanes used |
| `max_abreast` | `3` | Caps side by side, 1 to 3 |
| `min_gap` | `10` | mm between caps on a lane |
| `cap_mass` | `2:6` | g |
| `colours` | `red,blue,white` | The 3 colours, bins 0, 1, 2 |
| `off_colour_ratio` | `0.05` | Share of caps in other colours (should go to bin 3) |
| **Perception** | | |
| `perception` | `classic` | `truth` (perfect), `classic` (OpenCV), `model` (AI team) |
| `latency_ms` | `50` | Added delay, truth mode |
| `pos_noise_mm` | `0.5` | Position noise, truth mode |
| `misclass_rate` | `0` | Share of wrong colours, truth mode |
| `conf_threshold` | `0.8` | Below this, the cap goes to bin 3 |
| `lighting_jitter` | `0.1` | Light and colour variation in the images |
| **Motion** | | |
| `a_max` | `40` | m/s² |
| `lift` | `25` | mm |
| `dwell` | `40` | ms at pick and place |
| `shaper` | `off` | Vibration shaper (off until the real cell's ADXL345 data gives its frequency) |
| `tracking` | `on` | Match belt speed at the pick |
| `pick_window` | `-80:80` | mm, where the robot may pick |
| **Hardware model** | | |
| `stepper_model` | `realistic` | `ideal` or `realistic` (can lose steps) |
| `microsteps` | `16` | Driver microstepping |
| `drive_current` | `1.4` | A (1.4 max: StepStick TMC2209 without active cooling) |
| `following_error_stop` | `0.6` | deg, stop if an arm lags more |
| `vacuum_delay_ms` | `30` | Valve open to grip (Tech Sheet 11.3: grip within 30 ms) |
| `encoder_noise` | `on` | Realistic encoder readings |
| **Faults** | | |
| `drop_frames` | `0` | Share of camera frames lost |
| `missed_trigger` | `0` | Share of sensor triggers lost |
| `cap_slip` | `0` | mm, caps moving on the belt after the photo |
| `grip_fail` | `0` | Share of picks where the cup doesn't seal |

Defaults that don't come from `robot.yaml` are guesses until measured on the hardware: latency, noise, threshold, gap, vacuum delay.

## Results

Each run creates a folder `runs/<date>_<time>_<scenario>_seed<N>/`:

| File | What's in it |
|---|---|
| `summary.json` | Picked, sorted correctly, uncertain, missed and why, picks/min, perception accuracy, missed motor steps |
| `picks.csv` | One line per cap |
| `config_resolved.yaml` | Every setting used (for `from=`) |
| `bag/` | Recording, opens in Foxglove |
| `log.txt` | Terminal output |

**Healthy run:** with `perception=truth`, almost 100 % sorted and zero missed steps.

## If something breaks

| Problem | Fix |
|---|---|
| `Permission denied` | `chmod +x *.sh` |
| `package not found` | `./setup.sh` |
| No windows appear | Use `headless`, or run from the desktop, not over SSH |
| Laggy windows | `camera_window=off` or `speed=0.5` |
| `unknown option` | Check spelling with `--help` |
| Robot stops with "following error" | Motors can't keep up: lower `a_max` or `rate` |
| Misses with `classic` but not `truth` | Perception problem, not the robot: watch the camera window |

---

## What all this means, in plain words

### The scripts
- **`setup.sh`** prepares your computer: it installs the Python libraries in a private folder (the venv, so nothing on your system gets messed up), compiles the C++ motion code and builds the ROS 2 packages. You run it once, and again when the code changes.
- **`run_demo.sh`** starts the simulation. Behind the scenes it starts several programs at once (the simulator, perception, the motion planner, the recorder) and connects them through ROS 2, exactly like on the real robot.
- **`run_tests.sh`** runs automatic checks that compare results against known good values. If something broke after a change, this tells you where.

### Running
- **Scenario:** a saved set of settings with a name, so you don't retype 10 options each time.
- **Seed:** the starting point of the random numbers (where caps appear, their colours, the noise). Same seed = exactly the same run, which is how you compare two settings fairly or replay a bug.
- **Speed:** how fast simulated time runs compared to real time. The simulator can often run faster than reality when there are no windows to draw.
- **Headless:** no windows at all. Used for long tests and for running many cases one after the other.
- **Rosbag / Foxglove:** a rosbag is a recording of every message the programs sent each other during the run. Foxglove is a free app that replays it with plots and images, so you can rewind and see what happened at any moment.

### Belt and caps
- **Lanes:** the three lines across the belt where caps travel (front, middle, back).
- **Abreast:** caps side by side on different lanes at the same x. More abreast = harder for the robot, because several caps need picking at the same time.
- **Off-colour caps:** caps in a colour that isn't one of the three classes. They test that the system says "I don't know" (bin 3) instead of guessing.

### Perception
Perception is the part that looks at the camera image and tells the robot "cap number 12, here, red, go to bin 0".
- **`truth`:** cheats on purpose. It reads the caps' real positions from the simulator instead of looking at the image. Used to test the robot on its own: if the robot fails with perfect information, the problem is the robot.
- **`classic`:** looks at the actual camera image with simple, hand-written vision (finds round blobs, checks their colour). It's what the demo uses until the AI team's model is ready, and it gives the AI team a score to beat.
- **`model`:** the AI team's neural network, once it exists. Same inputs and outputs, so nothing else changes.
- **Latency:** the time between the photo and the decision. The cap keeps moving during that time, so latency matters.
- **Confidence threshold:** how sure perception must be about a colour. Below it, the cap goes to bin 3 (uncertain), because a wrong bin is worse than an uncertain one.
- **Lighting jitter:** small random changes in light and cap shade, so the vision isn't tested on unrealistically perfect images.

### Motion
- **`a_max`:** how hard the robot accelerates. Higher = faster picks, but more vibration, more motor torque and a higher risk of losing steps.
- **Lift:** how high the cup rises when carrying a cap between the belt and the bins, to clear the belt edge and the other caps.
- **Dwell:** a short pause at the pick (so the vacuum can grab) and at the place (so the cap drops).
- **Shaper:** a trick that slightly reshapes each move so the robot doesn't wobble when it stops. Turn it off to see the difference.
- **Tracking:** the robot moves along with the belt at the moment of picking, so the cup and the cap have the same speed when they touch.
- **Pick window:** the stretch of belt where the robot is allowed to pick. Caps that leave it unpicked are missed.

### Hardware model
- **Stepper model:** `ideal` means the motors always do exactly what they're told. `realistic` means they get weaker at high speed and can skip steps when overloaded, like real stepper motors.
- **Missed steps:** when a stepper skips, the arm is no longer where the controller thinks it is. The robot then picks in the wrong place without knowing it. Zero missed steps is a hard requirement.
- **Microsteps:** the driver splits each motor step into 16 smaller ones for smoother, quieter motion.
- **Drive current:** how much current the driver sends to the motors. More current = more torque, but more heat.
- **Following error:** the gap between where an arm should be and where its encoder says it is. Too big means something is wrong (missed steps, collision), so the robot stops.
- **Vacuum delay:** the time for the pump and valve to build enough suction to hold a cap.
- **Encoder noise:** real angle sensors are never perfectly precise; this adds that imprecision.

### Faults
Things that go wrong on real hardware, injected on purpose to check the system copes instead of crashing:
- **Dropped frames:** the camera loses an image.
- **Missed trigger:** the beam sensor fails to signal a cap.
- **Cap slip:** a cap moves on the belt after its photo was taken, so its real position no longer matches.
- **Grip fail:** the cup doesn't seal (bad cap surface, dust).

### Results
- **Sorted correctly:** the cap ended in the bin of its true colour.
- **Uncertain:** perception sent it to bin 3. Not an error, but too many means perception is weak.
- **Missed:** the cap left the pick window unpicked, or was dropped. The summary says why (too many caps at once, late decision, failed grip).
- **Picks per minute:** the throughput. The target is 60.
- **Perception accuracy:** how often the colour was right and how far (in mm) the reported position was from the true one.

---
This file is also the spec for the scripts: if the scripts and this file disagree, one of them gets fixed.
