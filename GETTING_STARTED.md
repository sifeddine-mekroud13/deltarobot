# Getting started

From a fresh Ubuntu 24.04 to the simulation running on your screen. Allow about an hour the first time, most
of it installing ROS 2 and waiting for the tests.

## 1. Prerequisites

| What | Version | How |
|---|---|---|
| Ubuntu | 24.04 (Noble), desktop | A real install or a dual boot works best; a VM needs 3D acceleration for the windows |
| ROS 2 | Jazzy, the `ros-jazzy-desktop` package | Follow the official guide: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html> |
| Python | 3.12 (Ubuntu 24.04's default) | Already there |
| C++ compiler and CMake | g++ 13, CMake 3.28 (Ubuntu 24.04's) | apt, below |
| Disk | about 3 GB (repository, builds, Python environment) | |

After ROS 2 Jazzy is installed, add the other packages:

```bash
sudo apt update
sudo apt install -y git build-essential cmake python3-venv python3-pip \
    python3-colcon-common-extensions python3-pybind11 pybind11-dev \
    python3-opencv python3-psutil \
    ros-jazzy-cv-bridge ros-jazzy-rosbag2-storage-mcap \
    libgl1 libegl1 libglfw3
```

The Python packages (MuJoCo, NumPy, SciPy and a few others, see `delta_cell/requirements.txt`) are installed
by `setup.sh` into a private environment, so nothing else on your computer changes.

## 2. Clone, build, test, run

```bash
git clone <repository URL> deltarobot
cd deltarobot/delta_cell
./setup.sh
./run_tests.sh
./run_demo.sh
```

You do not need to `source` anything: the three scripts set up ROS 2 and the Python environment themselves.

**`./setup.sh`** (about 3 minutes; rerun it after every `git pull`). It prints a few sections and ends with:

```
== checks
== venv (.venv, with system site-packages for rclpy / cv2 / cv_bridge)
== core (CMake: tests + Python module)
...
== ros2_ws (colcon)
...
Summary: 6 packages finished
setup done. Next: ./run_tests.sh
```

**`./run_tests.sh`** (about 20 minutes on a recent laptop with the CPU in performance mode, up to an hour in
Ubuntu's default power-saving mode; the 100-cap runs take most of it). One line per test suite, then the total:

```
m0_core_ctest                PASS
m0_analysis                  PASS
...
m4_100_caps                  PASS
----
12 suites, 12 passed, 0 failed
```

A failing suite prints `FAIL (see results/tests/<name>.log)`; that log has the details. To run only some
suites: `./run_tests.sh -k m3`.

**`./run_demo.sh`** opens two windows: the MuJoCo view of the cell with the robot sorting caps, and the
camera window (the overhead image with the detected caps, the robot's next target and the counters). It runs
120 simulated seconds and stops by itself; Ctrl+C or closing the MuJoCo window stops it earlier. Either way the
results are written to `delta_cell/runs/<date>_<time>_<scenario>_seed<N>/` (`summary.json`, `picks.csv`, the
recording in `bag/`).

A few useful variants:

```bash
./run_demo.sh perception=truth speed=0.5    # perfect perception, slow motion
./run_demo.sh headless speed=max caps=20    # no windows, as fast as possible, 20 caps
./run_demo.sh --no-ros                      # the same cell without ROS 2 (plain Python)
./run_demo.sh --help                        # every option
```

## 3. The five most likely problems

| Problem | What you see | Fix |
|---|---|---|
| ROS 2 not installed or not Jazzy | `ROS 2 Jazzy not found in /opt/ros/jazzy`, or `package 'delta_bringup' not found` | Install ROS 2 Jazzy (step 1), then run `./setup.sh` again. If your `.bashrc` sources another ROS version (Humble), that is fine: the scripts start from a clean environment. |
| No windows, or the viewer crashes | `GLFWError`, `Failed to create OpenGL context`, a black window | Run from the Ubuntu desktop, not over SSH. In a VM, enable 3D acceleration. Check `glxinfo -B` shows your graphics card (`sudo apt install mesa-utils`). Without a display, use `headless`. |
| Scripts will not start | `Permission denied` | `chmod +x setup.sh run_demo.sh run_tests.sh scripts/env.sh` |
| The simulation is slow | The robot moves in slow motion, `wall time` much larger than the simulated time | Normal on a laptop: it runs at about half of real time, and results do not depend on the speed. Ubuntu's default CPU mode slows it further: `sudo cpupower frequency-set -g performance` (from `linux-tools-common`; undo with `-g powersave`). |
| Python environment broken | `ModuleNotFoundError: mujoco` or `delta_core`, or pip errors during setup | Rebuild it from scratch: `./setup.sh --clean`. Make sure `python3 --version` says 3.12 and `python3-venv` is installed. `pip` needs internet access the first time. |

## 4. Options and presets

Every option of `run_demo.sh` (belt speed, cap rate, perception mode, motor model, faults, presets such as
`scenario=stress`) is explained in [delta_cell/RUNNING_guide.md](delta_cell/RUNNING_guide.md).

## 5. How we work

- One branch per feature or fix: `git switch -c perception-model` (short, descriptive names).
- Open a pull request to `main` on GitHub; someone else reviews it before it is merged.
- Run `./run_tests.sh` before every pull request, and say in the pull request that it passes.
- Never commit generated files: builds, `.venv/`, `runs/`, logs, recordings. The `.gitignore` already
  excludes them; check `git status` before committing.
- Physical numbers go in `delta_cell/config/robot.yaml`, nowhere else.
- Changes to the messages in `delta_interfaces` are agreed with every team first.
