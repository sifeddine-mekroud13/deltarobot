# Source this file (do not execute it). Gives a clean environment for this repo:
# ROS 2 Jazzy only, the repo venv, the delta_core module, and the ros2_ws overlay once built.
# Used by setup.sh, run_demo.sh and run_tests.sh.

DELTA_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export DELTA_ROOT
DELTA_VENV="$DELTA_ROOT/.venv"
DELTA_BUILD="$DELTA_ROOT/build"
export DELTA_VENV DELTA_BUILD

# The user shell may have sourced other ROS distros or overlays (e.g. Humble). Mixing them
# breaks colcon and rclpy, so drop everything ROS-related and start again from Jazzy.
for v in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_DISTRO \
         ROS_PYTHON_VERSION ROS_VERSION ROS_PACKAGE_PATH ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE; do
  unset "$v"
done
LD_LIBRARY_PATH="$(printf '%s' "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v -e '^/opt/ros/' -e 'ros2_.*_ws' | paste -sd: - || true)"
PATH="$(printf '%s' "$PATH" | tr ':' '\n' | grep -v -e '^/opt/ros/' -e 'ros2_.*_ws' | paste -sd: - || true)"
export LD_LIBRARY_PATH PATH

if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
fi

if [ -f "$DELTA_VENV/bin/activate" ]; then
  # shellcheck disable=SC1091
  source "$DELTA_VENV/bin/activate"
  # ROS Python entry points use /usr/bin/python3; give them the venv packages too.
  _site="$("$DELTA_VENV/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
  export PYTHONPATH="$_site${PYTHONPATH:+:$PYTHONPATH}"
  unset _site
fi

# delta_core Python module (built by setup.sh) and the pure-Python sim library.
export PYTHONPATH="$DELTA_BUILD/core:$DELTA_ROOT/sim:$DELTA_ROOT/ros2_ws/src/delta_perception_sim${PYTHONPATH:+:$PYTHONPATH}"

if [ -f "$DELTA_ROOT/ros2_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$DELTA_ROOT/ros2_ws/install/setup.bash"
fi
