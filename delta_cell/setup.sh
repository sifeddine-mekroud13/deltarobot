#!/usr/bin/env bash
# One-time install and build. Idempotent: rerun it after pulling changes.
#   ./setup.sh            venv + pip packages + core (CMake) + ros2_ws (colcon)
#   ./setup.sh --clean    remove build/, .venv/ and the colcon outputs first
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"

if [ "${1:-}" = "--clean" ]; then
  rm -rf build .venv ros2_ws/build ros2_ws/install ros2_ws/log
fi

echo "== checks"
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy not found in /opt/ros/jazzy"; exit 1; }
for c in python3 cmake g++ colcon; do command -v "$c" >/dev/null || { echo "missing: $c"; exit 1; }; done
python3 -c 'import sys; assert sys.version_info[:2] == (3, 12), sys.version' || { echo "need Python 3.12"; exit 1; }

echo "== venv (.venv, with system site-packages for rclpy / cv2 / cv_bridge)"
[ -x .venv/bin/python ] || python3 -m venv --system-site-packages .venv
# (Ubuntu's python3-pybind11 has metadata pip warns about; the warning is harmless, so filter it.)
pip_log="$(.venv/bin/python -m pip install --quiet --disable-pip-version-check -r requirements.txt 2>&1)" \
  || { echo "$pip_log"; exit 1; }
grep -v "Skipping /usr/lib/python3.*pybind11" <<<"$pip_log" || true

# shellcheck disable=SC1091
source scripts/env.sh

echo "== core (CMake: tests + Python module)"
cmake -S core -B build/core -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="$DELTA_VENV/bin/python" >/dev/null
cmake --build build/core -j"$(nproc)"

if compgen -G "ros2_ws/src/*/package.xml" >/dev/null; then
  echo "== ros2_ws (colcon)"
  (cd ros2_ws && colcon build --symlink-install --event-handlers console_cohesion- \
     --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="$DELTA_VENV/bin/python")
else
  echo "== ros2_ws: no packages yet (Milestone 4), skipped"
fi

echo "setup done. Next: ./run_tests.sh"
