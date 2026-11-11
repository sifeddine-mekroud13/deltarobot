#!/usr/bin/env bash
# Starts the cell: the ROS 2 launch (sim, perception, motion, recorder, camera window), every node in its own
# process on the sim's /clock. Options, defaults and outputs: RUNNING_guide.md, or ./run_demo.sh --help.
#   ./run_demo.sh [option=value ...]            ros2 launch delta_bringup sim.launch.py options:="..."
#   ./run_demo.sh --no-ros [option=value ...]   the same cell without ROS (python -m delta_sim_py.demo)
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh
[ -f "$DELTA_BUILD/core/test_core" ] && [ -d ros2_ws/install/delta_bringup ] || ./setup.sh
# shellcheck disable=SC1091
source scripts/env.sh

for a in "$@"; do
  case "$a" in --help|-h|help) exec python -m delta_sim_py.demo --help ;; esac
done
if [ "${1:-}" = "--no-ros" ]; then
  shift
  exec python -m delta_sim_py.demo "$@"
fi
# check the options before starting anything (an unknown option stops here, with the same message)
python -c 'import sys; from delta_sim_py import config as C
try: C.resolve(sys.argv[1:])
except (C.OptionError, OSError) as e: sys.exit(f"error: {e}")' "$@"
if [ $# -eq 0 ]; then
  exec ros2 launch delta_bringup sim.launch.py
fi
exec ros2 launch delta_bringup sim.launch.py options:="$(printf '%q ' "$@")"
