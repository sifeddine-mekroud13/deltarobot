#!/usr/bin/env bash
# Runs every test of every milestone and prints a pass/fail summary. Exit code 0 only if all pass.
#   ./run_tests.sh            all suites
#   ./run_tests.sh -k NAME    only the suites whose name contains NAME
set -o pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"
# shellcheck disable=SC1091
source scripts/env.sh
[ -f "$DELTA_BUILD/core/test_core" ] || ./setup.sh

FILTER=""
[ "${1:-}" = "-k" ] && FILTER="${2:-}"
LOG="$ROOT/results/tests"; mkdir -p "$LOG"
names=(); status=()

suite() {   # suite NAME COMMAND...
  local name="$1"; shift
  [[ -n "$FILTER" && "$name" != *"$FILTER"* ]] && return
  printf '%-28s ' "$name"
  if "$@" >"$LOG/$name.log" 2>&1; then echo PASS; status+=(PASS); else echo "FAIL (see results/tests/$name.log)"; status+=(FAIL); fi
  names+=("$name")
}

PYTEST=(python -m pytest -q -p no:cacheprovider)
suite m0_core_ctest      ctest --test-dir build/core --output-on-failure -R "^(test_core|test_core_original)$"
suite m0_analysis        bash -c "cd analysis && ${PYTEST[*]} test_kinematics.py test_dynamics.py"
suite m0_setup           "${PYTEST[@]}" sim/tests/test_m0_setup.py
suite m1_core_float      ctest --test-dir build/core --output-on-failure -R "^float_build$"
suite m1_plan_cycle      "${PYTEST[@]}" sim/tests/test_m1_plan_cycle.py
suite m2_core_mcu_dyn    ctest --test-dir build/core --output-on-failure -R "^(test_mcu|test_dynamics)$"
suite m2_stepper_mcu     "${PYTEST[@]}" sim/tests/test_m2_stepper_mcu.py
suite m3_core_cell_io    ctest --test-dir build/core --output-on-failure -R "^test_cell_io$"
suite m3_cell            "${PYTEST[@]}" sim/tests/test_m3_cell.py
suite m3_100_caps        python sim/tools/report_m3.py --check --out results/tests/m3
suite m4_ros_nodes       "${PYTEST[@]}" sim/tests/test_m4_ros.py
suite m4_100_caps        python sim/tools/report_m4.py --check --out results/tests/m4

echo "----"
fail=0
for i in "${!names[@]}"; do [ "${status[$i]}" = FAIL ] && fail=$((fail + 1)); done
echo "${#names[@]} suites, $(( ${#names[@]} - fail )) passed, $fail failed"
[ "$fail" -eq 0 ]
