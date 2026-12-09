#!/bin/bash
# Compiles the real planner sources against the stubs in tests/stubs and runs the
# unit checks and the offline closed-loop surrogate. No CARLA needed.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
src="${PLANNER_SRC:-$here/../project/starter_files}"
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT
CXX="${CXX:-c++}"
flags=(-std=c++14 -O2 -Wall -Wextra -I"$here/stubs" -I"$src" -isystem "$src/eigen-3.3.7")

for f in behavior_planner_FSM motion_planner cubic_spiral spiral_base integral \
         spiral_equations cost_functions utils velocity_profile_generator; do
  "$CXX" "${flags[@]}" -w -c "$src/$f.cpp" -o "$build/$f.o"
done
for t in ${TESTS:-test_planner closed_loop_sim}; do
  "$CXX" "${flags[@]}" -w "$here/$t.cpp" "$build"/*.o -o "$build/$t.bin"
done
for t in ${TESTS:-test_planner closed_loop_sim}; do
  echo "===== $t ====="
  "$build/$t.bin"
done
