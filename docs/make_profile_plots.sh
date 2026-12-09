#!/bin/bash
# Regenerates docs/velocity_profiles.png from the real velocity generator.
set -euo pipefail
docs="$(cd "$(dirname "$0")" && pwd)"
src="$docs/../project/starter_files"
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT
"${CXX:-c++}" -std=c++14 -O2 -w -I"$docs/../tests/stubs" -I"$src" \
  "$docs/dump_profiles.cpp" "$src/velocity_profile_generator.cpp" "$src/utils.cpp" \
  -o "$build/dump"
"$build/dump" > "$build/profiles.csv"
python3 "$docs/plot_profiles.py" "$build/profiles.csv" "$docs/velocity_profiles.png"
