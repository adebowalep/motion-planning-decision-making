#!/bin/bash
# Udacity VM helper. Usage: tools/vm.sh check | build | run | stop
# Telemetry run: RUN_DIR=~/runs/r1 tools/vm.sh run
set -euo pipefail
project="$(cd "$(dirname "$0")/../project" && pwd)"

case "${1:-}" in
  check)
    ls -d /opt/carla-simulator /opt/carla-source
    python3 --version; g++ --version | head -1; cmake --version | head -1
    python3 -c "import carla, pygame, websocket, numpy; print('python modules ok')" || true
    ls /usr/lib/libuWS.so /usr/lib64/libuWS.so 2>/dev/null ||
      echo "uWebSockets missing: cd project && ./install-ubuntu.sh"
    ;;
  build)
    cd "$project/starter_files"
    cmake .
    make -j"$(nproc)"
    ;;
  run)
    cd "$project"
    # RUN_DIR=<dir> turns on telemetry: planner.jsonl and client.jsonl are written there.
    if [ -n "${RUN_DIR:-}" ]; then
      mkdir -p "$RUN_DIR"
      export TELEMETRY_DIR="$RUN_DIR" PLANNER_TELEMETRY="$RUN_DIR/planner.jsonl"
      echo "Telemetry -> $RUN_DIR"
    fi
    pkill -x spiral_planner || true   # a stale server keeps port 4567 and old state
    if ! pgrep -f CarlaUE4 >/dev/null; then
      bash ./run_carla.sh
      echo "Waiting 20 s for CARLA to start..."
      sleep 20
    fi
    bash ./run_main.sh
    ;;
  stop)
    pkill -x spiral_planner || true
    pkill -f CarlaUE4 || true
    ;;
  *)
    echo "Usage: $0 check | build | run | stop"; exit 1 ;;
esac
