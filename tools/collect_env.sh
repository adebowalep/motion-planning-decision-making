#!/bin/bash
# Records the software environment of a working run into reports/environment/.
# Read-only: it installs and changes nothing. Environment variables are taken
# from a short allow-list, and the host name, user name and addresses are not
# recorded, so nothing secret or machine-specific is written.
# Usage: tools/collect_env.sh [output-dir]
set -u
root="$(cd "$(dirname "$0")/.." && pwd)"
out="${1:-$root/reports/environment}"
mkdir -p "$out"
f="$out/environment.txt"
sec() { printf '\n## %s\n' "$1"; }
{
  echo "# Environment snapshot"
  echo "collected_utc: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  sec "Git"
  git -C "$root" rev-parse HEAD 2>&1; git -C "$root" status -sb 2>&1 | head -5
  sec "Operating system"
  (lsb_release -a 2>/dev/null || grep -E '^(NAME|VERSION)=' /etc/os-release); uname -srm
  sec "CPU / memory / GPU"
  lscpu 2>/dev/null | grep -E 'Model name|^CPU\(s\)'; free -h 2>/dev/null | head -2
  (nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv 2>/dev/null || lspci 2>/dev/null | grep -iE 'vga|3d|display' || echo "no GPU info")
  sec "Toolchain"
  python3 --version 2>&1; g++ --version 2>&1 | head -1; gcc --version 2>&1 | head -1
  cmake --version 2>&1 | head -1; make --version 2>&1 | head -1
  sec "CARLA"
  ls -d /opt/carla-simulator /opt/carla-source 2>&1
  cat /opt/carla-simulator/VERSION 2>/dev/null
  ls /opt/carla-simulator 2>/dev/null | head -20
  python3 - <<'PY' 2>&1
import carla
print("carla python module:", carla.__file__)
try:
    c = carla.Client('127.0.0.1', 2000); c.set_timeout(10.0)
    print("carla client version:", c.get_client_version())
    print("carla server version:", c.get_server_version())
    w = c.get_world()
    print("active map:", w.get_map().name)
    print("actors:", {k: len(w.get_actors().filter(k)) for k in ('vehicle.*', 'traffic.traffic_light*', 'sensor.*')})
    print("settings:", w.get_settings())
except Exception as e:
    print("could not query a running CARLA server:", e)
PY
  sec "Python packages"
  python3 -m pip freeze 2>/dev/null
  sec "C++ libraries"
  ls -l /usr/lib/libuWS.so /usr/lib64/libuWS.so /usr/local/lib/libuWS.so 2>&1 | grep -v 'No such'
  dpkg -l 2>/dev/null | awk '/^ii/ && ($2 ~ /^(libuv1|libssl-dev|zlib1g-dev|libssl1|libboost|cmake|build-essential)/){print $2, $3}'
  echo "Eigen (vendored): $(grep -m1 -E 'EIGEN_(WORLD|MAJOR)_VERSION' "$root/project/starter_files/eigen-3.3.7/Eigen/src/Core/util/Macros.h" 2>/dev/null)"
  sec "Environment variables (allow-list)"
  for v in PATH PYTHONPATH LD_LIBRARY_PATH SDL_VIDEODRIVER DISPLAY CARLA_ROOT UE4_ROOT TELEMETRY_DIR PLANNER_TELEMETRY; do
    printf '%s=%s\n' "$v" "${!v-<unset>}"
  done
  sec "Launch and build commands"
  echo "simulator : cd project && bash run_carla.sh   (SDL_VIDEODRIVER=offscreen /opt/carla-simulator/CarlaUE4.sh -opengl)"
  echo "planner   : tools/vm.sh build   (cmake . && make -j\$(nproc) in project/starter_files)"
  echo "run       : bash project/run_main.sh   (spiral_planner & ; python3 simulatorAPI.py)"
  sec "Running processes of interest"
  ps -eo pid,etime,comm | grep -E 'CarlaUE4|spiral_planner|python3' | grep -v grep
} > "$f" 2>&1
echo "wrote $f"
