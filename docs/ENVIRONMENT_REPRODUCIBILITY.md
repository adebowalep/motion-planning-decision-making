# Environment and reproducibility

Recorded from the working Udacity lab VM on 2026-12-09 by
`tools/collect_env.sh` before any dependency was changed. The full output is
[`reports/environment/environment.txt`](../reports/environment/environment.txt).
Nothing was upgraded or reinstalled during this work.

## The environment that produced the results

| Item | Value |
|---|---|
| OS | Ubuntu 20.04.6 LTS, kernel 5.15.0-1047-aws, x86_64 |
| Hardware | 4 vCPU Intel Xeon Platinum 8259CL @ 2.5 GHz, 15 GiB RAM, NVIDIA Tesla T4 (driver 535.104.12) |
| CARLA | 0.9.9, build `baf43b07` (client and server identical), installed in `/opt/carla-simulator`, source in `/opt/carla-source` |
| CARLA Python API | `carla-0.9.9-py3.7-linux-x86_64.egg` used from Python 3.8.10 |
| Map | Town03 |
| Compiler | g++ 9.4.0 (Ubuntu 9.4.0-1ubuntu1~20.04.2), C++14 |
| Build | CMake 3.16.3, GNU Make 4.2.1 |
| C++ libraries | Boost 1.71.0, libuv 1.34.2, OpenSSL 1.1.1f, zlib 1.2.11, uWebSockets (`libuWS.so`, built at commit `e94b6e1` by `project/install-ubuntu.sh`), vendored Eigen 3.3.7, nlohmann/json 3.0.0 |
| Python packages | pygame 2.5.2, websocket-client 1.6.4, numpy 1.24.4, carla 0.9.9 |
| Display | the simulator runs a pygame window on the desktop (`DISPLAY=:1`); CARLA itself is started with `SDL_VIDEODRIVER=offscreen -opengl` |

World settings during the runs: `synchronous_mode=False, no_rendering_mode=False`.
The client sets `client.set_timeout(30.0)` (the starter used 2 s, which timed out
while spawning vehicles).

## Commands

```bash
# 1. clone and build the planner (on the VM)
git clone <repository> && cd motion-planning-decision-making
tools/vm.sh check      # lists what is installed, installs nothing
tools/vm.sh build      # cmake . && make in project/starter_files

# 2. record the environment (read-only)
tools/collect_env.sh   # writes reports/environment/environment.txt

# 3. start CARLA and the planner, with telemetry
RUN_DIR=~/runs/r1 tools/vm.sh run
#   runs: bash project/run_carla.sh      (CARLA, offscreen SDL)
#         project/starter_files/spiral_planner &   (C++ planner, port 4567)
#         python3 project/simulatorAPI.py           (client, pygame window)

# 4. analyse
python3 tools/analyze_run.py ~/runs/r1
python3 tools/plot_run.py    ~/runs/r1 overview.png
```

CARLA takes about 20 s to become responsive after launch. On a fresh CARLA the
client sometimes exits with "good bye" before the server answers; stopping CARLA
(`tools/vm.sh stop`), starting it again and waiting before running fixed it each
time.

## Without the lab

The planner and its tests build without CARLA, against small stand-in headers:

```bash
tests/run_tests.sh              # unit checks + closed-loop surrogate
python3 tests/test_analyze_run.py
```

GitHub Actions runs the same commands (`.github/workflows/ci.yml`) on
`ubuntu-latest` with g++ and Python 3.10. CARLA is not installed there.

## What is preserved, and what is not

Preserved in the repository: the environment snapshot, the exact build and run
commands, raw telemetry and logs of each CARLA run, the recordings (see
`evidence-raw/` and the README), and the scripts that produced every number.

Not preserved, and why: the CARLA installation itself (large, and its licence and
the lab's terms govern redistribution), the VM image, and the uWebSockets build.
To rebuild the lab elsewhere, install CARLA 0.9.9 and run
`project/install-ubuntu.sh` after reading it. The installer pins uWebSockets
`e94b6e1`; the CARLA, Boost and compiler versions above are the combination
that is known to work.

## Checks that you can repeat

| Check | Command | Expected |
|---|---|---|
| Planner builds | `tools/vm.sh build` | `Built target spiral_planner` (compiler warnings from Boost headers are normal) |
| Offline tests | `tests/run_tests.sh` | `N checks, 0 failures`, then six or more `PASS` lines |
| Analyser | `python3 tests/test_analyze_run.py` | `analysis checks passed` |
