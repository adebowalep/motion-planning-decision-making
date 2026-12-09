# Attribution and licensing

## Where this project comes from

This repository started from Udacity's **Self-Driving Car Engineer** starter
project, `udacity/nd013-c5-planning-starter`, at commit `52d356c`. Udacity wrote
the CARLA client, the C++ planner framework, the spiral solver, the
WebSocket server and the project structure. The student task was to complete the
marked `TODO` sections. This repository does not claim to have created the
framework.

Owner of this repository: Suleiman Adebowale Ojo.

## What came from where

Compared file by file against `52d356c` (git blob hashes, run on 2026-12-09):

| Category | Files | How it differs from the starter |
|---|---|---|
| Unchanged starter files | 1,613 files, including the vendored Eigen 3.3.7, the spiral solver (`cubic_spiral.*`, `spiral_*`, `integral.*`), `utils`, `structs.h`, `json.hpp`, `cserver_dir`, `manual_control.py`, run scripts | identical |
| Course `TODO`s completed | `behavior_planner_FSM.cpp`, `motion_planner.cpp`, `cost_functions.cpp`, `velocity_profile_generator.cpp`, `planning_params.h` | the marked sections filled in |
| Engineering changes beyond the `TODO`s | `main.cpp`, `simulatorAPI.py`, `behavior_planner_FSM.h`, plus extra fixes inside the files above | see [the fix table in the README](../README.md) and `git log` |
| Added by this project | `tests/` (unit checks, closed-loop surrogate, CARLA stand-in headers), `tools/`, `docs/`, `reports/`, `.github/workflows/ci.yml`, `evidence-raw/` | not in the starter |

Lines changed in modified files (added/removed, `diff` against the starter):

| File | Added | Removed |
|---|---|---|
| `main.cpp` | 141 | 23 |
| `simulatorAPI.py` | 80 | 18 |
| `velocity_profile_generator.cpp` | 54 | 118 |
| `cost_functions.cpp` | 29 | 7 |
| `behavior_planner_FSM.cpp` | 20 | 16 |
| `motion_planner.cpp` | 12 | 7 |
| `planning_params.h` | 9 | 4 |
| `behavior_planner_FSM.h` | 9 | 0 |

The starter's own `.github/workflows/manual.yml` is not carried over.

## Who did what

- **Udacity:** framework, simulator client, spiral solver, project brief, rubric.
- **Project owner (Suleiman Adebowale Ojo):** the assignment, the decision to
  extend it, the choice of what to measure, running and checking everything on
  the Udacity lab VM, and all publication decisions.
- **AI coding assistants (Claude, via Claude Code):** used for implementation
  help on the `TODO`s and later extensions, for writing tests, the surrogate
  simulator, the telemetry and analysis tools, the CI workflow and the
  documentation. Commits are authored by the project owner; the assistant is
  not listed as a contributor. Every simulator claim in this repository comes
  from a run on the lab VM, and the documents say which numbers are measured and
  which are surrogate or analytical.

## Licence status (unresolved)

`LICENSE.md` is Udacity's licence for its educational content. It grants use
under **Creative Commons Attribution-NonCommercial-NoDerivs** terms and lists
uses it treats as non-commercial exceptions. Two consequences matter here:

1. **NoDerivs.** This repository is a derivative of that content. The licence
   as written does not clearly allow sharing derivatives, so **the repository
   should stay private** until Udacity's terms are confirmed. It was not made
   public, and no release or externally hosted video was published.
2. **Portfolio use.** Showing the work to an employer privately (for example, as
   a screen share or a private invitation to the repository) is a different
   question from publishing it, and is also not answered by the licence text.
   Treat this as a question for Udacity before any public release.

The author is not a lawyer and this is not legal advice. Until it is resolved,
the safest portfolio route is a public repository that contains **only
original work** (for example `tests/`, `tools/`, the analysis and the write-ups)
and links to the private course code on request.

## Third-party components

| Component | Where | Licence | Note |
|---|---|---|---|
| Eigen 3.3.7 | `project/starter_files/eigen-3.3.7/` | MPL-2.0 (with parts under BSD, LGPL, GPL; see `COPYING.*`) | vendored by the starter, unchanged |
| nlohmann/json 3.0.0 | `project/starter_files/json.hpp`, `project/cserver_dir/json.hpp` | MIT | vendored by the starter |
| uWebSockets (`e94b6e1`) | installed on the VM, not in the repository | Zlib-style | built by `project/install-ubuntu.sh` |
| CARLA 0.9.9 (`baf43b07`) | installed on the VM, not in the repository | MIT (code), CC-BY (assets) | CARLA's town and vehicle assets appear in screenshots and video |
| Boost 1.71, OpenSSL, libuv, zlib | system packages | various permissive | not redistributed |
| pygame, websocket-client, NumPy | Python packages | LGPL, Apache-2.0, BSD | not redistributed |

Screenshots and video show the CARLA simulator and its assets. CARLA's licence
requires crediting the CARLA project; credit is given here.

## Repository hygiene

A search of the tracked files and the telemetry for tokens, passwords and keys
found none (see `docs/PORTFOLIO_REVIEW.md` for the command). Telemetry files
contain simulation coordinates only. The environment snapshot records an
allow-list of variables and no host name or addresses.
