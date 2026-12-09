# Motion Planning and Decision Making for Autonomous Vehicles

[![CI](https://github.com/adebowalep/motion-planning-decision-making/actions/workflows/ci.yml/badge.svg?branch=final-carla-validation-and-portfolio)](https://github.com/adebowalep/motion-planning-decision-making/actions/workflows/ci.yml)
![C++14](https://img.shields.io/badge/C%2B%2B-14-00599C?logo=c%2B%2B&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3.8-3776AB?logo=python&logoColor=white)
![CARLA 0.9.9](https://img.shields.io/badge/CARLA-0.9.9-1f6feb)
![CMake](https://img.shields.io/badge/build-CMake-064F8C?logo=cmake&logoColor=white)
[![Licence: see attribution](https://img.shields.io/badge/licence-see%20ATTRIBUTION-lightgrey)](docs/ATTRIBUTION.md)

A C++ behaviour and motion planner for a simulated car in CARLA: it follows its
lane, swerves around parked cars, stops at junctions for five seconds, and drives
on. Built for the Udacity *Self-Driving Car Engineer* course on top of
[udacity/nd013-c5-planning-starter](https://github.com/udacity/nd013-c5-planning-starter)
(commit `52d356c`); see [what is and is not original](docs/ATTRIBUTION.md).

> **Status:** the planner completes 7 junction stops over 672 m of Town03 and then
> deadlocks at the end of the route; this is documented under
> [known failure](docs/SIMULATOR_EVALUATION.md#known-failure-stall-after-the-last-junction).
> The repository is private pending a licence check, see
> [attribution](docs/ATTRIBUTION.md).

## Demo

[![Highlights from a CARLA run: click to play](docs/assets/video/thumbnail.png)](docs/assets/video/highlight.mp4)

*Click to play (100 s, MP4, 34 MB, cut from one real screen recording of run 2).
Blue lines are collision-free candidate paths, green is the selected path, the
olive line is the trajectory being followed. The clips are not edited beyond
cropping, captions and a timestamp showing where each cut sits in the original
recording.* A 25 s preview: [GIF](docs/assets/video/highlight_preview.gif). Full
recording and its limits are described in
[SIMULATOR_EVALUATION.md](docs/SIMULATOR_EVALUATION.md#recording-limitations).
The full 96 MB recording is on branch `evidence-run2-video`.

| | | |
|---|---|---|
| ![](docs/assets/run2_candidates.png) | ![](docs/assets/run2_turn.png) | ![](docs/assets/run2_junction_paths.png) |
| Candidate paths at a junction with lights ahead | Turning at a junction exit | Candidate paths across a junction |

Earlier screenshots from the first run, including the avoidance of the parked
cars, are in [docs/evidence](docs/evidence).

## Highlights

- Behaviour planner: a three-state machine (`FOLLOW_LANE`, `DECEL_TO_STOP`,
  `STOPPED`) with a distance-based stop test, written for a car that is
  teleported and so always reports zero speed.
- Motion planner: seven cubic-spiral candidate paths per cycle, 20 points each,
  velocity profile per path, collision check with a circle model, lowest-cost
  selection.
- About 885 unit checks and a closed-loop surrogate simulation that run without CARLA,
  also in GitHub Actions.
- Telemetry and analysis tools that turn a CARLA run into a measured summary.

## Results

Measured on the Udacity VM (CARLA 0.9.9, Town03) in two runs of the same build;
full table, caveats and raw data in [SIMULATOR_EVALUATION.md](docs/SIMULATOR_EVALUATION.md).

| Metric | Run 1 | Run 2 |
|---|---|---|
| Distance driven before the final stall | 671.9 m | 671.8 m |
| Junction stops completed (no junction stopped twice) | 7 | 7 |
| Planner `STOPPED` hold, wall clock | 5.06 to 5.27 s | 5.03 to 5.40 s |
| Car at rest during each stop | 3.40 to 4.07 s | 3.21 to 4.06 s |
| Parked cars passed (estimated clearance) | 3 of 3 (1.9 to 2.3 m) | 3 of 3 (1.9 to 2.3 m) |
| Collision-sensor events | 0 | 0 |
| Lane-invasion events | 13 | 13 |
| Planner compute time per cycle, mean / p95 | 0.16 / 0.30 ms | 0.18 / 0.30 ms |

Read this table with its caveats:

- The car is teleported with physics off, so zero collision events is not proof
  of clearance and speeds are commanded, not measured.
- In both runs the planner held `STOPPED` for 5 s but the car was at rest for
  only 3.2 to 4.1 s, because the stop timer started when the end of the planned
  buffer reached the stop point, before the car did. The timer now starts when
  the car itself arrives (unit-tested and surrogate-tested, **not yet re-run in
  CARLA**).
- Both runs end in the same deadlock: after junction 172 the planner cannot find
  a path to a goal behind and to the left of the car.

## Architecture

```
simulatorAPI.py (CARLA client)            C++ server (starter_files/spiral_planner)
  road waypoint 8 m ahead,    -- websocket -->  Behavior planner (FSM): where to go, how fast
  junction flag, obstacle x/y/yaw               Motion planner: 7 cubic spirals to offset goals
  teleports the car along     <-- websocket --  Velocity profile for each spiral
  the returned trajectory                       Collision + centre-line cost: pick one
```

Mermaid diagrams of the system, the state machine and the motion pipeline are in
[docs/architecture](docs/architecture/README.md). The car is teleported (physics
is off), so there is no motion controller.

## How it works

### Behaviour planner

| State | Goal | Leaves when | Next |
|---|---|---|---|
| `FOLLOW_LANE` | waypoint ahead, speed 3 m/s along road heading | goal is in a new junction | `DECEL_TO_STOP` |
| `DECEL_TO_STOP` | 0.5 m behind that waypoint, speed 0, held fixed | distance to goal ≤ 0.8 m | `STOPPED` |
| `STOPPED` | same goal | ≥ 5 s and light is not red | `FOLLOW_LANE` |

- **Distance, not speed, triggers the stop.** A teleported car reports zero
  speed, so a speed test would pass immediately, far from the stop line.
- **Lookahead:** stopping distance `d = v² / (2a)`, clamped to 8–20 m. The C++
  function runs every cycle, but at the 3 m/s limit the stopping distance is 3 m,
  so the result is always the 8 m minimum. The client separately places its goal
  waypoint 8 m ahead of the end of the buffer.
- **Timer:** wall clock, recorded once on entering `STOPPED`.
- **One stop per junction:** `simulatorAPI.py` remembers the last junction id.
- **"Safe to resume"** means only that 5 s passed and no red light is reported.
  There is no cross-traffic or gap assessment. The simulator also turns a red
  light green when the car is waiting at it.


## Mathematics

### Why cubic spirals

| Method | What it is | Trade-off here |
|---|---|---|
| Cubic spline | piecewise cubic `y(x)` or `x(s), y(s)` through points | cheap, but curvature is not directly controlled |
| Minimum-jerk trajectory | quintic polynomials in time | smooth position and timing, but curvature must be checked afterwards |
| Cubic spiral | curvature is a cubic in arc length, `κ(s) = a + bs + cs² + ds³` | heading and curvature are continuous and set at both ends |

Steering angle follows curvature, so shaping curvature directly gives paths a
car can follow. The cost is that x and y have no closed form: the supplied
solver integrates them numerically and uses Newton iterations to hit the goal.

A **path** is geometry only (x, y, heading). A **trajectory** is that path with
a speed at every point.

### Path count and sampling

- **Goals:** `offset_i = (i − 3) × 1.0 m` along `yaw + π/2`, same heading as the
  main goal. Seven goals cover ±3 m. In the offline surrogate five behaved the
  same; seven keeps more alternatives when something blocks the lane. No road
  edge or oncoming-lane check exists, so this is obstacle avoidance, **not** a
  road-legal lane-change planner.
- **20 points per spiral:** about 0.4 m spacing on an 8 m path (1.05 m on 20 m),
  small compared with the 1.5 m collision circles. It also sets the stop
  threshold `2 × 8 / 20 = 0.8 m`. Surrogate results with 10 and 40 points also
  passed; 10 gave less clearance (+0.24 m against +0.34 m).
- A spiral is dropped if the solver fails or its end misses the goal by 0.1 m.

### Velocity profiles

From `v_f² = v_i² + 2aΔs`:

- distance to change speed: `d = (v_f² − v_i²) / (2a)` (`a < 0` when braking)
- speed after a distance: `v_f = √(v_i² + 2ad)`, 0 if the root argument is ≤ 0

**Nominal:** accelerate or brake at 1.5 m/s² to the target, then hold it.
**Decel to stop:** slow to 1 m/s, creep, then brake to 0 at the end. If the path
is too short to stop at 1.5 m/s², brake harder at the constant rate that reaches
zero at the end.

![Velocity profiles](docs/velocity_profiles.png)

*Source: the real C++ profile functions, straight 8 m path, 20 samples (`docs/plot_profiles.py`).*

Inputs: straight 8 m path, 20 samples. Regenerate with
`docs/make_profile_plots.sh`. In the simulator each profile is also drawn as
line height above the road.

### Collision checking and cost

- Car and obstacles are each three circles of radius 1.5 m at −1, +1, +3 m
  along their heading: `x_c = x + offset·cos(yaw)`, `y_c = y + offset·sin(yaw)`.
- Collision when centre distance < sum of radii (3 m).
- **Lowest cost wins:**
  - colliding path: infinite cost, so it can never beat a free one
  - `logistic(distance from path end to main goal)`, 0 to 1: prefers the centre
  - up to 0.2 extra when the gap to an obstacle is under 1 m
- **All paths colliding or invalid:** the car waits at the end of the trajectory
  it already had.


## Testing

Three kinds of evidence, kept apart on purpose.

**1. Unit tests** (no CARLA; `tests/test_planner.cpp`, stand-in headers in
`tests/stubs`; also run in CI):

```bash
tests/run_tests.sh
```

About 885 checks, 0 failures (the count varies by one or two with timing): FSM transitions, goal retention, the 0.8 m boundary, a
5 s stop with continuous updates, red-light hold, symmetric offsets at five
headings, spiral validity, profile limits, circle placement and clearance,
centre preference, empty, failed and all-colliding candidates, obstacle
headings, hold-position fallbacks.

**2. Surrogate simulation** (`tests/closed_loop_sim.cpp`: a C++ port of the
client's movement and junction logic on an ideal straight road, calling the real
`path_planner()`). It is **not** CARLA.

| Scenario | Result |
|---|---|
| Unobstructed, heading 0 | 135 m, 0.00 m off centre |
| Three parked cars, headings 0, 45, 90, 180, 270 (obstacle yaw sent) | all passed, smallest circle gap +0.34 m (also in true geometry), up to 2.28 m off centre |
| Two junctions | 2 stops, 5.45 s entry to resume (includes the car's arrival), within 0.01 m of the junction entry |
| Cars and junctions, heading 180 | all passed, 2 stops, 5.45 s |
| `LEGACY`, no yaw sent, heading 180 | passes by the planner's own model, but **-0.16 m** in true geometry |
| `LEGACY`, no yaw sent, heading 90 | stops safely and never passes (1311 hold cycles) |

The `LEGACY` rows document the behaviour before the obstacle heading was sent;
see [HEADING_FAILURE_INVESTIGATION.md](docs/HEADING_FAILURE_INVESTIGATION.md).

**3. CARLA runs** (the Udacity VM): the two runs in
[reports/carla](reports/carla), analysed by `tools/analyze_run.py`
(`python3 tests/test_analyze_run.py` checks the analyser against a synthetic run
with known answers).

[RUBRIC_COMPLIANCE.md](docs/RUBRIC_COMPLIANCE.md) maps each rubric criterion to
the evidence that supports it and says which are only implemented, not verified.

## Reproducibility

The environment that produced these results (Ubuntu 20.04, CARLA 0.9.9 `baf43b07`,
g++ 9.4, CMake 3.16, Boost 1.71, Python 3.8) is recorded in
[ENVIRONMENT_REPRODUCIBILITY.md](docs/ENVIRONMENT_REPRODUCIBILITY.md), with the
raw snapshot in `reports/environment/`. To run on the VM:

```bash
tools/vm.sh check
```
```bash
tools/vm.sh build
```
```bash
RUN_DIR=~/runs/r1 tools/vm.sh run
```
```bash
python3 tools/analyze_run.py ~/runs/r1
```

If uWebSockets is reported missing, read and then run
`cd project && ./install-ubuntu.sh`. Keep the VM's installed CARLA; do not
upgrade it. `tools/vm.sh stop` stops CARLA and the planner.

## Challenges and fixes beyond the course `TODO`s

| Problem | Fix |
|---|---|
| All paths colliding → `spirals_x[-1]`, undefined behaviour | hold position (`main.cpp`) |
| Planner started from the car's heading, but plans from the end of the buffer: 0 of 7 spirals after a stop in a turn | heading taken from the last two buffered points; regression test `test_heading_mid_turn` |
| Obstacle heading assumed 0, so a road along y made every path collide, and a road along x at 180° was modelled 2 m out | client sends `obst_yaw`, planner uses it; tests and surrogate cases for five headings |
| CARLA call timed out at 2 s while spawning vehicles | `client.set_timeout(30.0)` |
| Client crash (`IndexError`) drawing spirals while the list changed | draw from a snapshot |
| Short stopping path: wrong sign gave all-zero speeds; zero start speed gave infinite timestamps | rewrote `decelerate_trajectory` |
| Spiral vector allocated and never freed | local variable |
| Required stop was 1 s | `P_REQ_STOPPED_TIME 5.0` |

## Limitations

- **Deadlock at the end of the route** in both CARLA runs (see Results).
- **Stop duration:** fixed in code so the 5 s starts when the car arrives, but not yet re-measured in CARLA (see Results).
- Obstacle heading is the spawn heading; static obstacles only; no prediction,
  no car following (`FOLLOW_VEHICLE` was deliberately not attempted).
- Circle offsets are not centred on the car, which adds margin in front.
- The stop point is an 8 m waypoint, not the real stop line.
- Red lights are not exercised: the client turns red to green while waiting. The
  starter also compares strings with `is` in `simulatorAPI.py`.
- No road-boundary or oncoming-lane check on offset paths; the car crosses lane
  lines (13 events per run). This is obstacle avoidance, not a lane-change planner.
- "Safe to resume" means 5 s elapsed and no red light; there is no cross-traffic check.
- Not a safety-validated system. It is a coursework planner evaluated in a
  simulator with teleported physics.

## Repository map

| Path | Contents |
|---|---|
| `project/` | Udacity starter with the completed planner (`starter_files/`) and client (`simulatorAPI.py`) |
| `tests/` | unit tests, surrogate simulation, CARLA stand-in headers, analyser test |
| `tools/` | VM helper, environment capture, run analysis and plotting, recorder, highlight cutter |
| `reports/` | raw CARLA telemetry and the environment snapshot |
| `docs/` | evaluation, rubric, investigation, architecture, attribution, audit, review |
| `docs/evidence`, `evidence-raw/` | screenshots and the first run's recording (on `main`) |

## Attribution, ownership and AI assistance

The planning framework, simulator client and project brief are Udacity's. The
completed `TODO`s, the fixes above, the tests, tools and documentation are the
work of the repository owner, Suleiman Adebowale Ojo, who also ran everything on
the Udacity VM and decides what is published. An AI coding assistant (Claude,
via Claude Code) helped write code, tests and documents; commits are authored by
the owner and the assistant is not a contributor. Every simulator number here
was measured on the VM; the documents say which results are measured, surrogate
or analytical. Licence and third-party details: [ATTRIBUTION.md](docs/ATTRIBUTION.md).
Assessment of the portfolio value and open risks:
[PORTFOLIO_REVIEW.md](docs/PORTFOLIO_REVIEW.md).
