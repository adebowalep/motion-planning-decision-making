# Motion Planning and Decision Making for Autonomous Vehicles

Udacity Self-Driving Car Engineer project, built on
[udacity/nd013-c5-planning-starter](https://github.com/udacity/nd013-c5-planning-starter)
(commit `52d356c`).

The simulated car follows its lane, steers around parked vehicles that intrude
into the lane, stops for five seconds at intersections and then drives on.

## 1. Architecture

```
simulatorAPI.py (CARLA client)            C++ server (starter_files/spiral_planner)
  road waypoint 8 m ahead,    -- websocket -->  Behavior planner (FSM): where to go, how fast
  junction flag, obstacle x/y                   Motion planner: 7 cubic spirals to offset goals
  teleports the car along     <-- websocket --  Velocity profile for each spiral
  the returned trajectory                       Collision + centre-line cost: pick one
```

The car is teleported (physics is off), so there is no motion controller.

## 2. Behavior planner

| State | Goal | Leaves when | Next |
|---|---|---|---|
| `FOLLOW_LANE` | waypoint ahead, speed 3 m/s along road heading | goal is in a new junction | `DECEL_TO_STOP` |
| `DECEL_TO_STOP` | 0.5 m behind that waypoint, speed 0, held fixed | distance to goal ≤ 0.8 m | `STOPPED` |
| `STOPPED` | same goal | ≥ 5 s and light is not red | `FOLLOW_LANE` |

- **Distance, not speed, triggers the stop.** A teleported car reports zero
  speed, so a speed test would pass immediately, far from the stop line.
- **Lookahead:** stopping distance `d = v² / (2a)`, clamped to 8–20 m. At run
  time the simulator computes its own lookahead in Python (always 8 m, because
  the teleported car has no velocity); the C++ function is not on that path.
- **Timer:** wall clock, recorded once on entering `STOPPED`.
- **One stop per junction:** `simulatorAPI.py` remembers the last junction id.
- **"Safe to resume"** means only that 5 s passed and no red light is reported.
  There is no cross-traffic or gap assessment. The simulator also turns a red
  light green when the car is waiting at it.

## 3. Why cubic spirals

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

## 4. Path count and sampling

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

## 5. Velocity profiles

From `v_f² = v_i² + 2aΔs`:

- distance to change speed: `d = (v_f² − v_i²) / (2a)` (`a < 0` when braking)
- speed after a distance: `v_f = √(v_i² + 2ad)`, 0 if the root argument is ≤ 0

**Nominal:** accelerate or brake at 1.5 m/s² to the target, then hold it.
**Decel to stop:** slow to 1 m/s, creep, then brake to 0 at the end. If the path
is too short to stop at 1.5 m/s², brake harder at the constant rate that reaches
zero at the end.

![Velocity profiles](docs/velocity_profiles.png)

Inputs: straight 8 m path, 20 samples. Regenerate with
`docs/make_profile_plots.sh`. In the simulator each profile is also drawn as
line height above the road.

## 6. Collision checking and cost

- Car and obstacles are each three circles of radius 1.5 m at −1, +1, +3 m
  along their heading: `x_c = x + offset·cos(yaw)`, `y_c = y + offset·sin(yaw)`.
- Collision when centre distance < sum of radii (3 m).
- **Lowest cost wins:**
  - colliding path: infinite cost, so it can never beat a free one
  - `logistic(distance from path end to main goal)`, 0 to 1: prefers the centre
  - up to 0.2 extra when the gap to an obstacle is under 1 m
- **All paths colliding or invalid:** the car waits at the end of the trajectory
  it already had.

## 7. Setup, build and run (Udacity VM)

```bash
tools/vm.sh check
```

If uWebSockets is reported missing:

```bash
cd project && ./install-ubuntu.sh && cd ..
```

```bash
tools/vm.sh build
```

```bash
tools/vm.sh run
```

```bash
tools/vm.sh stop
```

The equivalent manual steps are `project/run_carla.sh`, then `cmake . && make`
in `project/starter_files`, then `project/run_main.sh`.

Keep the VM's installed CARLA. The upstream instructions disagree on the version
(0.9.9.4 listed, 0.9.10-2 in the apt command, a py3.7 egg with Python 3.8), so
do not reinstall or upgrade. `rpclib/` and `libcarla-install/` are not needed:
the build uses `/opt/carla-source`.

### Publishing

Create an **empty** repository on GitHub, then push the commits one at a time:

```bash
tools/push_incremental.sh https://github.com/<you>/<repo>.git
```

## 8. Tests performed

Run on macOS with Apple clang, against small stand-in headers in `tests/stubs`
(**not** the real CARLA headers):

```bash
tests/run_tests.sh
```

**Unit checks: about 865, 0 failures** (the count varies slightly with timing). FSM transitions, goal retention,
zero-speed approach, 0.8 m boundary, 5.01 s stop with continuous updates, red
light hold, symmetric offsets at five headings, spiral validity at 8 and 20 m,
profile limits and edge cases, circle placement and clearance, centre
preference, empty, failed and all-colliding candidates.

**Closed-loop surrogate** (a C++ port of the Python movement and junction logic
on a straight road, calling the real `path_planner()`):

| Scenario | Result |
|---|---|
| Unobstructed | 135 m, 0.00 m off centre |
| Three parked cars, road heading 0° | passed all, smallest circle gap +0.34 m, up to 2.28 m off centre |
| Three parked cars, road heading 180° | passed all, smallest circle gap +0.42 m |
| Road heading 90° (safety only) | stopped before the obstacle, no overlap, never passed it |
| Two junctions | 2 stops, about 5.0 s, within 0.15 m of junction entry |
| Cars and junctions, heading 180° | all passed, 2 stops |

## 9. Simulator evidence

**Not yet collected.** The project has not been compiled against real CARLA or
run on the VM. Add screenshots of an avoidance, a stop and normal lane following
to `docs/` after running.

VM checklist:

- [ ] `tools/vm.sh build` finishes without errors
- [ ] Car follows the lane centre when clear (green path in the middle)
- [ ] Passes all three parked cars without touching (red = colliding paths)
- [ ] Stops at each intersection for 5 s, then continues
- [ ] Does not stop twice for the same intersection
- [ ] Terminal shows no repeated "holding position" messages

## 10. Fixes beyond the TODOs

| Problem in the starter | Fix |
|---|---|
| All paths colliding → `spirals_x[-1]`, undefined behaviour | hold position (`main.cpp`) |
| First cycle ignored the car's heading (assumed 0 rad) | use reported heading (`main.cpp`) |
| Repeated points → division by zero in Python | guard (`simulatorAPI.py`, one line) |
| Short stopping path: wrong sign gave all-zero speeds | rewritten `decelerate_trajectory` |
| Zero start speed gave infinite timestamps | same rewrite |
| Spiral vector allocated and never freed | local variable (`motion_planner.cpp`) |
| Required stop was set to 1 s | `P_REQ_STOPPED_TIME 5.0` |

## 11. Known limitations

- Obstacle headings are not sent to the planner (assumed 0). Accurate enough for
  the supplied road along the x axis; not in general.
- Circle offsets are not centred on the car; they add more margin in front.
- Static obstacles only. No prediction and no car following.
- The stop point comes from an 8 m waypoint, not a real stop line, so it may sit
  slightly inside or short of the junction.
- If a parked car blocked the stop point itself, the car could stay in
  `DECEL_TO_STOP`.
- No road-boundary check on offset paths.

## Rubric mapping

"Local" means checked by the tests above; every row still needs the VM run.

| Criterion | Implementation | Local evidence | Status |
|---|---|---|---|
| Lookahead distance | `get_look_ahead_distance` | unit: 8, 12, 20 m | Done; unused at run time |
| Goal behind stop point | `state_transition` | unit | Done |
| Zero speed at stop | `state_transition` | unit | Done |
| Nominal speed vector | `state_transition` | unit, four headings | Done |
| Same goal in `DECEL_TO_STOP` | `state_transition` | unit | Done |
| Distance instead of speed | `state_transition` | unit boundary, surrogate | Done |
| Move to `STOPPED` | `state_transition` | unit, surrogate | Done |
| Same goal in `STOPPED` | `state_transition` | unit | Done |
| Back to `FOLLOW_LANE` | `state_transition` | unit, surrogate | Done |
| Odd `P_NUM_PATHS` | `planning_params.h` (7) | unit | Done |
| Perpendicular direction | `generate_offset_goals` | unit | Done |
| Offset goal location | `generate_offset_goals` | unit | Done |
| Spiral sample count | `planning_params.h` (20) | surrogate sweep | Done |
| `calc_distance` | `velocity_profile_generator.cpp` | unit, plot | Done |
| `calc_final_speed` | `velocity_profile_generator.cpp` | unit, plot | Done |
| Circle placement | `collision_circles_cost_spiral` | unit | Done |
| Circle-obstacle distance | `collision_circles_cost_spiral` | unit, surrogate | Done |
| Distance to main goal | `close_to_main_goal_cost_spiral` | unit | Done |
