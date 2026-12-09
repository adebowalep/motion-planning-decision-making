# Rubric compliance

The rubric is the Udacity project rubric for *Motion Planning and Decision
Making for Autonomous Vehicles*, taken from four screenshots supplied by the
project owner. It has three graded categories and an optional "stand out"
section. A row is marked **Verified** only where this repository holds
evidence that is stronger than "the code exists"; the evidence column names it.
**Implemented** means the code exists and is unit-tested but there is no
simulator measurement of that specific property.

The rubric asks for completed `TODO`s and graphical sketches. It does not ask
for a simulator run, so the CARLA data is additional evidence, not a rubric
requirement.

Legend: **U** = `tests/test_planner.cpp` (unit checks, about 885 pass), **S** =
surrogate simulation (`tests/closed_loop_sim.cpp`, not CARLA), **C** = CARLA
telemetry (`reports/carla/`), **V** = visual evidence (`docs/evidence/`,
`docs/assets/`).

## 1. Decision making (behaviour planner)

| Criterion | Where | Status | Evidence |
|---|---|---|---|
| Lookahead distance from stopping distance, v²/2a, clamped | `get_look_ahead_distance` | Implemented | U. The simulator computes its own lookahead in Python (always 8 m); the C++ function is called every cycle but its result is always clamped to the 8 m minimum at 3 m/s |
| Goal placed behind the stop point (`yaw + π`) | `state_transition` | Implemented | U |
| Goal speed 0 at the stop; nominal speed as a vector otherwise | `state_transition` | Implemented | U at four headings |
| Same goal kept in `DECEL_TO_STOP` and `STOPPED` | `state_transition` | Implemented | U |
| Distance, not speed, tests arrival (`<= P_STOP_THRESHOLD_DISTANCE`) | `state_transition` | Verified | U (boundary tested); C: in all 14 stops the car came to rest 0.32 to 0.56 m from the planner's stop goal |
| `DECEL_TO_STOP` → `STOPPED` → `FOLLOW_LANE` | `state_transition` | Verified | C: 7 complete cycles per run, no junction stopped twice, timer started once per stop; V: HUD frames |
| Stop duration | `P_REQ_STOPPED_TIME` = 5 s | Planner hold verified in CARLA; car-at-rest fix implemented, **not yet re-run in CARLA** | C (before the fix): planner hold 5.03 to 5.40 s, car at rest 3.2 to 4.1 s. U and S after the fix. See `SIMULATOR_EVALUATION.md` |
| Red light prevents leaving `STOPPED` | `state_transition` | Implemented | U. **Not exercised in CARLA**: the client forces red to green while waiting |

## 2. Trajectory generation (spiral paths and velocity profiles)

| Criterion | Where | Status | Evidence |
|---|---|---|---|
| `P_NUM_PATHS` odd, 5 to 7 | `planning_params.h` | Verified | 7; C: all 7 candidate paths generated in 418 of 635 cycles (run 2) |
| Perpendicular direction (`yaw + π/2`) and offset goal location | `generate_offset_goals` | Implemented | U at five headings; V: fan of paths in the video and stills |
| `P_NUM_POINTS_IN_SPIRAL` | `planning_params.h` | Implemented | 20; S |
| Sketch "decel to stop" and "nominal" velocity profiles | `docs/velocity_profiles.png` | Verified | plotted from the C++ functions by `docs/plot_profiles.py` |
| `calc_distance`, `calc_final_speed` | `velocity_profile_generator.cpp` | Implemented | U, plotted |

## 3. Collision checking and path selection

| Criterion | Where | Status | Evidence |
|---|---|---|---|
| Circle centres from `CIRCLE_OFFSETS[c]` with sine and cosine | `collision_circles_cost_spiral` | Implemented | U |
| Circle-to-obstacle distance and collision decision | `collision_circles_cost_spiral` | Implemented; behaviour seen in CARLA | U; collisions cost infinity by design; some candidates collided in 26 cycles (run 1) and 26 (run 2). **Not** proof of physical clearance, see the teleport caveat |
| Distance from spiral end to the main goal | `close_to_main_goal_cost_spiral` | Implemented | U |
| Hold position when no path is valid | `main.cpp` | Verified | C: 112 and 70 cycles logged `no_spirals` in the final stall; the car held position |

## Stand-out (optional)

| Item | Status |
|---|---|
| `FOLLOW_VEHICLE` state and dynamic-object prediction | **Not attempted**, by the owner's decision |
| Anything else beyond the rubric (telemetry, analysis tools, CI, surrogate simulator) | Extra work, not graded by the rubric |

## What a reviewer should know

- The car stalls permanently after the seventh junction of the route in both
  runs. The rubric does not ask for a full route, but a reviewer who watches the
  run will see it.
- The car crosses lane lines (13 events per run) while avoiding parked cars and
  turning.
- Heading-dependent behaviour was found wrong in the surrogate and fixed; the
  CARLA scenario has all three parked cars parallel to the road.
- The 5 s timer now starts when the car arrives (unit- and surrogate-tested); the CARLA runs predate that change.
