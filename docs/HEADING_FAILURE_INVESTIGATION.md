# Road-heading failure: investigation

Source of every number below: the offline closed-loop surrogate
(`tests/closed_loop_sim.cpp`, run with `tests/run_tests.sh`). It is an
idealised straight road, not CARLA. The CARLA check of the fix is in
`SIMULATOR_EVALUATION.md`.

## Symptom (from the README before this branch)

On a straight road the planner passed three parked cars at road headings 0 and
180 degrees. At 90 degrees it stopped about 18 m along, before the first car,
and never passed (1311 hold cycles).

## Reproduction

```
LEGACY no yaw, heading 90 (safe stop only)   progress 17.7 m, holds 1311,
                                              min circle gap +6.33 m
```

The car stops with 6 m of clear road ahead of it, so the stop is not caused by
a real obstacle.

## What the planner knew about each parked car

`main.cpp` read only `obst_x` and `obst_y` from the client. The obstacle's
heading stayed at its default, 0 rad. `collision_circles_cost_spiral()` places
three circles (radius 1.5 m) on each car at offsets -1, +1 and +3 m **along the
car's heading** (`CIRCLE_OFFSETS`). With heading 0 those circles lie along the
world x axis.

- Road along x (heading 0): the assumption happens to be right.
- Road along y (heading 90): a car parked facing along the road is modelled as
  lying **across** it, 4 m of circles plus radius, about 7.5 m wide in the
  lateral direction. The widest offset path is only 3 m to the side
  (`P_GOAL_OFFSET` 1.0 m x 3), so every candidate collides. The planner then
  holds position, as designed (`All spirals collide, holding position`).
- Road along -x (heading 180): the car's real circles sit at x+1, x-1 and x-3,
  the model puts them at x-1, x+1 and x+3. The model is shifted 2 m along the
  road, which is why the planner's own gap (+0.42 m) and the true gap (-0.16 m)
  disagree.

## Test of the hypothesis

The assumed cause was not taken on trust. The surrogate was changed so the
planner can be told each obstacle's true heading, and the clearance was also
measured against the **true** geometry (parked cars face along the road),
independently of what the planner believed.

| Case | Obstacle heading given to planner | Passed | Gap by planner's model | Gap by true geometry |
|---|---|---|---|---|
| heading 0 | none (0) | yes | +0.34 m | +0.34 m |
| heading 180 | none (0) | yes | +0.42 m | **-0.16 m** |
| heading 90 | none (0) | no, stops | +6.33 m | +5.45 m |
| heading 0 | sent | yes | +0.34 m | +0.34 m |
| heading 180 | sent | yes | +0.34 m | +0.34 m |
| heading 90 | sent | **yes** | +0.34 m | +0.34 m |
| heading 270 | sent | yes | +0.34 m | +0.34 m |
| heading 45 | sent | yes | +0.34 m | +0.34 m |

Two results:

1. **Root cause confirmed for 90 degrees.** With the true heading the planner
   passes at 90, 270 and 45 degrees with the same 2.28 m swerve and +0.34 m
   gap as heading 0.
2. **A second defect the old numbers hid.** The documented "heading 180 passed,
   +0.42 m gap" was measured with the same wrong obstacle model the planner
   used. Against the true geometry the collision circles **overlapped by
   0.16 m**. Circle overlap is not body contact (the circles are a conservative
   cover of the car), but it means the old 180-degree result was not the safe
   pass the README reported.

## Fix

A small, backward-compatible protocol change:

- `simulatorAPI.py` records each obstacle's spawn heading (`obst_yaw`, radians)
  and sends it with the obstacle positions.
- `main.cpp` reads `obst_yaw` if present (`set_obst`). A missing or
  wrong-length list gives heading 0, the previous behaviour.
- No change to the cost function, the candidate paths or the safety rule. The
  planner still never drives a path that collides in its model.

Regression tests (`tests/test_planner.cpp`, `test_obstacle_headings`): heading
list applied, missing list tolerated, wrong-length list ignored, and a case
where the same car collides when assumed sideways and is clear when its heading
is known. `closed_loop_sim` now runs headings 0, 45, 90, 180 and 270 with the
heading sent, requires both gap measures to be non-negative, and keeps three
`LEGACY` rows that document the old behaviour.

## Remaining limitations

- The obstacle heading is the spawn heading. A car that is moved or rotated
  after spawn would be modelled wrongly. Static obstacles only.
- A circle model with three circles of 1.5 m radius is conservative for a
  4 to 5 m car and ignores its true outline.
- The surrogate has no curvature. Behaviour on curved roads and at junction
  exits is covered only by the CARLA run.
