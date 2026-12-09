# Initial audit

Written at the start of the validation phase, against `main` at `ac81692`
(`bd32346` was the last commit reviewed by the owner), before any of the
changes in this branch. Items that were later resolved are marked.

## What already worked

- All `TODO`s of the Udacity brief implemented and unit-tested (867 checks).
- One CARLA run, observed through the HUD and screenshots: lane following,
  avoidance of three parked cars, stopping at junctions, no collision reported.
- Offline closed-loop surrogate, unit tests, velocity-profile plot.
- Environment captured only in prose in the README.

## Unverified at the time

| Claim | Problem | Status now |
|---|---|---|
| "5 s stop" in CARLA | only bracketed between screenshots 3 to 4 s apart | **measured**, see `SIMULATOR_EVALUATION.md` |
| "two stops in the documented run" | the recording stopped at 200 s; the full route has more | **corrected** |
| 90-degree heading limitation | cause assumed, not shown | **investigated and fixed**, `HEADING_FAILURE_INVESTIGATION.md` |
| surrogate "heading 180 passed, gap +0.42 m" | gap measured with the planner's own obstacle model | **found wrong**: true-geometry gap was -0.16 m; fixed |
| lane-line crossings | seen on screen, not counted | counted per marking type |
| planning latency | never measured | measured |
| environment | not recorded | `ENVIRONMENT_REPRODUCIBILITY.md`, `reports/environment/` |

## Needed the Udacity lab

Everything under `reports/carla/`, the environment snapshot, the video and
screenshots, the stop-timing measurement, the obstacle-heading fix check.

## Possible without CARLA

Unit tests, the surrogate, CI, documentation, diagrams, attribution review.

## Known bugs found in the starter (not caused by this project)

- `simulatorAPI.py` compares strings with `is` (`_tl_state is 'Green'`,
  `_tl_state is not 'none'`). Python 3.8 warns; the comparisons are not reliable.
- `get_waypoint()` forces a red traffic light to green while the car is in
  `DECEL_TO_STOP` or `STOPPED`, so the red-light branch of the planner is never
  exercised in the simulator.
- Obstacle headings were never sent to the planner.

## Portfolio weaknesses at the start

No CI, no badges, no video in the README, evidence documented as "raw evidence
on the `evidence` branch" although it had been merged into `main`, no
quantitative simulator data, the licence question unaddressed.

## Publication risks

`LICENSE.md` is CC BY-NC-ND style; see `ATTRIBUTION.md`. A 73 MB video sits in
`main`'s history. The repository is private and was left private.
