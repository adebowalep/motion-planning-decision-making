# Portfolio review

A candid review of this repository as a portfolio piece, written at the end of
the validation phase.

## What is strong

- **Measured, not asserted.** Two CARLA runs with raw telemetry, a script that
  turns them into a summary, and a test that checks the script against known
  answers. The documents say which numbers are measured, which are surrogate
  and which are analytical.
- **Found and corrected its own earlier claims.** The "heading 180 passes with a
  +0.42 m gap" result turned out to be measured with the planner's own wrong
  model (true gap -0.16 m); the "two stops" claim was an artefact of a 200 s
  recording (seven stops in a full run); the 5 s stop is 5 s for the planner but
  3.2 to 4.1 s for the car. Each is written down with the evidence.
- **Honest failure documentation.** The deadlock at the end of the route is
  reported in the README, with the telemetry that shows it.
- **Engineering around a hard constraint.** The planner had to work for a car
  that is teleported and always reports zero speed; the distance-based stop test
  follows from that.
- **Testing without the simulator.** About 880 unit checks and a surrogate simulation
  run in CI with no CARLA or GPU.

## What is weak

- **Mostly a course project.** The framework, simulator client and spiral solver
  are Udacity's (see `ATTRIBUTION.md`). The original contribution is the
  `TODO`s, the fixes, the tests and tools. An employer will see the course
  origin immediately; the README says so first.
- **The car deadlocks at the end of the route** and the cause is only partly
  understood (the waypoint jump is observed, not isolated).
- **The stop requirement is met by the planner, not by the car** (see above).
- **Narrow scenario.** One map, one route, three parallel parked cars; the
  CARLA runs cannot exercise obstacle heading, red lights or dynamic obstacles.
- **Video.** The recording starts with the terminal in front and does not show
  the parked-car avoidance; the highlight video is cut from the part that does
  show junctions and turns. A better recording would start the recorder after the
  simulator window is in front and run the whole route.
- **Physics is off.** Collision-sensor data is weak evidence.

## Risks before anything is made public

1. **Licence.** `LICENSE.md` is Udacity's non-commercial, no-derivatives style
   licence. Publishing a derivative of the starter may not be allowed. Keep the
   repository private until this is resolved, or publish only original material
   (`tests/`, `tools/`, `docs/`, `reports/`) in a separate repository.
2. **Large files in history.** A 73 MB recording (`evidence-raw/run.webm`) is
   already in `main`'s history, and the highlight video adds about 34 MB. A public
   repository would carry them permanently unless history is rewritten, which
   was deliberately not done.
3. **Course honour code.** Check Udacity's rules on sharing solutions before
   publishing.
4. **Personal data.** The commit author email is visible in a public repository.
   A scan of tracked files found no tokens, keys or passwords.

## Suggested next steps (not done)

1. Decide the licence question; then decide public or private.
2. Re-record the full route with the simulator window in front.
3. Make the stop timer depend on the car's own position and re-run, if the
   "car waits 5 s at the line" reading is wanted.
4. Isolate the end-of-route goal jump and make the planner recover.
5. Add a scenario with an obstacle that is not parallel to the road, and one
   with a red light that is not forced green.
