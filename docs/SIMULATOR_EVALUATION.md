# CARLA simulator evaluation

Every number here comes from telemetry written during a run on the Udacity lab
VM (CARLA 0.9.9, Town03) and processed by `tools/analyze_run.py`. Raw data:
[`reports/carla/baseline_run1/`](../reports/carla/baseline_run1) and
[`reports/carla/run2/`](../reports/carla/run2); each folder has `client.jsonl`
(one record per rendered frame, plus sensor events), `planner.jsonl` (one record
per planning cycle), the console log, `summary.json` and `summary.md`.

Two runs, both on the same route and map:

| | Run 1 (`baseline_run1`) | Run 2 (`run2`) |
|---|---|---|
| Build | commit `61c6660` (instrumentation + obstacle-yaw fix) | same build |
| Wall duration | 399.2 s | 463.9 s |
| Recording | none (recorder failed, see below) | 400 s screen recording on branch `evidence-run2-video` |

Both runs were ended by hand, after the car had stopped moving. They are two
runs of one unchanged build, not a before/after of the yaw fix: the obstacle
heading sent to the planner is 0.015 rad for all three parked cars in this
scenario (`meta` record), so the CARLA scenario cannot exercise the yaw change.
That is verified offline (see `HEADING_FAILURE_INVESTIGATION.md`).

## Results

| Metric | Run 1 | Run 2 | Source and note |
|---|---|---|---|
| Frames recorded | 22,127 | 22,337 | `client.jsonl` |
| Planner cycles | 690 | 635 | `planner.jsonl` |
| Distance travelled | 671.9 m | 671.8 m | sum of frame-to-frame steps |
| Maximum commanded speed | 3.0 m/s | 3.0 m/s | `v_cmd` from the trajectory |
| Junction stops completed | 7 | 7 | junction ids 257, 563, 545, 702, 94, 515, 172 |
| Any junction stopped twice | no | no | |
| Timer started once per stop | yes | yes | checked per stop |
| Planner hold (STOPPED to resume) | 5.06 to 5.27 s | 5.03 to 5.40 s | wall clock |
| Car actually at rest | 3.40 to 4.07 s | 3.21 to 4.06 s | frames with zero commanded speed, wall clock |
| Collision sensor events | 0 | 0 | see teleport caveat |
| Lane-invasion events | 13 (9 broken, 4 solid) | 13 (9 broken, 4 solid) | CARLA sensor |
| Smallest obstacle centre distance | 3.86 m | 3.86 m | centre of the car to centre of the parked car |
| Estimated lateral clearance to parked cars | 2.31, 2.30, 1.87 m | 2.09, 2.30, 1.87 m | estimate: lateral offset minus both half-widths, parked cars assumed parallel to travel |
| Planner compute time per cycle | mean 0.16 ms, p95 0.30 ms, max 1.0 ms | mean 0.18 ms, p95 0.30 ms, max 1.2 ms | `steady_clock` around `path_planner` |
| Client round trip (send to reply) | mean 2.7 ms, p95 5.2 ms | mean 3.4 ms, p95 7.6 ms | includes the WebSocket hop |
| Cycles with no collision-free path generated | 112 (all in one final stall) | 70 (all in one final stall) | see below |

Wall time and simulation time agree to within 0.05 s over each run, because the
simulator is not in synchronous mode: `t_sim` here is the client's own clock,
not a stepped CARLA clock. All durations above are wall clock and are labelled
that way.

## Stop timing (the 5 s requirement)

The rubric asks for the car to stop and then continue. The project's choice is a
5.0 s stop. What the telemetry shows:

- Every stop in both runs held the planner in `STOPPED` for between 5.03 and
  5.40 s of wall time (14 stops in total). The planner logs `stopped_for_s`; its
  largest value before resuming was 4.95 s (run 1) and 4.998 s (run 2), then the
  next cycle crossed 5.0 s. The extra 0.03 to 0.40 s is the gap between planning
  cycles (about 0.3 s apart while stopped: mean 0.29 s in run 1, 0.33 s in run 2).
- The timer starts once per stop and never restarts: checked.
- A junction was never stopped at twice in a row.
- **Discrepancy:** the car itself is at rest for only 3.2 to 4.1 s. The planner
  starts the timer when the **end of the 20-point buffer** is within 0.8 m of the
  stop goal, while the car is still driving through the points already buffered
  ahead of that end. So the planner holds for 5 s, but the car arrives at the
  line after the timer has started.
  **Fix (made after both runs):** the planner now starts the timer when the
  car's own position (the start of the buffered path) is within 0.8 m of the stop
  goal, instead of when the buffer end is. It is covered by a unit test (car
  far away: no timer and no resume after 5 s; car arrives: timer starts once and
  resumes after 5 s) and by the surrogate (stop now measured entry-to-resume
  5.45 s, which includes the car's arrival). **It has not been re-run in CARLA**,
  so the table above describes the code before the fix and the car-at-rest time
  after the fix is unmeasured.
- The simulator's `get_waypoint()` turns a red light green while the car is in
  `DECEL_TO_STOP` or `STOPPED`, so the red-light branch is not exercised. One
  cycle in each run reported `Red`; no cycle held the car because of it.

## Obstacle avoidance

Three parked cars at (95.5, 9.3), (130.5, 3.3) and (175.5, 6.3), all about
0.015 rad from parallel to the road. In both runs the car passed all three:
closest approach between centres 3.86 to 4.29 m, estimated lateral clearance
1.9 to 2.3 m. Candidate paths that collide with a parked car are visible in the
telemetry: some candidates collided in 26 cycles of run 1 and 26 of run 2 (for example 5 of 7 in 10 cycles and 4 of 7 in 8 cycles of run 2); in no cycle of either run did every generated candidate collide. A path that collides in the circle model has infinite cost, so it cannot be
selected; the telemetry does not record the cost of the chosen path, so this is
the design, not a measurement.

## Known failure: stall after the last junction

Both runs end the same way, at the same place. After the seventh stop (junction
172) the car drives to (-74.33, 133.14) and stops. From then on every planning
cycle logs `No spirals generated, holding position`: `spirals_generated = 0`
with 7 candidates, buffer in 15 and out 20. Run 1 stayed there for 112 cycles
(45.7 s), run 2 for 70 cycles (28.7 s) before the run was stopped by hand.

Telemetry at the first stalled cycle (run 2, cycle 565): the main goal, which had
been advancing 1.7 m per cycle straight ahead of the car along x = -74, jumps to
(-82.33, 137.14), 8.95 m away and **behind-left** of a car that is heading
towards -y. The spiral solver finds no path to a goal that needs a turn of more
than about 90 degrees from the current heading. This is consistent with the
route reaching the end of the lane graph (the waypoint query at the end of the
road returns the next lane in the opposite direction), but that is a hypothesis:
the waypoint link that causes the jump was not isolated, and I did not change the
planner. The honest summary is that **the car completes 671.8 m and 7 junction
stops of this route, then deadlocks**; it does not recover on its own.

## Teleport caveats

- `simulatorAPI.py` sets the car's transform each frame and disables physics.
  CARLA's reported velocity is therefore not physical. All speeds above are the
  commanded speed `v_cmd` from the planner's trajectory, not a measurement.
- Collision and lane-invasion sensors on a teleported vehicle may miss or
  misreport contacts. Zero collision events is **not** proof that the car never
  touched a parked car. The clearance figures come from geometry, and are
  estimates.
- Lane invasions are counted by CARLA's sensor and include crossings made while
  swerving around the parked cars and while turning at junctions. 13 occurred
  in both runs, at the same times (14 to 38 s, 66 to 71 s and 108 to 110 s after
  start in run 2), which also shows that the runs are close to deterministic.

## Recording limitations

- **Run 1:** the recorder failed (`ScreencastArea` "Invalid params": its capture
  rectangle was larger than the screen after the display was resized). Fixed in
  `tools/record.py` by clamping the rectangle to the screen. Run 1 has telemetry
  and the earlier screenshots but no video.
- **Run 2:** the recording is 400.6 s, 15 fps, 1280 x 720, of the VM desktop.
  The first 73 s show the terminal (the simulator window was behind it) and the
  last 20 s show it again, so the three parked cars (passed during the first 80 s of the run, per `obst_dist` in `client.jsonl`) do **not** appear in the frames I reviewed (contact sheets every 4 to 8 s); the simulator window was behind the terminal when recording began. The
  recording does show seven junction approaches and turns. Because the screen
  recorder drops frames, video time is not the same as wall time and cannot be
  lined up with telemetry timestamps to better than tens of seconds. The
  obstacle-avoidance evidence in the repository is therefore the telemetry plus
  the earlier screenshots in `docs/evidence/`.
- For one stretch (about 130 to 160 s of video) the simulator's chase camera was
  inside a brick wall, so the picture is a close-up of bricks. That is the
  camera, not the car; the car's own telemetry is continuous.

![Run 2 overview](assets/run2_overview.png)

*Left to right, top to bottom: commanded speed coloured by behaviour state,
candidate paths per planning cycle, planner compute-time histogram, route in
world coordinates. Source: `reports/carla/run2`, plotted with `tools/plot_run.py`.*
