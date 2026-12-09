# Architecture diagrams

Mermaid renders on GitHub. Each diagram names the source file it describes.

## 1. System

```mermaid
flowchart LR
  subgraph CARLA["CARLA 0.9.9 (Town03)"]
    W[World: map, waypoints,<br/>junctions, traffic lights]
    V[Ego vehicle<br/>physics off, teleported]
    S[Collision and lane-invasion sensors]
  end
  subgraph PY["simulatorAPI.py (Python client)"]
    G[get_waypoint:<br/>goal 8 m ahead of buffer end,<br/>junction flag, light state]
    M[move: consume buffered<br/>trajectory, set_transform]
    T[Telemetry client.jsonl]
  end
  subgraph CPP["spiral_planner (C++, port 4567)"]
    direction TB
    B[Behavior FSM<br/>FOLLOW_LANE / DECEL_TO_STOP / STOPPED]
    O[Offset goals<br/>7 lateral candidates]
    C[Cubic spirals<br/>20 points each]
    VP[Velocity profile per spiral]
    X[Collision circles + cost]
    SEL[Select lowest cost,<br/>or hold position]
    PT[Telemetry planner.jsonl]
    B --> O --> C --> VP --> X --> SEL
  end
  W --> G
  G -- "WebSocket JSON:<br/>buffer, goal, junction, obstacles + headings" --> B
  SEL -- "trajectory x, y, v,<br/>candidate paths, state" --> M
  M --> V
  V --> S
  S --> T
  SEL --> PT
```

Source: `project/simulatorAPI.py`, `project/starter_files/main.cpp`. The planner
plans from the **end** of the 20-point buffer, so the car finishes the path it
already has before a new one starts.

## 2. Behaviour FSM

```mermaid
stateDiagram-v2
  [*] --> FOLLOW_LANE
  FOLLOW_LANE --> DECEL_TO_STOP: goal waypoint is in a junction not yet handled<br/>(goal moved back by P_STOP_LINE_BUFFER, speed 0)
  DECEL_TO_STOP --> STOPPED: distance(buffer end, stop goal) <= P_STOP_THRESHOLD_DISTANCE (0.8 m)<br/>start the stop timer once
  STOPPED --> FOLLOW_LANE: stopped >= P_REQ_STOPPED_TIME (5 s)<br/>and traffic light is not Red
  STOPPED --> STOPPED: otherwise (goal held, trajectory padded with zero-speed points)
  DECEL_TO_STOP --> DECEL_TO_STOP: otherwise (goal held)
```

Source: `behavior_planner_FSM.cpp::state_transition`. Distance is used instead of
speed because the teleported car always reports zero speed.

## 3. Motion planning pipeline

```mermaid
flowchart LR
  A[Main goal<br/>lane centre, lookahead ahead] --> B[7 lateral offsets<br/>goal + k * 1.0 m along yaw + 90 deg]
  B --> C[Cubic spiral per goal<br/>start: end of buffer, heading from last two buffered points]
  C --> D[20 sampled points]
  D --> E[Velocity profile<br/>accelerate / cruise / decelerate]
  E --> F[Collision check<br/>3 circles per car vs 3 per obstacle]
  F --> G[Cost: collision = infinity,<br/>proximity penalty, distance to main goal]
  G --> H{any path with finite cost?}
  H -- yes --> I[Send lowest-cost trajectory]
  H -- no --> J[Hold position, send no paths]
```

Source: `motion_planner.cpp`, `cubic_spiral.cpp`, `velocity_profile_generator.cpp`,
`cost_functions.cpp`.

## 4. Trajectory visualisation

![Candidate paths in CARLA](../evidence/02_avoidance_paths.png)

A real frame from the CARLA run: blue paths are collision-free candidates, red
paths collide with a parked car, the green path is the one selected, and the
olive line is the trajectory the car is following. The top-down route and
per-cycle candidate counts from telemetry are in
[`docs/assets/`](../assets/).
