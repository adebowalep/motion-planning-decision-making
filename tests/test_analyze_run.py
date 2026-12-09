#!/usr/bin/env python3
"""Checks tools/analyze_run.py on a small synthetic run with known answers.

The numbers below are constructed, not measured. They only prove that the
analysis computes what it claims to: stop durations, the timer-starts-once
check, collision and lane-invasion counts, distance and obstacle passing.
"""
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parent.parent
T0 = 1000.0


def jl(path, rows):
    path.write_text("\n".join(json.dumps(r) for r in rows) + "\n")


def planner(t, before, after, stopped_for=-1.0, dist=5.0, hold="none"):
    return {"t_wall": T0 + t, "t_sim": t, "maneuver_before": before, "maneuver_after": after,
            "stopped_for_s": stopped_for, "goal_x": 50.0, "goal_y": 0.0, "dist_to_goal": dist,
            "candidates": 7, "spirals_generated": 7, "spirals_colliding": 2, "spirals_free": 5,
            "hold": hold, "latency_ms": 2.0, "ego_x": 0, "ego_y": 0, "selected": 3}


def check(cond, msg):
    if not cond:
        print("FAIL:", msg)
        sys.exit(1)
    print("ok  :", msg)


with tempfile.TemporaryDirectory() as d:
    d = Path(d)
    P = [planner(0, 0, 0), planner(10, 0, 2), planner(12, 2, 2, dist=3.0),
         planner(14, 2, 3, dist=0.5),                      # STOPPED entered at t=14
         planner(15, 3, 3, stopped_for=1.0, hold="stopped"),
         planner(17, 3, 3, stopped_for=3.0, hold="stopped"),
         planner(19.2, 3, 0, stopped_for=5.2, hold="stopped"),  # resumes after 5.2 s
         planner(21, 0, 0)]
    jl(d / "planner.jsonl", P)

    C = [{"kind": "meta", "t_wall": T0, "t_sim": 0, "map": "Town", "carla_server": "0.9.9",
          "carla_client": "0.9.9", "obstacles": [{"x": 20.0, "y": 2.0}],
          "player_extent": [2.0, 1.0], "obstacle_extents": [[2.0, 1.0]]}]
    # Car drives along +x at 1 m per frame, one frame per second, rests at x=50
    # from t=14 to t=19, then moves on.
    xs = [i for i in range(0, 51)]
    for i, x in enumerate(xs):
        C.append({"kind": "frame", "t_wall": T0 + i * 0.28, "t_sim": i * 0.28, "x": float(x), "y": 0.0,
                  "v_cmd": 1.0, "maneuver": 0, "junction": 7})
    for t in (14, 15, 16, 17, 18, 19):
        C.append({"kind": "frame", "t_wall": T0 + t, "t_sim": t, "x": 50.0, "y": 0.0,
                  "v_cmd": 0.0, "maneuver": 3, "junction": 7})
    C.append({"kind": "frame", "t_wall": T0 + 20, "t_sim": 20, "x": 52.0, "y": 0.0,
              "v_cmd": 1.0, "maneuver": 0, "junction": 7})
    C.append({"kind": "lane_invasion", "t_wall": T0 + 5, "t_sim": 5, "markings": ["Broken"]})
    C.append({"kind": "lane_invasion", "t_wall": T0 + 6, "t_sim": 6, "markings": ["Broken"]})
    C.append({"kind": "collision", "t_wall": T0 + 7, "t_sim": 7, "other": "Car", "intensity": 3.0})
    C.append({"kind": "plan_rtt", "t_wall": T0 + 1, "t_sim": 1, "ms": 5.0})
    C.sort(key=lambda r: r["t_wall"])
    jl(d / "client.jsonl", C)

    subprocess.run([sys.executable, str(root / "tools" / "analyze_run.py"), str(d)],
                   check=True, stdout=subprocess.DEVNULL)
    s = json.loads((d / "summary.json").read_text())

    st = s["stops"][0]
    check(len(s["stops"]) == 1, "one stop found")
    check(abs(st["planner_hold_wall_s"] - 5.2) < 1e-6, "planner hold from STOPPED entry to resume is 5.2 s")
    check(st["timer_starts"] == 1 and s["stop_summary"]["timer_started_once_per_stop"], "stop timer starts once")
    check(st["timer_monotonic"], "timer readings never go backwards")
    check(abs(st["car_at_rest"]["wall_s"] - 5.0) < 1e-6, "car at rest for 5.0 s (frames 14 to 19)")
    check(st["car_distance_from_planner_stop_goal_m"] < 1e-9, "rest position equals the planner stop goal")
    check(s["sensors"]["lane_invasion_events"] == 2 and s["sensors"]["lane_invasion_by_marking"] == {"Broken": 2},
          "lane invasions counted by marking")
    check(s["sensors"]["physical_collision_events"] == 1, "collision event counted")
    check(abs(s["route"]["distance_travelled_m"] - 52.0) < 1e-6, "distance travelled is 52 m")
    o = s["obstacles"][0]
    check(abs(o["min_center_distance_m"] - 2.0) < 1e-9 and o["passed"], "obstacle passed, closest 2 m")
    check(abs(o["estimated_lateral_gap_m"] - 0.0) < 1e-6, "estimated lateral gap 2 - 1 - 1 = 0 m")
    check(s["planner"]["compute_latency_ms"]["mean"] == 2.0, "planner latency mean")
print("analysis checks passed")
