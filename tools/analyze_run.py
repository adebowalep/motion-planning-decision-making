#!/usr/bin/env python3
"""Summarise one instrumented CARLA run.

Reads planner.jsonl (C++ planner) and client.jsonl (Python client) from a run
directory and writes summary.json and summary.md next to them.

Timing sources are labelled: t_wall is wall-clock seconds, t_sim is CARLA
simulation seconds. The car is teleported with physics disabled, so speeds are
the planner's trajectory speeds (v_cmd), not physical measurements.

Maneuver codes: 0 FOLLOW_LANE, 1 FOLLOW_VEHICLE, 2 DECEL_TO_STOP, 3 STOPPED.
Usage: analyze_run.py RUN_DIR
"""
import json
import math
import statistics
import sys
from pathlib import Path

NAMES = {0: "FOLLOW_LANE", 1: "FOLLOW_VEHICLE", 2: "DECEL_TO_STOP", 3: "STOPPED"}


def load(path):
    rows = []
    if path.exists():
        for line in path.read_text().splitlines():
            line = line.strip()
            if line:
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    pass  # a truncated final line after an abrupt exit
    return rows


def pct(values, q):
    if not values:
        return None
    values = sorted(values)
    return values[min(len(values) - 1, int(round(q * (len(values) - 1))))]


def main(run):
    run = Path(run)
    planner = load(run / "planner.jsonl")
    client = load(run / "client.jsonl")
    meta = next((r for r in client if r["kind"] == "meta"), {})
    frames = [r for r in client if r["kind"] == "frame"]
    out = {"run_dir": str(run), "meta": meta}

    # ---- planner cycles -------------------------------------------------------
    lat = [r["latency_ms"] for r in planner]
    rtt = [r["ms"] for r in client if r["kind"] == "plan_rtt"]
    holds = {}
    for r in planner:
        holds[r["hold"]] = holds.get(r["hold"], 0) + 1
    planning = [r for r in planner if r["hold"] != "stopped"]
    out["planner"] = {
        "cycles": len(planner),
        "cycles_that_planned_paths": len(planning),
        "candidates_per_cycle": sorted({r["candidates"] for r in planning}),
        "spirals_generated_min_mean_max": [
            min((r["spirals_generated"] for r in planning), default=None),
            statistics.mean([r["spirals_generated"] for r in planning]) if planning else None,
            max((r["spirals_generated"] for r in planning), default=None)],
        "cycles_with_a_colliding_candidate": sum(1 for r in planning if r["spirals_colliding"] > 0),
        "max_colliding_candidates_in_a_cycle": max((r["spirals_colliding"] for r in planning), default=0),
        "min_collision_free_candidates_in_a_cycle": min((r["spirals_free"] for r in planning), default=None),
        "hold_reasons": holds,
        "compute_latency_ms": {"mean": statistics.mean(lat) if lat else None,
                               "p95": pct(lat, 0.95), "max": max(lat, default=None)},
        "client_round_trip_ms": {"mean": statistics.mean(rtt) if rtt else None,
                                 "p95": pct(rtt, 0.95), "max": max(rtt, default=None)},
    }

    # ---- stop events ----------------------------------------------------------
    stops, cur = [], None
    for r in planner:
        b, a = r["maneuver_before"], r["maneuver_after"]
        if b != 2 and a == 2:
            cur = {"decel_entry": {"t_wall": r["t_wall"], "t_sim": r["t_sim"]},
                   "stop_goal": {"x": r["goal_x"], "y": r["goal_y"]}}
            stops.append(cur)
        if cur is not None and b == 2 and a == 3:
            cur["stopped_entry"] = {"t_wall": r["t_wall"], "t_sim": r["t_sim"],
                                    "dist_to_stop_goal_m": r["dist_to_goal"]}
            cur["timer_starts"] = cur.get("timer_starts", 0) + 1
        if cur is not None and b == 3:
            cur["last_timer_reading_s"] = r["stopped_for_s"]
            cur.setdefault("timer_samples", []).append(r["stopped_for_s"])
        if cur is not None and b == 3 and a != 3:
            cur["resume"] = {"t_wall": r["t_wall"], "t_sim": r["t_sim"], "to": NAMES.get(a, a)}
            cur = None
    for s in stops:
        samples = s.pop("timer_samples", [])
        s["timer_monotonic"] = all(x2 >= x1 for x1, x2 in zip(samples, samples[1:]))
        s["timer_updates"] = len(samples)
        if "stopped_entry" in s and "resume" in s:
            s["planner_hold_wall_s"] = s["resume"]["t_wall"] - s["stopped_entry"]["t_wall"]
            s["planner_hold_sim_s"] = s["resume"]["t_sim"] - s["stopped_entry"]["t_sim"]
            s["decel_to_resume_wall_s"] = s["resume"]["t_wall"] - s["decel_entry"]["t_wall"]
            # Where the car actually was, from the client frames.
            window = [f for f in frames if s["stopped_entry"]["t_wall"] <= f["t_wall"] <= s["resume"]["t_wall"]]
            if window:
                rest = (window[-1]["x"], window[-1]["y"])
                still = [f for f in window if math.hypot(f["x"] - rest[0], f["y"] - rest[1]) < 1e-3]
                s["car_at_rest"] = {"x": rest[0], "y": rest[1],
                                    "wall_s": still[-1]["t_wall"] - still[0]["t_wall"] if still else 0.0,
                                    "sim_s": still[-1]["t_sim"] - still[0]["t_sim"] if still else 0.0,
                                    "junction": window[-1].get("junction")}
                s["car_distance_from_planner_stop_goal_m"] = math.hypot(
                    rest[0] - s["stop_goal"]["x"], rest[1] - s["stop_goal"]["y"])
    out["stops"] = stops
    out["stop_summary"] = {
        "stops_completed": sum(1 for s in stops if "resume" in s),
        "junction_ids_at_stops": [s.get("car_at_rest", {}).get("junction") for s in stops],
        "any_junction_stopped_twice": len({s.get("car_at_rest", {}).get("junction") for s in stops}) < len(stops),
        "timer_started_once_per_stop": all(s.get("timer_starts") == 1 for s in stops if "stopped_entry" in s),
    }

    # ---- route and obstacles --------------------------------------------------
    dist = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(frames, frames[1:]))
    out["route"] = {
        "frames": len(frames),
        "wall_duration_s": frames[-1]["t_wall"] - frames[0]["t_wall"] if len(frames) > 1 else None,
        "sim_duration_s": frames[-1]["t_sim"] - frames[0]["t_sim"] if len(frames) > 1 else None,
        "distance_travelled_m": dist,
        "max_v_cmd_mps": max((f["v_cmd"] for f in frames), default=None),
        "start": [frames[0]["x"], frames[0]["y"]] if frames else None,
        "end": [frames[-1]["x"], frames[-1]["y"]] if frames else None,
    }
    obstacles = []
    ext_car = meta.get("player_extent") or [None, None]
    for i, o in enumerate(meta.get("obstacles", [])):
        ds = [(math.hypot(f["x"] - o["x"], f["y"] - o["y"]), k) for k, f in enumerate(frames)]
        if not ds:
            continue
        dmin, k = min(ds)
        later = [d for d, kk in ds if kk > k]
        entry = {"obstacle": i, "x": o["x"], "y": o["y"],
                 "min_center_distance_m": dmin,
                 "passed": bool(later) and max(later) > dmin + 5.0}
        ext_o = (meta.get("obstacle_extents") or [None] * (i + 1))[i] if meta.get("obstacle_extents") else None
        if ext_o and ext_car[0] and k > 0:
            f0, f1 = frames[k - 1], frames[k]
            hx, hy = f1["x"] - f0["x"], f1["y"] - f0["y"]
            n = math.hypot(hx, hy)
            if n > 1e-6:
                hx, hy = hx / n, hy / n
                dx, dy = o["x"] - f1["x"], o["y"] - f1["y"]
                lon, lat = dx * hx + dy * hy, -dx * hy + dy * hx
                entry["closest_approach_longitudinal_m"] = lon
                entry["closest_approach_lateral_m"] = lat
                entry["estimated_lateral_gap_m"] = abs(lat) - ext_car[1] - ext_o[1]
                entry["gap_note"] = ("estimate: lateral offset minus both half-widths, "
                                     "obstacle assumed aligned with the car's travel direction")
        obstacles.append(entry)
    out["obstacles"] = obstacles
    out["route"]["intended_route_finished"] = None  # no route end is defined by the course scenario

    # ---- sensors ----------------------------------------------------------------
    col = [r for r in client if r["kind"] == "collision"]
    lane = [r for r in client if r["kind"] == "lane_invasion"]
    kinds = {}
    for r in lane:
        key = "+".join(r["markings"])
        kinds[key] = kinds.get(key, 0) + 1
    out["sensors"] = {
        "physical_collision_events": len(col),
        "collision_events": [{"t_sim": r["t_sim"], "other": r["other"], "intensity": r["intensity"]} for r in col],
        "lane_invasion_events": len(lane),
        "lane_invasion_by_marking": kinds,
        "note": "Physics is disabled and the car is teleported; the CARLA collision sensor may not "
                "report contacts, so zero events is not proof of clearance. See obstacles[] for geometry.",
    }
    (run / "summary.json").write_text(json.dumps(out, indent=2))

    # ---- markdown -------------------------------------------------------------
    L = ["# Run summary", "", f"Source: `{run}`", "",
         f"- CARLA server: {meta.get('carla_server')}, client: {meta.get('carla_client')}, map: {meta.get('map')}",
         f"- Frames: {out['route']['frames']}; wall {out['route']['wall_duration_s']}; sim {out['route']['sim_duration_s']}",
         f"- Distance travelled (summed frame positions): {out['route']['distance_travelled_m']:.1f} m",
         f"- Planner cycles: {out['planner']['cycles']} ({out['planner']['hold_reasons']})",
         f"- Compute latency ms: {out['planner']['compute_latency_ms']}",
         f"- Client round trip ms: {out['planner']['client_round_trip_ms']}",
         f"- Collision sensor events: {len(col)}; lane invasion events: {len(lane)} {kinds}", "", "## Stops", ""]
    for i, s in enumerate(stops):
        L.append(f"{i + 1}. junction {s.get('car_at_rest', {}).get('junction')}: "
                 f"planner hold (STOPPED to resume) wall {s.get('planner_hold_wall_s')}, "
                 f"sim {s.get('planner_hold_sim_s')}; car at rest wall {s.get('car_at_rest', {}).get('wall_s')}; "
                 f"distance from planner stop goal {s.get('car_distance_from_planner_stop_goal_m')}")
    L += ["", "## Obstacles", ""]
    for o in obstacles:
        L.append(f"- obstacle {o['obstacle']}: min centre distance {o['min_center_distance_m']:.2f} m, "
                 f"passed={o['passed']}, estimated lateral gap {o.get('estimated_lateral_gap_m')}")
    (run / "summary.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
