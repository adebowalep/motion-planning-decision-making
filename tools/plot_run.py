#!/usr/bin/env python3
"""Plot one instrumented CARLA run (see tools/analyze_run.py for the data format).

Usage: plot_run.py RUN_DIR OUTPUT.png [title]
Every panel is drawn from CARLA telemetry in RUN_DIR (client.jsonl, planner.jsonl).
Speeds are the planner's trajectory speeds: the car is teleported, so CARLA's
own velocity reading is not a physical measurement.
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

run = Path(sys.argv[1])
out = sys.argv[2]
title = sys.argv[3] if len(sys.argv) > 3 else run.name


def load(name):
    return [json.loads(l) for l in (run / name).read_text().splitlines() if l.strip()]


client, planner = load("client.jsonl"), load("planner.jsonl")
meta = next(r for r in client if r["kind"] == "meta")
frames = [r for r in client if r["kind"] == "frame"]
t0 = frames[0]["t_wall"]
t = [f["t_wall"] - t0 for f in frames]
STATE = {0: "FOLLOW_LANE", 2: "DECEL_TO_STOP", 3: "STOPPED"}
COL = {0: "#2a7de1", 2: "#e8a317", 3: "#d64545"}

fig, ax = plt.subplots(2, 2, figsize=(14, 8.5))

# 1 trajectory speed over time, coloured by behaviour state
a = ax[0][0]
a.plot(t, [f["v_cmd"] for f in frames], color="#bbbbbb", lw=0.8, zorder=1)
for st, c in COL.items():
    pts = [(tt, f["v_cmd"]) for tt, f in zip(t, frames) if f["maneuver"] == st]
    if pts:
        a.scatter(*zip(*pts), s=2, color=c, label=STATE[st], zorder=2)
a.set_xlabel("wall-clock time (s)"); a.set_ylabel("planned speed (m/s)")
a.set_title("Planned trajectory speed and behaviour state"); a.legend(markerscale=5, loc="upper right")

# 2 candidate paths per planning cycle
a = ax[0][1]
pl = [p for p in planner if p["hold"] != "stopped"]
pt = [p["t_wall"] - t0 for p in pl]
a.stackplot(pt, [p["spirals_free"] for p in pl], [p["spirals_colliding"] for p in pl],
            colors=["#3aa655", "#d64545"], labels=["collision-free", "colliding"], step="post")
a.set_xlabel("wall-clock time (s)"); a.set_ylabel("candidate paths (of 7)")
a.set_title("Candidate paths per planning cycle"); a.legend(loc="lower right")

# 3 planner latency
a = ax[1][0]
lat = [p["latency_ms"] for p in planner]
a.hist(lat, bins=40, color="#2a7de1")
a.set_xlabel("planner compute time per cycle (ms)"); a.set_ylabel("cycles")
a.set_title("C++ planning latency (n=%d, max %.2f ms)" % (len(lat), max(lat)))

# 4 top-down route
a = ax[1][1]
a.plot([f["x"] for f in frames], [f["y"] for f in frames], color="#888888", lw=1)
for st in (2, 3):
    pts = [(f["x"], f["y"]) for f in frames if f["maneuver"] == st]
    if pts:
        a.scatter(*zip(*pts), s=3, color=COL[st], label=STATE[st])
a.scatter([o["x"] for o in meta["obstacles"]], [o["y"] for o in meta["obstacles"]],
          marker="s", s=60, color="black", label="parked cars")
a.set_aspect("equal"); a.set_xlabel("x (m)"); a.set_ylabel("y (m)")
a.set_title("Route (%s)" % meta.get("map")); a.legend(loc="best", markerscale=3)

fig.suptitle("%s: CARLA %s telemetry" % (title, meta.get("carla_server")), fontsize=13)
fig.tight_layout()
fig.savefig(out, dpi=110)
print("wrote", out)
