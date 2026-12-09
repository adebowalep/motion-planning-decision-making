import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

data = {"nominal": ([], []), "decel": ([], [])}
with open(sys.argv[1]) as f:
    for name, s, v in csv.reader(f):
        data[name][0].append(float(s))
        data[name][1].append(float(v))

titles = {
    "nominal": "Nominal: start 0 m/s, target 3 m/s",
    "decel": "Decel to stop: start 3 m/s, end 0 m/s",
}
fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True, facecolor="#fcfcfb")
for ax, name in zip(axes, ["nominal", "decel"]):
    s, v = data[name]
    ax.plot(s, v, color="#2a78d6", linewidth=2, marker="o", markersize=4.5)
    ax.set_title(titles[name], fontsize=11, color="#0b0b0b")
    ax.set_xlabel("distance along 8 m path (m)", color="#52514e")
    ax.set_ylim(-0.1, 3.4)
    ax.set_facecolor("#fcfcfb")
    ax.grid(color="#e4e3df", linewidth=0.8)
    ax.tick_params(colors="#52514e", length=0)
    for side in ax.spines.values():
        side.set_visible(False)
axes[0].set_ylabel("speed (m/s)", color="#52514e")
fig.suptitle("Velocity profiles: 20 samples, comfortable acceleration 1.5 m/s²",
             fontsize=12, color="#0b0b0b")
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=150)
