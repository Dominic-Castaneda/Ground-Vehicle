#!/usr/bin/env python3
"""The three taught routes in one picture, from the logs of run_scenario.py.
    python plot_destinations.py LAB_JSON OUT_PNG  "Name,TAUGHT_CSV,RUN_CSV" ..."""
import csv, json, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D

lab = json.load(open(sys.argv[1]))
fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=150)
for o in lab["prints"]:
    c = "#5d6570" if o["kind"] == "wall" else "#d3d7dc"
    if o["kind"] == "round": ax.add_patch(Circle((o["x"], o["y"]), o["w"]/2, fc=c, lw=0)); continue
    ax.add_patch(Rectangle((-o["w"]/2, -o["d"]/2), o["w"], o["d"], fc=c, lw=0, transform=Affine2D().rotate(o["yaw"]).translate(o["x"], o["y"]) + ax.transData))
for a, c in zip(sys.argv[3:], ("#1c5fc4", "#e0700a", "#1f8a55")):
    name, taught, run = a.split(",")
    t = np.loadtxt(taught, delimiter=","); r = list(csv.DictReader(open(run)))
    ax.plot(t[:, 0], t[:, 1], color=c, lw=8, alpha=.25, solid_capstyle="round")
    ax.plot([float(q["x"]) for q in r], [float(q["y"]) for q in r], color=c, lw=2.2)
    ax.plot(*t[-1, :2], "o", ms=13, color=c, mec="white", mew=2)
    ax.annotate(name, t[-1, :2], (0, 15), textcoords="offset points", ha="center", fontsize=12, color=c, weight="bold")
ax.plot(*lab["start"][:2], "s", ms=12, color="#333", mec="white", mew=2)
ax.annotate("Start", lab["start"][:2], (0, 15), textcoords="offset points", ha="center", fontsize=12)
ax.set_xlim(-.15, 9.15); ax.set_ylim(-.15, 6.15); ax.set_aspect("equal")
ax.set_title("Three destinations. Wide line: taught by pushing. Thin line: driven on its own", fontsize=15, loc="left", pad=12)
ax.set_xlabel("metres"); ax.set_ylabel("metres")
for k in ("top", "right"): ax.spines[k].set_visible(False)
fig.tight_layout(); fig.savefig(sys.argv[2])
