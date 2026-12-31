#!/usr/bin/env python3
"""Taught path against driven path, seen from above, from the logs of run_scenario.py.
    python plot_runs.py LAB_JSON TAUGHT_CSV RUN_CSV OUT_PNG "Title" ["thing,x,y,deg" ...]"""
import csv, json, math, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D

lab = json.load(open(sys.argv[1])); taught = np.loadtxt(sys.argv[2], delimiter=",")
rows = list(csv.DictReader(open(sys.argv[3])))
x, y = (np.array([float(r[k]) for r in rows]) for k in "xy"); st = np.array([r["state"] for r in rows])
fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=150)
fig.patch.set_facecolor("white")
def foot(o, fc, ec=None):
    if o.get("kind") == "round": ax.add_patch(Circle((o["x"], o["y"]), o["w"]/2, fc=fc, ec=ec, lw=0)); return
    ax.add_patch(Rectangle((-o["w"]/2, -o["d"]/2), o["w"], o["d"], fc=fc, ec=ec or fc, lw=1,
                 transform=Affine2D().rotate(o["yaw"]).translate(o["x"], o["y"]) + ax.transData))
for o in lab["prints"]: foot(o, "#5d6570" if o["kind"] == "wall" else "#d3d7dc")
for a in sys.argv[6:]:
    n, X, Y, D = a.split(","); w, d = lab["movable"][n]
    foot(dict(x=float(X), y=float(Y), yaw=math.radians(float(D)), w=w, d=d), "#d8432f"); 
    up = float(Y) > 4
    ax.annotate("new obstacle", (float(X), float(Y)), (float(X)-(0 if up else .32), float(Y)+(.38 if up else -.05)), ha="center" if up else "right", fontsize=11, color="#a5301f")
ax.plot(taught[:, 0], taught[:, 1], color="#1f8a55", lw=7, alpha=.35, solid_capstyle="round", label="Taught by pushing")
ax.plot(x, y, color="#1c5fc4", lw=2.2, label="Driven on its own")
det = np.where(st == "DETOUR", 1, np.nan)
ax.plot(x*det, y*det, color="#e87a0c", lw=3, label="Going around the obstacle")
s = lab["start"]; ax.plot(taught[0, 0], taught[0, 1], "o", ms=11, color="#1c5fc4", mec="white", mew=2); ax.annotate("Start", taught[0, :2], (0, 16), textcoords="offset points", ha="center", fontsize=12)
ax.plot(taught[-1, 0], taught[-1, 1], "o", ms=11, color="#1f8a55", mec="white", mew=2); ax.annotate("Destination", taught[-1, :2], (0, 16), textcoords="offset points", ha="center", fontsize=12)
ax.set_xlim(-.15, 9.15); ax.set_ylim(-.15, 6.15); ax.set_aspect("equal"); ax.set_title(sys.argv[5], fontsize=16, loc="left", pad=12)
ax.set_xlabel("metres"); ax.set_ylabel("metres")
for k in ("top", "right"): ax.spines[k].set_visible(False)
ax.legend(loc="upper center", bbox_to_anchor=(.5, -.08), ncol=3, frameon=False, fontsize=12)
fig.tight_layout(); fig.savefig(sys.argv[4])
