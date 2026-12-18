"""Plot actual benchmark endpoint slices of the planar 3R goal reliability map."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
import numpy as np

from scripts.planar3R_bbox_reliability_partition import R1, R2, R3, branch_bounding_box, build_color_lookup, build_reliability_lookup, partition_multiple_branches
from scripts.planar3R_collision import link_points
from scripts.planar3R_gcs_planner import reliability_region_sets_from_source


parser = argparse.ArgumentParser()
parser.add_argument("--equal-failure", action="store_true")
args = parser.parse_args()
case = Path("results/planar3r/obstacle_benchmark_gap1e4_lock10/circle_direct_01.json")
scene = json.loads(case.read_text())
start = np.asarray(scene["start"])
goal_xy = np.asarray(scene["goal"])
goal = np.asarray(scene["methods"]["reliability"]["waypoints"][-1])
start_xy = link_points(start)[-1]
assert np.allclose(link_points(goal)[-1], goal_xy, atol=1e-6)
partition = reliability_region_sets_from_source("goal", start_xy, goal_xy, 0)[0]
if args.equal_failure:
    lookup = build_reliability_lookup(2/3, 2/3, 2/3)
    cells = partition_multiple_branches([branch_bounding_box(branch) for branch in partition["ssms"]], lookup)
    probability_label = "Joint failure probabilities  |  J1 = J2 = J3 = 1/3"
    filename = "planar3r_start_goal_equal_failure_reliability"
else:
    cells = partition["regions"]
    lookup = build_reliability_lookup(R1, R2, R3)
    probability_label = f"Joint failure probabilities  |  J1: {1-R1:.0%}     J2: {1-R2:.0%}     J3: {1-R3:.0%}"
    filename = "planar3r_current_start_goal_reliability"
_, spectrum = build_color_lookup(lookup)
navy, blue, orange = "#122849", "#164F9E", "#A23614"
plt.rcParams.update({"font.family": "DejaVu Serif", "text.color": navy,
                     "axes.labelcolor": navy, "svg.fonttype": "path"})
fig, axes = plt.subplots(1, 3, figsize=(16, 6.1))
fig.subplots_adjust(left=.05, right=.89, top=.76, bottom=.22, wspace=.38)
fig.suptitle("Current Planar 3R Task and Goal Reliability Map", y=.96, fontsize=25, weight="bold")
fig.text(.5, .865, probability_label,
         ha="center", fontsize=15)

ax = axes[0]
ax.set_title("Workspace task", weight="bold", pad=12)
for q, color, label in [(start, blue, "Start"), (goal, orange, "Goal")]:
    points = np.asarray(link_points(q))
    ax.plot(*points.T, "-o", color=color, lw=2.4, markersize=4, alpha=.8)
    ax.scatter(*points[-1], s=76, color=color, edgecolor="white", zorder=5)
    ax.annotate(f"{label} ({points[-1,0]:.1f}, {points[-1,1]:.1f})", points[-1],
                xytext=(8, -14 if label == "Start" else 8), textcoords="offset points", color=color)
for obstacle in scene["obstacles"]:
    ax.add_patch(Circle(obstacle["center"], obstacle["radius"], fc="#B7C0CE", ec="#78869A", alpha=.8))
ax.set(xlabel="x", ylabel="y", xlim=(-1.3, 2.05), ylim=(-.75, 2.25), aspect="equal")
ax.grid(alpha=.20)

for ax, q, color, label in zip(axes[1:], (start, goal), (blue, orange), ("Start", "Goal")):
    for cell in cells:
        if cell["lower"][2] <= q[2] <= cell["upper"][2]:
            lower, upper = np.degrees([cell["lower"][:2], cell["upper"][:2]])
            ax.add_patch(Rectangle(lower, *(upper-lower), facecolor=spectrum.to_rgba(cell["reliability"]),
                                   edgecolor="#FFFFFF", lw=1.2))
    reliability = max(cell["reliability"] for cell in cells
                      if np.all(q >= cell["lower"] - 1e-9) and np.all(q <= cell["upper"] + 1e-9))
    x, y = np.degrees(q[:2])
    ax.scatter(x, y, c=color, edgecolor="white", linewidth=1.6, s=102, zorder=5)
    ax.annotate(f"{label}  R = {reliability:.2f}", (x, y), xytext=(8, 8),
                textcoords="offset points", color=color, fontsize=11,
                bbox=dict(fc="white", ec="none", alpha=.87, pad=3))
    ax.set_title(rf"{label} slice: $q_3={q[2]:.3f}$ rad", weight="bold", pad=12)
    ax.set(xlim=(-180,180),ylim=(-180,180),aspect="equal",
           xlabel=r"$q_1$ [deg]",ylabel=r"$q_2$ [deg]",
           xticks=[-180,-90,0,90,180],yticks=[-180,-90,0,90,180])
cax = fig.add_axes([.915,.26,.013,.44])
fig.colorbar(spectrum, cax=cax, ticks=[0,.25,.5,.75,1], label="Reliability R")
fig.text(.5,.075,"Both slices use the same goal SSM map. The goal configuration is from the reliability-aware run for circle_direct_01.",
         ha="center", fontsize=11)
out = Path("output/ssm_reliability")
out.mkdir(parents=True,exist_ok=True)
for ext in ("png","pdf","svg"):
    fig.savefig(out / f"{filename}.{ext}", dpi=200)
