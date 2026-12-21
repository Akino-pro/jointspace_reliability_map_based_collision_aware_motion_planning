"""Reuse ordered 3R SSM samples for offline recovery intervals, audit old locks.
python -m scripts.planar3R_ssm_interval_audit
No locked IK or GCS calls. Interpolation between samples is approximate.
"""
import csv
import json
import numpy as np

from scripts.planar3R_merge_audit import ROOT, REL, overlaps, load_iris_checkpoint
from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_collision import is_collision_free, link_points
from scripts.planar3R_two_point_ssm_views import STEP_SIZE, refine_ik_configuration


def union(ranges):
    result = []
    for lo, hi in sorted(ranges):
        if lo > hi:
            continue
        if result and lo <= result[-1][1]:
            result[-1] = (result[-1][0], max(result[-1][1], hi))
        else:
            result.append((lo, hi))
    return result


def propagate(seeds, edges, j):
    current = [union(s) for s in seeds]
    for _ in range(len(current)-1):
        new = [list(s) for s in current]
        for a, b, low, high in edges:
            for src, dst in ((a, b), (b, a)):
                new[dst].extend((max(lo, low[j]), min(hi, high[j]))
                                for lo, hi in current[src])
        new = [union(s) for s in new]
        if current == new:
            break
        current = new
    return current


def recovery_intervals(ssms, regions, model, edges, clip=False, *, free=None, step=STEP_SIZE):
    dim = regions[0].A.shape[1] if regions else 3
    if free is None:
        def free(q):
            return is_collision_free(q, model["obstacles"], link_radius=model["link_radius"])
    seeds = [[[] for _ in regions] for _ in range(dim)]
    for points in ssms:
        safe = np.array([free(q)
                         for q in points])
        jumps = np.linalg.norm(np.diff(points, axis=0), axis=1) > 2*step
        for i, p in enumerate(regions):
            inside = safe & np.all(points @ p.A.T <= p.b+1e-9, axis=1)
            if clip:
                # Extend runs to polytope faces on the local SSM chord only.
                for k in np.flatnonzero(~jumps & safe[1:] & safe[:-1] &
                                        ~(inside[:-1] & inside[1:])):
                    q = points[k]
                    d = points[k+1]-q
                    a, b = p.A @ d, p.b-p.A @ q
                    if np.any((a == 0) & (b < 0)):
                        continue
                    lo = np.max(b[a < 0]/a[a < 0], initial=0.)
                    hi = np.min(b[a > 0]/a[a > 0], initial=1.)
                    if lo <= hi:
                        for j, pair in enumerate(zip(q+lo*d, q+hi*d)):
                            seeds[j][i].append((min(pair), max(pair)))
            indices = np.flatnonzero(inside)
            if not len(indices):
                continue
            gaps = (np.diff(indices) != 1) | jumps[indices[:-1]]
            for run in np.split(indices, np.flatnonzero(gaps)+1):
                lo, hi = points[run].min(axis=0), points[run].max(axis=0)
                for j in range(dim):
                    seeds[j][i].append((lo[j], hi[j]))
    return [propagate(seeds[j], edges, j) for j in range(dim)]


def main():
    files = sorted((ROOT/"obstacle_benchmark").glob("*.npz"))
    scenes = [json.loads((ROOT/"obstacle_benchmark_gap1e4_lock10"/f.with_suffix(".json").name).read_text())
              for f in files]
    goal, = set(tuple(s["goal"]) for s in scenes)
    ssms = reliability_region_sets_from_source("goal", None, goal, 0, REL)[0]["ssms"]
    print("branch sizes", [len(s) for s in ssms], "max task error",
          max(np.linalg.norm(link_points(q)[-1]-goal) for s in ssms for q in s))
    refined = [np.stack([refine_ik_configuration(q, *goal) for q in s]) for s in ssms]
    print("refined max error", max(np.linalg.norm(link_points(q)[-1]-goal) for s in refined for q in s))
    rows = []
    for f, scene in zip(files, scenes):
        regions, meta = load_iris_checkpoint(f)
        model = meta["model"]
        assert scene["obstacles"] == model["obstacles"]
        edges = list(overlaps(regions))
        maps = [recovery_intervals(s, regions, model, edges, clip)
                for s, clip in ((ssms, False), (refined, False), (refined, True))]
        for method, data in scene["methods"].items():
            for t in data["recovery"]:
                q = t.get("planning_chart_configuration", t["failure_configuration"])
                j = t["failed_joint"]-1
                raw, corrected, pred = [any(p.contains(q) and any(lo <= q[j] <= hi for lo, hi in reach[j][i])
                           for i, p in enumerate(regions)) for reach in maps]
                rows.append(dict(scene=f.stem, method=method, joint=j+1, fraction=t["progress_fraction"],
                                 angle=q[j], raw=int(raw), corrected=int(corrected),
                                 predicted=int(pred), actual=int(t["success"]), status=t["status"]))
    with (ROOT/"planar3r_ssm_interval_audit.csv").open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    from collections import Counter
    for key in ("raw", "corrected", "predicted"):
        print(key, Counter((r["method"], r[key], r["actual"]) for r in rows))


if __name__ == "__main__":
    main()

def connected_regions(regions, ssms, model, joint_reliabilities):
    """Partition each parent directly at changes in the three recovery masks.
    Equivalent to dropping redundant kinematic cuts before intersecting boxes.
    Restricted to the nonperiodic 3R benchmark chart.
    """
    from itertools import product
    from scripts.planar3R_bbox_reliability_partition import build_reliability_lookup
    from scripts.planar3R_iris_regions import split_iris_regions
    lookup = build_reliability_lookup(*joint_reliabilities)
    reach = recovery_intervals(ssms, regions, model, list(overlaps(regions)), clip=True)
    children = []
    for i, p in enumerate(regions):
        axes = []
        for j in range(3):
            intervals = [(a, b) for a, b in reach[j][i] if b-a > 1e-10]
            cuts = sorted({-np.pi, np.pi, *(v for pair in intervals for v in pair)})
            axes.append([(a, b, any(lo <= (a+b)/2 <= hi for lo, hi in intervals))
                         for a, b in zip(cuts, cuts[1:])])
        boxes = []
        for cell in product(*axes):
            mask = frozenset(k+1 for k, x in enumerate(cell) if x[2])
            boxes.append(dict(lower=[x[0] for x in cell], upper=[x[1] for x in cell],
                              reliability=lookup[mask]))
        for child in split_iris_regions([p], boxes):
            child.parent_index = i
            children.append(child)
    return children
