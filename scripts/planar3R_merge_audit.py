"""Offline count study only. Sampled lock intervals are not recovery certificates.
Run from project root with python -m scripts.planar3R_merge_audit.
"""
import csv
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

from scripts.planar3R_bbox_reliability_partition import (
    build_reliability_lookup, merge_equal_reliability_boxes)
from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_iris_regions import load_iris_checkpoint, split_iris_regions
from scripts.planar3R_post_failure_planner import locked_joint_ik

ROOT = Path("results/planar3r")
REL = (2/3,) * 3
LOOKUP = build_reliability_lookup(*REL)


def overlaps(regions):
    # The projection of a convex intersection onto a joint axis is an interval.
    for a, b in itertools.combinations(range(len(regions)), 2):
        A = np.vstack([regions[i].A for i in (a, b)])
        B = np.concatenate([regions[i].b for i in (a, b)])
        limits = []
        dim = A.shape[1]
        for axis in np.vstack([np.eye(dim), -np.eye(dim)]):
            r = linprog(axis, A_ub=A, b_ub=B, bounds=(None, None))
            if r.status == 2 and not limits:
                break
            if not r.success:
                raise RuntimeError(r.message)
            limits.append(r.fun)
        if limits:
            yield a, b, np.array(limits[:dim]), -np.array(limits[dim:])


def reachable(regions, edges, model, angles, goals, j):
    reach = np.zeros((len(regions), len(angles)), dtype=bool)
    for k, candidates in enumerate(goals):
        for q in candidates:
            if is_collision_free(q, model["obstacles"], link_radius=model["link_radius"]):
                for i, p in enumerate(regions):
                    reach[i, k] |= p.contains(q)
    for _ in range(len(regions)-1):
        old = reach.copy()
        for a, b, lo, hi in edges:
            shared = (angles >= lo[j]) & (angles <= hi[j]) & (reach[a] | reach[b])
            reach[a] |= shared
            reach[b] |= shared
        if np.array_equal(old, reach):
            break
    return reach


def pieces(box, parent, grids, flags):
    axes = []
    for j, (low, high) in enumerate(zip(box["lower"], box["upper"])):
        if j+1 not in box["F"]:
            axes.append([(low, high, False)])
            continue
        grid = grids[j]
        row = flags[j][parent]
        changes = np.flatnonzero(row[1:] != row[:-1])
        cuts = (grid[changes] + grid[changes+1])/2
        ends = [low, *cuts[(cuts > low) & (cuts < high)], high]
        axes.append([(a, b, row[np.argmin(abs(grid-(a+b)/2))])
                     for a, b in zip(ends, ends[1:])])
    for parts in itertools.product(*axes):
        mask = frozenset(i+1 for i, part in enumerate(parts) if part[2])
        yield dict(lower=np.array([x[0] for x in parts]), upper=np.array([x[1] for x in parts]),
                   F=mask, reliability=LOOKUP[mask])


def merge(cells, by_mask):
    # Same IRIS parent P throughout. P intersect (B1 union B2) is convex
    # when the two boxes share a complete face and form another box.
    groups = {}
    for c in cells:
        groups.setdefault(c["F"] if by_mask else c["reliability"], []).append(c)
    return [m for group in groups.values() for m in merge_equal_reliability_boxes(group)]


def study(regions, original, boxes, grids, flags):
    cells = [[] for _ in regions]
    counts = [0]*4
    split = [0]*4
    largest = 0
    for c in original:
        i = c.parent_index
        box = boxes[c.partition_index]
        k = len(box["F"])
        counts[k] += 1
        parts = list(pieces(box, i, grids, flags))
        if len(parts) > 1:
            parts = [parts[p.partition_index] for p in split_iris_regions([regions[i]], parts)]
        assert parts
        split[k] += len(parts)
        largest = max(largest, len(parts))
        cells[i].extend(parts)
    result = dict(original=len(original), split=sum(split),
                  merged_F=sum(len(merge(x, True)) for x in cells),
                  merged_R=sum(len(merge(x, False)) for x in cells), max_children=largest)
    for k in range(4):
        result[f"original_{k}"] = counts[k]
        result[f"split_{k}"] = split[k]
    return result


def main():
    files = sorted((ROOT/"obstacle_benchmark").glob("*.npz"))
    scenes = [json.loads((ROOT/"obstacle_benchmark_gap1e4_lock10"/f.with_suffix(".json").name).read_text())
              for f in files]
    goal, = set(tuple(s["goal"]) for s in scenes)
    boxes = reliability_region_sets_from_source("goal", None, goal, 0, REL)[0]["regions"]
    grids = []
    ik = []
    for j in range(3):
        active = [x for x in boxes if j+1 in x["F"]]
        low, high = min(x["lower"][j] for x in active), max(x["upper"][j] for x in active)
        grid = np.linspace(low, high, 4*int(np.ceil(np.degrees(high-low)))+1)
        grids.append(grid)
        solutions = [locked_joint_ik(goal, j+1, t) for t in grid]
        assert not any(degenerate for _, degenerate in solutions)
        ik.append([q for q, _ in solutions])
    rows = []
    for f, scene in zip(files, scenes):
        regions, meta = load_iris_checkpoint(f)
        model = meta["model"]
        assert scene["obstacles"] == model["obstacles"]
        original = split_iris_regions(regions, boxes)
        edges = list(overlaps(regions))
        flags = [reachable(regions, edges, model, grids[j], ik[j], j) for j in range(3)]
        for stride in (4, 1):
            metrics = study(regions, original, boxes, [x[::stride] for x in grids],
                            [x[:, ::stride] for x in flags])
            rows.append(dict(scene=f.stem, max_step_deg=stride/4, parents=len(regions), **metrics))
        print(rows[-1], flush=True)
    with (ROOT/"planar3r_merge_audit.csv").open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
