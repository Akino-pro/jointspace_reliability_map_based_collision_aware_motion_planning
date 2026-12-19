"""Summarize paired connected-map runs, evaluating both paths on the same intervals."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from scripts.planar3R_ssm_interval_audit import (
    REL, overlaps, load_iris_checkpoint, recovery_intervals, reliability_region_sets_from_source)
from scripts.planar3R_bbox_reliability_partition import build_reliability_lookup


def interval_score(path, parents, reach, lookup):
    # All changes along a straight segment occur at a parent face or a lock endpoint.
    total = score = 0.
    for a, b in zip(path, path[1:]):
        d = b-a
        length = np.linalg.norm(d)
        if length < 1e-10:
            continue
        cuts = {0., 1.}
        for i, p in enumerate(parents):
            denom = p.A @ d
            active = np.abs(denom) > 1e-12
            cuts.update((p.b-p.A@a)[active]/denom[active])
            for j in range(3):
                if abs(d[j]) > 1e-12:
                    cuts.update((v-a[j])/d[j] for pair in reach[j][i] for v in pair)
        cuts = sorted(t for t in cuts if 0 <= t <= 1)
        for l, r in zip(cuts, cuts[1:]):
            q = a+d*((l+r)/2)
            inside = [i for i, p in enumerate(parents) if p.contains(q, tol=1e-6)]
            if not inside:
                raise ValueError("Path outside frozen IRIS cover")
            mask = frozenset(j+1 for j in range(3) if any(
                lo-1e-8 <= q[j] <= hi+1e-8 for i in inside for lo, hi in reach[j][i]))
            score += length*(r-l)*lookup[mask]
        total += length
    return score/total


def main(folder):
    protocol = json.loads((folder/"protocol.json").read_text())
    if not protocol.get("connectivity_map") or protocol["joint_failure_probabilities"] != [1/3]*3:
        raise ValueError("This summary requires the equal-failure connectivity benchmark.")
    lookup = build_reliability_lookup(*REL)
    rows = []
    maps = {}
    for name in protocol["scenes"]:
        file = folder/(name+".json")
        if not file.exists():
            continue
        scene = json.loads(file.read_text())
        if not scene["complete"]:
            continue
        parents, meta = load_iris_checkpoint(Path(protocol["checkpoints"])/(name+".npz"))
        goal = tuple(scene["goal"])
        if goal not in maps:
            maps[goal] = reliability_region_sets_from_source("goal", None, goal, 0, REL)[0]["ssms"]
        reach = recovery_intervals(maps[goal], parents, meta["model"], list(overlaps(parents)), clip=True)
        for method, m in scene["methods"].items():
            trials = m["recovery"]
            row = dict(scene=name, method=method, status=m["status"],
                       paired=all(v["success"] for v in scene["methods"].values()), trials=len(trials),
                       slice_success=sum(t["slice_success"] for t in trials),
                       recovered=sum(t["success"] for t in trials), length=m.get("path_length"),
                       kinematic_R=m.get("mean_path_reliability"), connected_R=None,
                       plan_s=m["plan_wall_seconds"], online_s=sum(t["total_online_seconds"] for t in trials),
                       cells=m.get("connected_cell_count"), nodes=m.get("region_count"), edges=m.get("edge_count"))
            if m["success"]:
                assert len(trials) == 30 and m["reliability_rule"] == "clipped_ssm_locked_slice_intervals"
                path = np.array(m["waypoints"])-np.array(m["angle_winding_offsets"])
                row["connected_R"] = interval_score(path, parents, reach, lookup)
            rows.append(row)
    if not rows:
        return
    with (folder/"summary.csv").open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for name in ("reliability", "length_only"):
        group = [r for r in rows if r["method"] == name]
        good = [r for r in group if r["paired"]]
        print(name, len(good), "/", len(group),
              {k:sum(r[k] for r in good) for k in ("slice_success","recovered","trials")},
              {k:round(float(np.mean([r[k] for r in good])),5)
               for k in ("length","kinematic_R","connected_R","plan_s","cells","nodes","edges")} if good else {})


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    main(parser.parse_args().folder)
