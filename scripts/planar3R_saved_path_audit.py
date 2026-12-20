"""Independently recheck every segment of successful saved 3R trajectories."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_recovery_coverage_audit import certified_segment, free_centers


def check(path, model):
    path = np.asarray(path, dtype=float)
    lengths = np.array(model["link_lengths"])
    obs, radius = model["obstacles"], model["link_radius"]
    if path.ndim != 2 or path.shape[1] != 3 or not len(path) or not np.isfinite(path).all():
        raise ValueError("Invalid saved trajectory")
    if not free_centers(path, lengths, obs, radius).all():
        return "collision_at_waypoint"
    lever = np.cumsum(lengths[::-1])[::-1]
    for a,b in zip(path[:-1],path[1:]):
        if not certified_segment(a,b,lengths,obs,radius,lever,depth=18):
            return "uncertified_segment"
    return "passed"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    protocol = json.loads((args.folder/"protocol.json").read_text())
    count = failed = 0
    with args.output.open("w",newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["scene","method","kind","joint","fraction","segments","status"])
        for name in protocol["scenes"]:
            d = json.loads((args.folder/f"{name}.json").read_text())
            _,meta = load_iris_checkpoint(Path(protocol["checkpoints"])/f"{name}.npz")
            model = meta["model"]
            if not d["complete"] or model["obstacles"]!=d["obstacles"]:
                raise ValueError(name)
            for method,m in d["methods"].items():
                for item in [m,*m["recovery"]]:
                    if not item["success"]:
                        continue
                    path = item["waypoints"]
                    status = check(path, model)
                    failed += status != "passed"
                    count += 1
                    writer.writerow([name, method, "nominal" if item is m else item["status"],
                                     item.get("failed_joint"),item.get("progress_fraction"),
                                     len(path)-1,status])
    print(count,"checked,",failed,"requiring inspection")
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
