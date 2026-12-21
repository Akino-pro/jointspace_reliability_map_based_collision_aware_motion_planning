"""Compare replay statuses, route lengths and timing on identical lock states."""
from pathlib import Path
import argparse

import numpy as np

from scripts.planar3R_np_seeding_replay import COVERS, METHODS, read, describe
from scripts.summarize_planar3R_np_seeding_replay import table, verify


def compare(old,new):
    cfg = read(old/"protocol.json")
    other = read(new/"protocol.json")
    for key in ("scenes","inputs","methods","covers","threads","relative_gap","grid_sizes",
                "fallback_seconds","order","versions"):
        if cfg[key]!=other[key]:
            raise ValueError(f"Replay mismatch {key}")
    if cfg.get("optimize_slice") or not other.get("optimize_slice"):
        raise ValueError("Expected original and optimized replay")
    rows = []
    for k in COVERS:
        before,after = [],[]
        for scene in cfg["scenes"]:
            for method in METHODS:
                src = f"{scene}_{method}.json"
                a,b = [read(p/src)["recovery"][k] for p in (old,new)]
                for t,r in zip(a,b,strict=True):
                    verify(t,r)
                before.extend(a)
                after.extend(b)
        a,b = describe(before),describe(after)
        diff = [y["path_length"]-x["path_length"] for x,y in zip(before,after)
                if x["success"] and y["success"]]
        mean = lambda trials: float(np.mean([t["total_online_seconds"] for t in trials])*1000)
        rows.append(dict(cover=k,states=len(after),direct=sum(t.get("direct",False) for t in after),
                         removed_slices=sum(t.get("removed_slices",0) for t in after),
                         removed_edges=sum(t.get("removed_edges",0) for t in after),
                         calls=sum(t["gcs_solve_calls"] for t in after),
                         slice_changes=sum(t["slice_success"]!=r["slice_success"] for t,r in zip(before,after)),
                         total_changes=sum(t["success"]!=r["success"] for t,r in zip(before,after)),
                         old_mean_ms=mean(before),new_mean_ms=mean(after),old_p95_ms=a["p95_ms"],
                         new_p95_ms=b["p95_ms"],longer_1e_5=sum(d>1e-5 for d in diff),
                         max_length_delta=max(diff),min_length_delta=min(diff)))
    table(new/"comparison.csv",rows)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("old",type=Path)
    p.add_argument("new",type=Path)
    args = p.parse_args()
    compare(args.old,args.new)
