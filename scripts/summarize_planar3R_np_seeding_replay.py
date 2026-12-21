"""Verify replay results and compare each lock against the freshly replayed A."""
import argparse
from collections import Counter
import csv

import numpy as np

from scripts.planar3R_np_seeding_replay import (
    METHODS, COVERS, Path, describe, frozen_trials, inputs, order, read, validate, write_json)


def table(dst,rows):
    with dst.open("w",newline="") as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def outcome(t):
    if t["slice_success"]:
        return "slice"
    if t["success"]:
        return "grid"
    return "failed"


def metrics(groups,key):
    base = [g["A"] for g in groups]
    trials = [g[key] for g in groups]
    delta = Counter((outcome(a),outcome(b)) for a,b in zip(base,trials))
    times = [t["total_online_seconds"] for t in trials]
    common = [g[key] for g in groups if all(g[c].get("gcs_solve_calls")==1 for c in COVERS)]
    return dict(cover=key,**describe(trials),mean_ms=1000*float(np.mean(times)),
                mean_slice_ms=1000*float(np.mean([t["slice_seconds"] for t in trials])),
                mean_grid_ms=1000*float(np.mean([t.get("fallback_seconds",0) for t in trials])),
                gcs_calls=sum(t.get("gcs_solve_calls",0) for t in trials),
                common_gcs=len(common),
                common_gcs_edges=float(np.mean([t["gcs_edge_count"] for t in common])) if common else None,
                common_slice_ms=1000*float(np.mean([t["slice_seconds"] for t in common])) if common else None,
                grid_to_slice=delta["grid","slice"],slice_to_grid=delta["slice","grid"],
                gained=delta["failed","slice"]+delta["failed","grid"],
                lost=delta["slice","failed"]+delta["grid","failed"],
                solver_failed=sum(t["slice_status"]=="solver_failed" for t in trials),
                invalid=sum(t["slice_status"]=="path_validation_failed" for t in trials))


def verify(t,r):
    for k in ("failed_joint","progress_fraction","failure_configuration","locked_angle",
              "goal_point","planning_chart_configuration","collision_free_ik_solutions"):
        if r.get(k)!=t.get(k):
            raise ValueError(f"Changed {k}")
    if (r["success"]!=(r["slice_success"] or r.get("fallback_status")=="success")
            or ("fallback_seconds" in r)!=(r["slice_status"]=="no_path_in_iris_coverage")):
        raise ValueError("Inconsistent status")


def summarize(out):
    cfg = read(out/"protocol.json")
    groups,paired = [],[]
    differences = Counter()
    for si,scene in enumerate(cfg["scenes"]):
        d,_,model,hashes = inputs(scene)
        if cfg["inputs"][scene]!=hashes:
            raise ValueError("Changed inputs")
        for mi,method in enumerate(METHODS):
            data = read(out/f"{scene}_{method}.json")
            rec = data["recovery"]
            if (data["inputs"]!=hashes or data["scene"]!=scene or data["method"]!=method
                    or set(rec)!=set(COVERS) or any(len(v)!=30 for v in rec.values())):
                raise ValueError("Mismatched or incomplete result")
            for i,t in enumerate(frozen_trials(d["methods"][method])):
                group = dict(scene=scene,method=method,joint=t["failed_joint"],fraction=t["progress_fraction"])
                row = dict(group,first=order(si+mi+i)[0],archive=outcome(t))
                for key in COVERS:
                    r = rec[key][i]
                    verify(t,r)
                    validate(r,model)
                    group[key] = r
                    row[key] = outcome(r)
                    row[key+"_status"] = r["status"]
                    row[key+"_fallback"] = r.get("fallback_status")
                    row[key+"_ms"] = 1000*r["total_online_seconds"]
                for k in ("slice_success","success","status","fallback_status"):
                    differences[k] += t.get(k)!=group["A"].get(k)
                paired.append(row)
                groups.append(group)
    if len(groups)!=720:
        raise ValueError("Missing trials")
    table(out/"paired.csv",paired)
    summary = [metrics(groups,k) for k in COVERS]
    table(out/"summary.csv",summary)
    for field,values in (("method",METHODS),("scene",cfg["scenes"]),("joint",(1,2,3))):
        table(out/f"{field}.csv",[{field:value,**metrics([g for g in groups if g[field]==value],key)}
                                  for value in values for key in COVERS])
    transitions = []
    for a,b in zip(COVERS,COVERS[1:]):
        counts = Counter((outcome(g[a]),outcome(g[b])) for g in groups)
        for (before,after),n in sorted(counts.items()):
            transitions.append(dict(source=a,target=b,before=before,after=after,count=n))
    table(out/"transitions.csv",transitions)
    write_json(out/"verification.json",dict(archive_differences=dict(differences),groups=len(groups),
        solves=len(groups)*len(COVERS),validated_successes=sum(m["total"] for m in summary),
        first_counts=dict(Counter(r["first"] for r in paired))))
    print(differences)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    summarize(p.parse_args().out)
