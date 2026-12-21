"""Recheck frozen holdout artifacts and summarize only complete matched comparisons."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from scripts.planar3R_holdout import digest, load_iris_checkpoint, check, write_json
from scripts.planar3R_recovery_bridge_replay import describe, frozen_trials, validate


def read(path):
    return json.loads(path.read_text())


def paired(base, augmented):
    if len(base) != len(augmented):
        raise ValueError("Incomplete replay")
    fields = ("failed_joint", "progress_fraction", "failure_configuration", "locked_angle",
              "goal_point", "planning_chart_configuration", "collision_free_ik_solutions")
    changes = []
    for t, r in zip(base, augmented):
        if any(t.get(k) != r.get(k) for k in fields):
            raise ValueError("Mismatch in replay")
        changes.append(dict(joint=t["failed_joint"], fraction=t["progress_fraction"],
                            slice_before=t["slice_success"], slice_after=r["slice_success"],
                            success_before=t["success"], success_after=r["success"],
                            fallback_before="fallback_seconds" in t, fallback_after="fallback_seconds" in r))
    return changes


def metrics(trials):
    if not trials:
        return {"trials": 0}
    return dict(describe(trials), joints=[
        describe([t for t in trials if t["failed_joint"] == j]) for j in (1, 2, 3)])


def table(path, rows):
    with path.open("w", newline="") as f:
        if rows:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def summarize(out):
    protocol = out/"protocol.json"
    cfg = read(protocol)
    rows, pairs, matched = [], [], []
    results = {name: [] for name in cfg["methods"]}
    for scene in cfg["scenes"]:
        folder = out/scene["scene"]
        audit = read(folder/"audit.json")
        if not audit["passed"]:
            continue
        for key, record in audit["files"].items():
            if digest(folder/f"{key}.npz") != record["sha256"]:
                raise ValueError("Changed cover")
        parents, meta = load_iris_checkpoint(folder/"base.npz")
        augmented, other = ((parents,meta) if cfg.get("common_graph") else
                            load_iris_checkpoint(folder/"bridge.npz"))
        model = meta["model"]
        bridged = audit["bridge"]["status"] == "bridged"
        if (model != other["model"] or model["obstacles"] != scene["obstacles"]
                or len(augmented) != len(parents)+int(bridged)
                or any(not np.array_equal(a.A,b.A) or not np.array_equal(a.b,b.b)
                       for a,b in zip(parents,augmented))):
            raise ValueError("Unexpected bridge geometry")
        data = read(folder/"result.json")
        methods = data["methods"]
        if (not data["complete"] or set(methods) != set(cfg["methods"])
                or data["protocol_sha256"] != digest(protocol)
                or data["audit_sha256"] != digest(folder/"audit.json")
                or any(data[k] != v for k,v in scene.items())):
            raise ValueError("Incomplete or changed experiment")
        if cfg.get("common_graph"):
            for key in ("geometry_sha256","hull_targets_sha256","edge_count","region_count"):
                if len({m[key] for m in methods.values()}) != 1:
                    raise ValueError("Mismatched graph")
        common = all(m["success"] for m in methods.values())
        if common:
            matched.append(scene["scene"])
        for name,m in methods.items():
            if m["success"]:
                list(frozen_trials(m))
                if check(m["waypoints"],model) != "passed":
                    raise ValueError("Invalid nominal")
                if common:
                    results[name].append(m)
            elif m["recovery"] or m["bridge_recovery"]:
                raise ValueError("Recovery without nominal path")
            base, extra = m["recovery"], m["bridge_recovery"]
            for t in base+extra:
                validate(t,model)
            if bridged:
                pairs.extend(dict(scene=scene["scene"],method=name,matched=common,**row)
                             for row in paired(base,extra))
            elif extra:
                raise ValueError("Unexpected replay")
            stats = describe(base) if base else {}
            rows.append(dict(scene=scene["scene"], method=name, matched=common, status=m["status"],
                             success=m["success"], length=m.get("path_length"), seconds=m["stage1_seconds"]+m["stage2_seconds"] if m["success"] else None,
                             edges=m.get("edge_count"), bridge=audit["bridge"]["status"],
                             **{k:stats.get(k) for k in ("trials","slice","attempts","rescued","timeouts","total","p95_ms")}))
    summary = dict(scheduled=len(cfg["scenes"]), screened=len(rows)//len(cfg["methods"]), matched=matched, methods={})
    for name,ms in results.items():
        base = [t for m in ms for t in m["recovery"]]
        sel = [m for m in ms if m["bridge_recovery"]]
        summary["methods"][name] = dict(
            nominal=sum(r["success"] for r in rows if r["method"]==name),
            mean_length=float(np.mean([m["path_length"] for m in ms])) if ms else None,
            mean_solve_seconds=float(np.mean([m["stage1_seconds"]+m["stage2_seconds"] for m in ms])) if ms else None,
            baseline=metrics(base), before=metrics([t for m in sel for t in m["recovery"]]),
            after=metrics([t for m in sel for t in m["bridge_recovery"]]))
    subset = [r for r in pairs if r["matched"]]
    summary["bridge"] = dict(pairs=len(subset))
    for key in ("slice","success","fallback"):
        delta = [int(r[key+"_after"])-int(r[key+"_before"]) for r in subset]
        summary["bridge"][key] = dict(gained=delta.count(1), lost=delta.count(-1))
    table(out/"scenes.csv",rows)
    if cfg.get("common_graph"):
        breakdown = []
        for scene in matched:
            for method,m in read(out/scene/"result.json")["methods"].items():
                for j in (1,2,3):
                    trials = [t for t in m["recovery"] if t["failed_joint"]==j]
                    failures = Counter(t["status"] for t in trials if not t["success"])
                    unreachable = failures.pop("unreachable",0)
                    collision = failures.pop("all_goals_in_collision",0)
                    breakdown.append(dict(scene=scene,method=method,joint=j,
                                          unreachable=unreachable,all_goals_in_collision=collision,
                                          other_failures=sum(failures.values()),**describe(trials)))
        table(out/"joints.csv",breakdown)
        del summary["bridge"]
    else:
        table(out/"paired.csv",pairs)
    write_json(out/"summary.json",summary)
    print(matched,summary.get("bridge",{}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    summarize(parser.parse_args().out)
